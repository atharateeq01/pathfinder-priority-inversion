/*
 * Mars Pathfinder priority inversion on the nRF52840 DK.
 *
 * HIGH "bus manager"    prio 1  uses the shared lock, feeds the watchdog
 * MED  "communications" prio 2  long busy work, never uses the lock
 * LOW  "weather task"   prio 3  holds the lock while HIGH and MED are released
 *
 * The shared lock can run under three protocols:
 *   SEM  binary semaphore, no protocol      -> unbounded priority inversion
 *   PIP  k_mutex, priority inheritance      -> the 1997 fix
 *   PCP  immediate priority ceiling         -> LOW runs at the ceiling at once
 *
 * Every task runs at a fixed interval: HIGH every 125 ms, MED and LOW every
 * 1500 ms. There are three tests:
 *   one       LOW takes lock A, then HIGH and MED are released at that instant.
 *             HIGH needs A too. This is the Pathfinder bug.
 *   chain     LOW takes A, 2 ms later MED takes B, 2 ms later HIGH needs both.
 *             PIP blocks HIGH twice, PCP only once.
 *   deadlock  LOW takes A then B, HIGH takes B then A.
 *             Only PCP survives.
 *
 * Button 1: MED work +100 ms.   Button 2: next protocol.   Button 3: next test.
 * Serial:   "m0" SEM, "m1" PIP, "m2" PCP, "w<ms>" sets MED work,
 *           "s0" one, "s1" chain, "s2" deadlock.
 * LED4:     off = SEM, on = PIP, blinking = PCP.
 */

#include <stdlib.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/sys/printk.h>
#include <zephyr/timing/timing.h>

#define PRIO_HIGH 1
#define PRIO_MED  2
#define PRIO_LOW  3
/* Ceiling of a lock = highest priority of any thread that uses it. HIGH uses
 * both locks, so both have the same ceiling.
 */
#define PRIO_CEILING PRIO_HIGH

#define HIGH_WORK_US   1000
#define LOW_CS_US      4000
#define LONG_CS_US     20000 /* LOW and MED in the tests with two locks */
#define MED_OFFSET_MS  2     /* two locks: MED and HIGH arrive this long */
#define HIGH_OFFSET_MS 4     /* after LOW has started */
#define HIGH_PERIOD_MS 125  /* 8 Hz, like the real Pathfinder bus */
#define CYCLE_MS       1500 /* period of MED and LOW */
#define HIGH_PER_CYCLE (CYCLE_MS / HIGH_PERIOD_MS)
#define WDT_TIMEOUT_MS 1000
#define MED_START_MS   100
#define MED_STEP_MS    100
#define MED_MAX_MS     1300 /* must fit into the period */

enum mode { MODE_SEM, MODE_PIP, MODE_PCP, MODE_COUNT };
static const char *const mode_name[MODE_COUNT] = {"SEM", "PIP", "PCP"};

enum test { TEST_ONE, TEST_CHAIN, TEST_DEADLOCK, TEST_COUNT };
static const char *const test_name[TEST_COUNT] = {"one", "chain", "deadlock"};

#if defined(CONFIG_APP_LOCK_PCP)
#define MODE_DEFAULT MODE_PCP
#elif defined(CONFIG_APP_LOCK_PIP)
#define MODE_DEFAULT MODE_PIP
#else
#define MODE_DEFAULT MODE_SEM
#endif

/* Requests come from interrupts. LOW applies them between two cycles. */
static atomic_t want_mode = ATOMIC_INIT(MODE_DEFAULT);
static atomic_t want_test = ATOMIC_INIT(TEST_ONE);
static atomic_t want_med_ms = ATOMIC_INIT(MED_START_MS);
static enum mode mode = MODE_DEFAULT;
static enum test test = TEST_ONE;
static uint32_t med_ms = MED_START_MS;

/* ---------- Time ---------- */

/* 64 MHz processor cycles. They stop while the processor sleeps, which it never
 * does between the start of a cycle and the end of its last task.
 */
static uint32_t now(void)
{
	return (uint32_t)timing_counter_get();
}

static uint32_t us_between(uint32_t from, uint32_t to)
{
	return (uint32_t)(timing_cycles_to_ns((uint32_t)(to - from)) / 1000U);
}

/* ---------- The shared locks ---------- */

/* Setting the priority a thread already has would still move it behind other
 * threads of that priority. Under PCP that would let HIGH run in the middle of a
 * critical section, so only real changes are made.
 */
static void set_priority(int prio)
{
	if (k_thread_priority_get(k_current_get()) != prio) {
		k_thread_priority_set(k_current_get(), prio);
	}
}

struct lock {
	struct k_sem sem;
	struct k_mutex mutex;
	int saved_prio; /* PCP: priority to go back to */
};

static struct lock lock_a, lock_b;

static void lock_init(struct lock *l)
{
	k_sem_init(&l->sem, 1, 1);
	k_mutex_init(&l->mutex);
}

static void lock_take(struct lock *l)
{
	int prio;

	switch (mode) {
	case MODE_PIP:
		k_mutex_lock(&l->mutex, K_FOREVER);
		break;
	case MODE_PCP:
		prio = k_thread_priority_get(k_current_get());
		set_priority(PRIO_CEILING);
		k_sem_take(&l->sem, K_FOREVER);
		l->saved_prio = prio;
		break;
	default:
		k_sem_take(&l->sem, K_FOREVER);
		break;
	}
}

/* Locks have to be given back in the opposite order. */
static void lock_give(struct lock *l)
{
	int prio;

	switch (mode) {
	case MODE_PIP:
		k_mutex_unlock(&l->mutex);
		break;
	case MODE_PCP:
		prio = l->saved_prio;
		k_sem_give(&l->sem);
		set_priority(prio);
		break;
	default:
		k_sem_give(&l->sem);
		break;
	}
}

/* ---------- Measurements of one cycle ---------- */

static int64_t high_base; /* HIGH's first release in this cycle, in kernel ticks */
static struct {
	uint32_t high_release; /* response times count from these */
	uint32_t med_release;
	uint32_t low_release;
	uint32_t high_wait;   /* time inside lock_take() */
	uint32_t high_block;  /* all the time HIGH was held up by lower tasks */
	uint32_t high_blocks; /* how many times it was held up */
	uint32_t high_resp;
	uint32_t med_resp;
	uint32_t low_resp;
	uint32_t high_cs; /* critical section: how long any lock was held */
	uint32_t med_cs;
	uint32_t low_cs;
} cyc;

K_SEM_DEFINE(high_start, 0, 1);
K_SEM_DEFINE(med_start, 0, 1);

/* Not cleared at boot, so it survives a watchdog reset. */
#define CRASH_MAGIC 0x50415448
static __noinit struct {
	uint32_t magic;
	uint32_t test;
	uint32_t mode;
	uint32_t med_ms;
	uint32_t blocked_us;
} crash;

static volatile bool high_waiting;
static int64_t high_wait_from; /* kernel ticks: these keep running in a deadlock */

/* ---------- LEDs, buttons, watchdog ---------- */

static const struct gpio_dt_spec led_high = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static const struct gpio_dt_spec led_med = GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios);
static const struct gpio_dt_spec led_low = GPIO_DT_SPEC_GET(DT_ALIAS(led2), gpios);
static const struct gpio_dt_spec led_mode = GPIO_DT_SPEC_GET(DT_ALIAS(led3), gpios);
static const struct gpio_dt_spec btn_work = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);
static const struct gpio_dt_spec btn_mode = GPIO_DT_SPEC_GET(DT_ALIAS(sw1), gpios);
static const struct gpio_dt_spec btn_test = GPIO_DT_SPEC_GET(DT_ALIAS(sw2), gpios);

static const struct device *const wdt = DEVICE_DT_GET(DT_ALIAS(watchdog0));
static const struct device *const uart = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));
static int wdt_channel;

/* Runs just before the watchdog resets the chip. */
static void on_watchdog(const struct device *dev, int channel)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(channel);
	crash.test = test;
	crash.mode = mode;
	crash.med_ms = med_ms;
	crash.blocked_us = high_waiting
		? (uint32_t)k_ticks_to_us_near64(k_uptime_ticks() - high_wait_from) : 0;
	crash.magic = CRASH_MAGIC;
}

static void on_button(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
	static uint32_t last_ms;
	uint32_t t = k_uptime_get_32();

	ARG_UNUSED(port);
	ARG_UNUSED(cb);
	if (t - last_ms < 200) { /* contact bounce */
		return;
	}
	last_ms = t;
	if (pins & BIT(btn_work.pin)) {
		atomic_set(&want_med_ms,
			   MIN(atomic_get(&want_med_ms) + MED_STEP_MS, MED_MAX_MS));
	}
	if (pins & BIT(btn_mode.pin)) {
		atomic_set(&want_mode, (atomic_get(&want_mode) + 1) % MODE_COUNT);
	}
	if (pins & BIT(btn_test.pin)) {
		atomic_set(&want_test, (atomic_get(&want_test) + 1) % TEST_COUNT);
	}
}

static void run_command(const char *cmd)
{
	int value;

	if (cmd[0] == '\0' || cmd[1] < '0' || cmd[1] > '9') {
		return;
	}
	value = atoi(&cmd[1]);
	if (cmd[0] == 'm' && value < MODE_COUNT) {
		atomic_set(&want_mode, value);
	} else if (cmd[0] == 's' && value < TEST_COUNT) {
		atomic_set(&want_test, value);
	} else if (cmd[0] == 'w' && value <= MED_MAX_MS) {
		atomic_set(&want_med_ms, value);
	}
}

static void on_uart(const struct device *dev, void *user_data)
{
	static char buf[8];
	static size_t len;
	uint8_t c;

	ARG_UNUSED(user_data);
	while (uart_irq_update(dev) && uart_irq_rx_ready(dev)) {
		while (uart_fifo_read(dev, &c, 1) == 1) {
			if (c == '\n' || c == '\r') {
				buf[len] = '\0';
				run_command(buf);
				len = 0;
			} else if (len < sizeof(buf) - 1) {
				buf[len++] = c;
			}
		}
	}
}

/* ---------- The three tasks ---------- */

/* When HIGH has to run next. Intervals it missed while blocked are skipped. */
static k_timeout_t high_next_release(void)
{
	int64_t period = k_ms_to_ticks_ceil64(HIGH_PERIOD_MS);
	int64_t slot = (k_uptime_ticks() - high_base) / period + 1;

	if (slot >= HIGH_PER_CYCLE) {
		return K_FOREVER; /* LOW does the release at the start of a cycle */
	}
	return K_TIMEOUT_ABS_TICKS(high_base + slot * period);
}

/* With two locks, timers release MED and HIGH, so they arrive at the same moment
 * under every protocol, whoever is running.
 */
static void release_high(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	cyc.high_release = now();
	k_sem_give(&high_start);
}

static void release_med(struct k_timer *timer)
{
	ARG_UNUSED(timer);
	cyc.med_release = now();
	k_sem_give(&med_start);
}

K_TIMER_DEFINE(high_timer, release_high, NULL);
K_TIMER_DEFINE(med_timer, release_med, NULL);

/* What HIGH went through in one run. */
struct high_run {
	uint32_t wait;
	uint32_t block;
	uint32_t blocks;
};

/* Take a lock for HIGH. since: when the delay we want to count began. */
static uint32_t high_take(struct lock *l, struct high_run *run, uint32_t since)
{
	uint32_t asked = now();
	uint32_t got, delay;

	high_wait_from = k_uptime_ticks() -
			 k_us_to_ticks_near64(us_between(since, asked));
	high_waiting = true;
	lock_take(l);
	high_waiting = false;
	got = now();

	delay = us_between(since, got);
	run->wait += us_between(asked, got);
	run->block += delay;
	run->blocks += delay > 100; /* less is only switching time */
	return got;
}

static void high_task(void *a, void *b, void *c)
{
	k_timeout_t next = K_FOREVER;

	for (;;) {
		/* The first release in a cycle is the one that meets the locked
		 * resource, so that is the one we measure.
		 */
		bool measured = k_sem_take(&high_start, next) == 0;
		uint32_t release = measured ? cyc.high_release : now();
		struct high_run run = {0};
		uint32_t got, done, held;

		gpio_pin_set_dt(&led_high, 1);
		if (test == TEST_DEADLOCK) {
			got = high_take(&lock_b, &run, release);
			k_busy_wait(HIGH_WORK_US);
			high_take(&lock_a, &run, now());
			k_busy_wait(HIGH_WORK_US);
			held = us_between(got, now());
			lock_give(&lock_a);
			lock_give(&lock_b);
		} else {
			got = high_take(&lock_a, &run, release);
			k_busy_wait(HIGH_WORK_US);
			held = us_between(got, now());
			lock_give(&lock_a);
			if (test == TEST_CHAIN) {
				got = high_take(&lock_b, &run, now());
				k_busy_wait(HIGH_WORK_US);
				held += us_between(got, now());
				lock_give(&lock_b);
			}
		}
		wdt_feed(wdt, wdt_channel);
		done = now();
		gpio_pin_set_dt(&led_high, 0);

		if (measured) {
			cyc.high_wait = run.wait;
			cyc.high_block = run.block;
			cyc.high_blocks = run.blocks;
			cyc.high_resp = us_between(release, done);
			cyc.high_cs = held;
		}
		next = high_next_release();
	}
}

static void med_task(void *a, void *b, void *c)
{
	uint32_t got;

	for (;;) {
		k_sem_take(&med_start, K_FOREVER);
		gpio_pin_set_dt(&led_med, 1);
		cyc.med_cs = 0;
		if (test == TEST_CHAIN) {
			lock_take(&lock_b);
			got = now();
			k_busy_wait(LONG_CS_US);
			cyc.med_cs = us_between(got, now());
			lock_give(&lock_b);
		}
		k_busy_wait(med_ms * 1000U);
		gpio_pin_set_dt(&led_med, 0);
		cyc.med_resp = us_between(cyc.med_release, now());
	}
}

static void print_ms(const char *name, uint32_t us)
{
	printk(" %s=%u.%03u", name, us / 1000U, us % 1000U);
}

static void low_task(void *a, void *b, void *c)
{
	int64_t next = k_uptime_ticks();
	uint32_t n = 0;
	uint32_t got;

	for (;;) {
		/* Nobody else can be inside the lock here, so it is safe to
		 * change protocol. Locking the scheduler makes sure that LOW owns
		 * lock A before anybody else is released.
		 */
		k_sched_lock();
		test = (enum test)atomic_get(&want_test);
		mode = (enum mode)atomic_get(&want_mode);
		med_ms = (uint32_t)atomic_get(&want_med_ms);
		cyc.low_release = now();
		lock_take(&lock_a);
		got = now();
		gpio_pin_set_dt(&led_low, 1);
		if (test == TEST_ONE) {
			high_base = next;
			cyc.high_release = cyc.low_release;
			cyc.med_release = cyc.low_release;
			k_sem_give(&high_start);
			k_sem_give(&med_start);
		} else {
			high_base = next + k_ms_to_ticks_ceil64(HIGH_OFFSET_MS);
			k_timer_start(&high_timer, K_TIMEOUT_ABS_TICKS(high_base), K_NO_WAIT);
			k_timer_start(&med_timer,
				      K_TIMEOUT_ABS_TICKS(next + k_ms_to_ticks_ceil64(MED_OFFSET_MS)),
				      K_NO_WAIT);
		}
		k_sched_unlock();

		if (test == TEST_ONE) {
			k_busy_wait(LOW_CS_US);
		} else if (test == TEST_CHAIN) {
			k_busy_wait(LONG_CS_US);
		} else {
			k_busy_wait(LONG_CS_US / 2);
			lock_take(&lock_b);
			k_busy_wait(LONG_CS_US / 2);
			lock_give(&lock_b);
		}
		gpio_pin_set_dt(&led_low, 0);
		cyc.low_cs = us_between(got, now());
		lock_give(&lock_a);
		cyc.low_resp = us_between(cyc.low_release, now());

		/* HIGH and MED are finished: LOW only runs when they are idle.
		 * All times are in ms.
		 */
		printk("DATA test=%s mode=%s cycle=%u med_work=%u", test_name[test],
		       mode_name[mode], ++n, med_ms);
		print_ms("high_resp", cyc.high_resp);
		print_ms("med_resp", cyc.med_resp);
		print_ms("low_resp", cyc.low_resp);
		print_ms("high_block", cyc.high_block);
		print_ms("high_wait", cyc.high_wait);
		print_ms("high_cs", cyc.high_cs);
		print_ms("med_cs", cyc.med_cs);
		print_ms("low_cs", cyc.low_cs);
		printk(" high_blocks=%u\n", cyc.high_blocks);

		gpio_pin_set_dt(&led_mode, mode == MODE_PIP || (mode == MODE_PCP && (n & 1)));
		next += k_ms_to_ticks_ceil64(CYCLE_MS);
		k_sleep(K_TIMEOUT_ABS_TICKS(next));
	}
}

/* Started by main() once the hardware is ready. */
K_THREAD_DEFINE(high_tid, 1024, high_task, NULL, NULL, NULL, PRIO_HIGH, 0, SYS_FOREVER_MS);
K_THREAD_DEFINE(med_tid, 1024, med_task, NULL, NULL, NULL, PRIO_MED, 0, SYS_FOREVER_MS);
K_THREAD_DEFINE(low_tid, 2048, low_task, NULL, NULL, NULL, PRIO_LOW, 0, SYS_FOREVER_MS);

/* ---------- Boot ---------- */

static void report_reset_cause(void)
{
	uint32_t cause = 0;

	hwinfo_get_reset_cause(&cause);
	hwinfo_clear_reset_cause();

	printk("\nBOOT cause=0x%x watchdog=%d\n", cause, !!(cause & RESET_WATCHDOG));
	if (cause & RESET_WATCHDOG) {
		printk("*** %s: the watchdog reset the board ***\n",
		       crash.magic == CRASH_MAGIC && crash.test != TEST_ONE
			       ? "HIGH WAS BLOCKED" : "PATHFINDER BUG REPRODUCED");
		if (crash.magic == CRASH_MAGIC && crash.mode < MODE_COUNT &&
		    crash.test < TEST_COUNT) {
			printk("CRASH test=%s mode=%s med_work=%u", test_name[crash.test],
			       mode_name[crash.mode], crash.med_ms);
			print_ms("high_blocked", crash.blocked_us);
			printk("\n");
		}
	}
	crash.magic = 0;
}

static int setup_gpio(void)
{
	static struct gpio_callback cb;
	const struct gpio_dt_spec *leds[] = {&led_high, &led_med, &led_low, &led_mode};
	const struct gpio_dt_spec *btns[] = {&btn_work, &btn_mode, &btn_test};
	int err = 0;

	ARRAY_FOR_EACH(leds, i) {
		err |= gpio_pin_configure_dt(leds[i], GPIO_OUTPUT_INACTIVE);
	}
	ARRAY_FOR_EACH(btns, i) {
		err |= gpio_pin_configure_dt(btns[i], GPIO_INPUT);
		err |= gpio_pin_interrupt_configure_dt(btns[i], GPIO_INT_EDGE_TO_ACTIVE);
	}
	/* All buttons are on the same GPIO port on this board. */
	gpio_init_callback(&cb, on_button, BIT(btn_work.pin) | BIT(btn_mode.pin) | BIT(btn_test.pin));
	err |= gpio_add_callback(btn_work.port, &cb);
	return err;
}

static int setup_watchdog(void)
{
	const struct wdt_timeout_cfg cfg = {
		.window.max = WDT_TIMEOUT_MS,
		.callback = on_watchdog,
		.flags = WDT_FLAG_RESET_SOC,
	};

	wdt_channel = wdt_install_timeout(wdt, &cfg);
	if (wdt_channel < 0) {
		return wdt_channel;
	}
	return wdt_setup(wdt, WDT_OPT_PAUSE_HALTED_BY_DBG);
}

int main(void)
{
	int err;

	report_reset_cause();
	lock_init(&lock_a);
	lock_init(&lock_b);

	timing_init();
	timing_start();

	err = setup_gpio();
	if (err) {
		printk("ERROR gpio setup failed (%d)\n", err);
		return 0;
	}
	uart_irq_callback_set(uart, on_uart);
	uart_irq_rx_enable(uart);

	err = setup_watchdog();
	if (err) {
		printk("ERROR watchdog setup failed (%d)\n", err);
		return 0;
	}

	k_thread_start(high_tid);
	k_thread_start(med_tid);
	k_thread_start(low_tid);
	return 0;
}
