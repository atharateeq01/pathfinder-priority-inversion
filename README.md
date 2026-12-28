# Mars Pathfinder priority inversion

In 1997 the Mars Pathfinder lander kept resetting itself. A high-priority task was waiting for a lock held by a low-priority task, while a medium-priority task kept the low one from finishing. This is called *priority inversion*.

This project reproduces that bug on a real board, an nRF52840 DK running Zephyr. It then compares two ways to fix it: the Priority Inheritance Protocol (PIP) and the Priority Ceiling Protocol (PCP).

## Results

Worst-case response time of the high-priority task, measured on the board:

| Test | No protocol | PIP | PCP |
|---|---|---|---|
| One lock (700 ms of MED work) | 705.1 ms | 5.09 ms | 5.07 ms |
| Two locks (700 ms of MED work) | 738.2 ms | 38.2 ms, blocked twice | 18.2 ms, blocked once |
| Deadlock (100 ms of MED work) | watchdog reset | watchdog reset | 18.2 ms |

With one lock and 1000 ms of MED work, the bug makes the watchdog reset the board, as it did on Mars.

## The three tasks

| Task | Priority | Period | What it does |
|---|---|---|---|
| HIGH, bus manager | 1 | 125 ms | Uses the locks. The only task that feeds the watchdog. |
| MED, communications | 2 | 1500 ms | Long busy work. Uses lock B in the two-lock test. |
| LOW, weather task | 3 | 1500 ms | Holds lock A when HIGH needs it. |

In Zephyr a lower number means a higher priority. The watchdog resets the board if HIGH does not feed it for 1 second.

## The three tests

- **One lock:** the Pathfinder bug. LOW holds the lock that HIGH needs, and MED keeps LOW from finishing.
- **Two locks:** HIGH needs lock A, held by LOW, and then lock B, held by MED.
- **Deadlock:** LOW takes lock A and then B, while HIGH takes B and then A.

## What we learned

- **Without a protocol, blocking has no limit.** LOW's critical section is only 4 ms of work, but HIGH waits for all of MED's work too.
- **With one lock, PIP and PCP are equally good.** HIGH waits for one critical section of LOW, about 4 ms.
- **PIP allows chained blocking.** With two locks HIGH waits for LOW and then again for MED. PCP limits this to a single wait.
- **PIP does not prevent deadlock.** Raising a priority does not help two tasks that wait for each other. PCP avoids it, because HIGH cannot start while LOW holds a lock that HIGH may need.
- **The fix has a cost.** MED finishes a little later, because LOW's critical section and HIGH now run first.

PCP here is the *immediate* version: a task gets the ceiling priority as soon as it takes a lock. The ceiling is the highest priority of any task that uses that lock.

## Run it

You need an nRF52840 DK (PCA10056) and a micro-USB cable. Connect the USB port next to the power switch. No sensors or wires are needed. The scripts were written for and tested on macOS.

**1. Install the tools**
- [Cursor](https://cursor.com) with Nordic's *nRF Connect* extension
- nRF Connect SDK v3.4.3, installed through that extension
- [SEGGER J-Link](https://www.segger.com/downloads/jlink/)

**2. Build the firmware and copy it to the board**

```bash
./tools/build.sh flash
```

**3. Start the live screen**, then open <http://localhost:8765>

```bash
python3 tools/monitor.py
```

The page has a step-by-step simulation and shows the live measurements. **Run full test** measures the selected test on the board. Every cycle is saved to a new file in `data/`.

## Buttons and LEDs

| Button | Action | LED | Meaning |
|---|---|---|---|
| 1 | 100 ms more MED work | 1 | HIGH is running |
| 2 | Next protocol | 2 | MED is running |
| 3 | Next test | 3 | LOW holds a lock |
| | | 4 | Off: no protocol, on: PIP, blinking: PCP |

## Files

| File | Content |
|---|---|
| `src/main.c` | Firmware: tasks, locks, watchdog and time measurement |
| `tools/monitor.py` | Reads the board, saves the data and serves the web page |
| `tools/monitor.html` | The web page with the simulation and charts |
| `tools/build.sh` | Builds and flashes the firmware |
| `data/` | Measurements from the board, times in ms |

## License

[MIT](LICENSE)
