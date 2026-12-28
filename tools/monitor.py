#!/usr/bin/env python3
"""Live screen for the Pathfinder board.

    python3 tools/monitor.py        then open http://localhost:8765

Reads the board over USB, saves every measurement to data/run_<time>.csv and
shows the response times and critical sections in the browser.
Needs only the Python standard library. Only one program can read the board at
a time, so close any other serial monitor first.
"""

import argparse
import csv
import glob
import json
import os
import re
import select
import termios
import threading
import time
import tty
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

HERE = Path(__file__).resolve().parent
DATA_DIR = HERE.parent / "data"

MODES = {"SEM": 0, "PIP": 1, "PCP": 2}
TESTS = {"one": 0, "chain": 1, "deadlock": 2}
# What "Run full test" steps through. Modes that end in a watchdog reset go last.
PLAN = {
    "one": (["PIP", "PCP", "SEM"], [100, 400, 700, 1000, 1300]),
    "chain": (["PIP", "PCP", "SEM"], [100, 700, 1300]),
    "deadlock": (["PCP", "PIP", "SEM"], [100]),
}
TEST_SAMPLES = 3
MAX_WORK = 1300

TIMES = ["high_resp", "med_resp", "low_resp", "high_block", "high_wait",
         "high_cs", "med_cs", "low_cs"]
FIELDS = ["time", "event", "test", "mode", "med_work", "cycle"] + TIMES + ["high_blocks"]
PAIR = re.compile(r"(\w+)=(\S+)")


class Board:
    def __init__(self, port):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
        attrs = termios.tcgetattr(self.fd)
        attrs[2] |= termios.CLOCAL | termios.CREAD
        attrs[4] = attrs[5] = termios.B115200
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        self.buf = b""

    def close(self):
        os.close(self.fd)

    def send(self, text):
        os.write(self.fd, text.encode())

    def lines(self, seconds):
        """Yield lines from the board until the time is up."""
        end = time.monotonic() + seconds
        while (left := end - time.monotonic()) > 0:
            if not select.select([self.fd], [], [], left)[0]:
                return
            chunk = os.read(self.fd, 4096)
            if not chunk:
                raise OSError("board disconnected")
            self.buf += chunk
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                yield raw.decode(errors="replace").strip()


def parse(line):
    """Turn a DATA or CRASH line into a row. Damaged lines give None."""
    kind, _, rest = line.partition(" ")
    if kind not in ("DATA", "CRASH"):
        return None
    v = dict(PAIR.findall(rest))
    try:
        row = {"time": datetime.now().isoformat(timespec="milliseconds"),
               "test": v["test"], "mode": v["mode"], "med_work": int(v["med_work"])}
        if row["mode"] not in MODES or row["test"] not in TESTS:
            return None
        if kind == "CRASH":
            # HIGH never finished, so only its blocking time so far is known.
            return row | {"event": "watchdog_reset", "high_block": float(v["high_blocked"])}
        return row | {"event": "cycle", "cycle": int(v["cycle"]),
                      "high_blocks": int(v["high_blocks"])} | {t: float(v[t]) for t in TIMES}
    except (KeyError, ValueError):
        return None


class Monitor:
    def __init__(self, port):
        self.fixed_port = port
        self.board = None
        self.rows = []
        self.changed = threading.Condition()
        self.test = ""  # progress text while the full test runs
        self.error = ""
        DATA_DIR.mkdir(exist_ok=True)
        self.path = DATA_DIR / f"run_{datetime.now():%Y-%m-%d_%H-%M-%S}.csv"
        self.file = open(self.path, "w", newline="")
        self.csv = csv.DictWriter(self.file, FIELDS, restval="")
        self.csv.writeheader()

    def add(self, row):
        with self.changed:
            self.csv.writerow(row)
            self.file.flush()
            self.rows.append(row)
            self.changed.notify_all()

    def connect(self):
        ports = [self.fixed_port] if self.fixed_port else sorted(
            glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyACM*"))
        for port in ports:
            try:
                board = Board(port)
            except OSError:
                continue
            for line in board.lines(4):
                if line.startswith("DATA "):
                    return board
            board.close()
        return None

    def read_forever(self):
        while True:
            try:
                self.board = self.connect()
                while self.board:
                    for line in self.board.lines(1):
                        if row := parse(line):
                            self.add(row)
            except OSError:
                pass
            if self.board:
                self.board.close()
                self.board = None
            time.sleep(1)

    def set(self, test=None, mode=None, work=None):
        board = self.board
        if not board:
            raise RuntimeError("The board is not connected.")
        text = "\n"
        if work is not None:
            text += f"w{work}\n"
        if mode is not None:
            text += f"m{MODES[mode]}\n"
        if test is not None:
            text += f"s{TESTS[test]}\n"
        board.send(text)

    def measure(self, test, mode, work):
        """Wait for enough cycles. Returns False if the watchdog reset the board."""
        with self.changed:
            first = len(self.rows)
        self.set(test, mode, work)
        end = time.monotonic() + (TEST_SAMPLES + 4) * 1.5
        with self.changed:
            while True:
                new = [r for r in self.rows[first:]
                       if r["test"] == test and r["mode"] == mode and r["med_work"] == work]
                if any(r["event"] == "watchdog_reset" for r in new):
                    return False
                if len(new) >= TEST_SAMPLES:
                    return True
                if not self.changed.wait(end - time.monotonic()):
                    raise RuntimeError(f"No data for {mode} with {work} ms of work.")

    def run_test(self, test):
        modes, works = PLAN[test]
        try:
            for i, mode in enumerate(modes):
                for j, work in enumerate(works):
                    step = i * len(works) + j + 1
                    self.test = (f"Step {step} of {len(modes) * len(works)}: "
                                 f"{mode}, {work} ms of MED work")
                    if not self.measure(test, mode, work):
                        break
        except (RuntimeError, OSError) as e:
            self.error = f"Test stopped. {e}"
        finally:
            self.test = ""

    def start_test(self, test):
        with self.changed:
            if self.test:
                raise RuntimeError("The test is already running.")
            if not self.board:
                raise RuntimeError("The board is not connected.")
            self.error = ""
            self.test = "Starting"
        threading.Thread(target=self.run_test, args=(test,), daemon=True).start()

    def state(self, since):
        with self.changed:
            return {"rows": self.rows[since:], "total": len(self.rows),
                    "connected": self.board is not None, "test": self.test,
                    "error": self.error, "file": f"data/{self.path.name}"}


def make_handler(mon):
    class Handler(BaseHTTPRequestHandler):
        def reply(self, code, body, kind="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            url = urlparse(self.path)
            if url.path == "/":
                self.reply(200, (HERE / "monitor.html").read_bytes(), "text/html; charset=utf-8")
            elif url.path == "/state":
                since = parse_qs(url.query).get("since", ["0"])[0]
                self.reply(200, mon.state(int(since) if since.isdigit() else 0))
            else:
                self.reply(404, {"error": "not found"})

        def do_POST(self):
            # Other websites cannot send this content type without permission.
            if self.headers.get("Content-Type") != "application/json":
                return self.reply(415, {"error": "expected JSON"})
            try:
                body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))))
                test = body.get("test")
                if test is not None and test not in TESTS:
                    raise ValueError("unknown test")
                if self.path == "/test":
                    mon.start_test(test or "one")
                elif self.path == "/set":
                    mode, work = body.get("mode"), body.get("work")
                    if mode is not None and mode not in MODES:
                        raise ValueError("unknown mode")
                    if work is not None and not (type(work) is int and 0 <= work <= MAX_WORK):
                        raise ValueError(f"work must be 0 to {MAX_WORK} ms")
                    if mon.test:
                        raise RuntimeError("Wait until the test has finished.")
                    mon.set(test, mode, work)
                else:
                    return self.reply(404, {"error": "not found"})
                self.reply(200, {"ok": True})
            except (ValueError, AttributeError, RuntimeError, OSError) as e:
                self.reply(400, {"error": str(e)})

        def log_message(self, *args):
            pass

    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--serial", help="serial port of the board (default: find it)")
    ap.add_argument("--port", type=int, default=8765, help="web page port")
    args = ap.parse_args()

    mon = Monitor(args.serial)
    threading.Thread(target=mon.read_forever, daemon=True).start()
    print(f"Open http://localhost:{args.port}   saving to {mon.path}", flush=True)
    try:
        ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(mon)).serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
