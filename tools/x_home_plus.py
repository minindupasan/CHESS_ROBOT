#!/usr/bin/env python3
"""Switch X homing to the + end (both X motors' + switches) and measure the X travel.

    python3 tools/x_home_plus.py                                 # Arduino on this computer's USB
    python3 tools/x_home_plus.py --server http://<pi>:8080       # through the game server

Homing at the + end puts X at its full travel (firmware: home position = travel), so
the travel must be known or every board position would be negative. This script:
  1. homes X at the - end as before (positions = steps from the X- switches),
  2. creeps X toward + until a + switch trips (limit alarm, expected), reads where,
  3. sets  x hdir 1, x travel <trip - backoff>, saves, and homes X at the + end.
Board positions keep the same numbers as before (still counted from the - end), and
X gets soft limits [0, travel] as a bonus. Y and Z are not touched (they home at -).
Keep hands clear: X moves the whole length of its rail.
"""
import argparse
import queue
import time

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))  # repo root

from gantry import GantryError, GantryLink


class Talk:
    def __init__(self, link):
        self.link, self.q = link, link.subscribe()
        self.pos, self.state, self.cfg = None, None, {}

    def lines(self, timeout):
        end = time.time() + timeout
        while time.time() < end:
            try:
                line = self.q.get(timeout=0.1)
            except queue.Empty:
                yield None
                continue
            p = line.split()
            if line.startswith("@S ") and len(p) >= 16 and all(v.lstrip("-").isdigit() for v in p[2:5]):
                self.state, self.pos = p[1], [int(v) for v in p[2:5]]
            elif line.startswith("@C ") and len(p) >= 11:
                self.cfg[p[1]] = p[2:]
            yield line
        raise GantryError("timed out")

    def status(self):
        self.link.send("?\n")
        self.link.send("cfg\n")
        for line in self.lines(10):
            if line is None:
                self.link.send("?\n")
                self.link.send("cfg\n")
            elif self.pos is not None and "X" in self.cfg:
                return

    def home_x(self):
        self.link.cmd("home x", timeout=10)
        for line in self.lines(240):
            if line and line.startswith("@HOME X ok"):
                break
            if line and (line.startswith("@HOME X fail") or line.startswith("@ALARM")):
                raise GantryError(line)
        self.status()
        return self.pos[0]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port")
    ap.add_argument("--server")
    ap.add_argument("--speed", type=int, default=350, help="speed toward X+, steps/s (350 = 56 mm/s, same as the X homing seek)")
    args = ap.parse_args()
    if args.server:
        from gantry_calibrate import RemoteGantry
        link = RemoteGantry(args.server)
    else:
        link = GantryLink(port=args.port)
        if link.sim is not None:
            raise SystemExit("No Arduino found: plug it in, give --port, or use --server.")
        time.sleep(2.5)                                   # opening the port resets the Uno
    t = Talk(link)
    t.status()
    if t.state == "ALARM":
        link.cmd("unlock")
    backoff = int(float(t.cfg["X"][4]))

    try:
        print("1/3  homing X at the - end ...")
        link.cmd("set x hdir -1")
        link.cmd("set x travel 0")
        x0 = t.home_x()
        print(f"     X homed at {x0}")

        print(f"2/3  creeping toward X+ at {args.speed} steps/s until a + switch trips ...")
        tripped, last_jog = None, 0.0
        for line in t.lines(300):
            if time.time() - last_jog > 0.25:             # firmware stops a jog after 400 ms of silence
                link.send(f"jog x 1 {args.speed}\n")
                last_jog = time.time()
            if line and line.startswith("@ALARM"):
                tripped = line
                break
        if "limit X+" not in tripped:
            raise GantryError(f"stopped by '{tripped}', not by an X+ switch")
        t.status()
        trip = t.pos[0]
        travel = trip - backoff
        print(f"     X+ switch at {trip} steps ({trip / 6.25:.0f} mm at 6.25 steps/mm) -> travel {travel}")
        link.cmd("unlock")

        print("3/3  homing X at the + end ...")
        link.cmd("set x hdir 1")
        link.cmd(f"set x travel {travel}")
        link.cmd("save")
        x1 = t.home_x()
        print(f"     X homed at {x1} (expected {travel})")
    except (GantryError, KeyboardInterrupt) as e:
        link.send("stop\n")
        raise SystemExit(f"Stopped: {e}. X config not saved unless step 3 was reached; check with 'cfg'.")
    print(f"\nDone: X homes at the + end, X soft limits 0..{travel}. Saved to EEPROM.")
    print("Home all ('home') once to check: Z first, then X at +, Y at -.")


if __name__ == "__main__":
    main()
