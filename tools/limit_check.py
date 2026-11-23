#!/usr/bin/env python3
"""Watch the limit switches live, with no motion. Press each switch by hand.

    python3 tools/limit_check.py [--port /dev/cu.usbserial-XXXX]

Opening the port resets the Uno (it boots idle, nothing moves).
"""
import argparse
import glob
import time

import serial


def decode(lim):
    out = []
    if lim & 8:
        out.append("X motor 1 (D9)")
    if lim & 16:
        out.append("X motor 2 (D10)")
    if lim & 2:
        out.append("Y (D11)")
    if lim & 4:
        if lim & 128:
            out.append("Z- top (Abort A0)")
        if lim & 1024:
            out.append("Z+ bottom (Hold A1)")
    return ", ".join(out) or "none pressed"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=(glob.glob("/dev/cu.usbserial*") or ["/dev/ttyUSB0"])[0])
    args = ap.parse_args()
    s = serial.Serial(args.port, 115200, timeout=0.1)
    print(f"{args.port}: press each switch by hand, Ctrl-C to quit")
    last, t = None, 0
    try:
        while True:
            if time.time() - t > 0.3:
                s.write(b"?\n")
                t = time.time()
            line = s.readline().decode(errors="replace").strip()
            if line.startswith("@BOOT"):
                print(line)
            if not line.startswith("@S "):
                continue
            f = line.split()
            if len(f) < 13:
                continue
            lim = int(f[11])  # @S state pos*3 target*3 speed*3 lim ...
            if lim != last:
                print(f"{time.strftime('%H:%M:%S')}  {decode(lim)}")
                last = lim
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
