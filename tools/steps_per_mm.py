#!/usr/bin/env python3
"""Measure the motors' steps per mm with the camera and the gripper ArUco markers.

    python3 tools/steps_per_mm.py --server http://localhost:8080            # X and Y
    python3 tools/steps_per_mm.py --server http://localhost:8080 --axes x --step 1600 --count 6
    python3 tools/steps_per_mm.py --port /dev/cu.usbserial-XXXX              # straight to the Arduino

From wherever the gripper is now, it steps one axis forward `count` times by `step`
steps, then back again, and at each stop measures marker 6 (the flat one on the
gripper). Z is not moved, so the marker travels in a flat plane at a fixed height
above the mat. The camera ray through the marker, cut with that plane, gives its
position in mm; a straight-line fit of mm against steps gives steps/mm.

The height matters (10 mm wrong = about 2 % wrong steps/mm), so it is measured from
the marker's apparent size, after checking that size measurement on the four corner
markers, which lie on the mat (height 0) and are 43.1 mm.

No homing needed. Keep the gripper over or near the board, with room for
count * step steps in the + direction (or give a negative --step).
"""
import argparse
import json
import time

import cv2
import numpy as np

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))  # repo root

import aruco_pose as AP
import gantry_calibrate as GC
from board_vision import find_board
from gantry import GantryLink

CELL = AP.CELL_MM
OUT_FILE = "steps_per_mm.json"


def find_mat(cam):
    frame = cam.latest()
    H, W = frame.shape[:2]
    k = min(1.0, 1200 / W)
    r = None
    for _ in range(30):
        frame = cam.latest()
        r = find_board(cv2.resize(frame, None, fx=k, fy=k, interpolation=cv2.INTER_AREA))
        if r["ok"]:
            break
        time.sleep(0.2)
    if not r or not r["ok"]:
        raise SystemExit("Board not found: " + (r["message"] if r else ""))
    corners = np.float64(r["corners"]) / k
    intr = AP.Intrinsics(W, H)
    f, why = AP.focal_from_rectangle(corners, W, H, (AP.MAT_COLS * CELL, AP.MAT_ROWS * CELL))
    if f is None:
        raise SystemExit("No focal length from the mat: " + why)
    intr.K = np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1]])
    mat = AP.mat_pose(corners, intr)
    return frame, corners, intr, mat


def apparent_side(flat, size, D):
    """Marker side as cast onto the mat (mm), from flat_pose's height."""
    return size * D / (D - flat["height"])


def run(args, cam=None, link=None):
    cam = cam or GC.Camera(args.camera, args.width, args.height)
    det = GC.make_detector()
    window = not args.no_window
    trail = []

    def ui():
        if not window:
            return
        f = cam.latest().copy()
        for uv in trail:
            cv2.circle(f, tuple(int(v) for v in uv), 6, (0, 200, 255), -1)
        for mid, pts in GC.detect(det, f, [args.id]).items():
            cv2.polylines(f, [np.int32(pts)], True, (255, 0, 255), 3)
        k = 1200 / f.shape[1]
        cv2.imshow("steps per mm", cv2.resize(f, None, fx=k, fy=k))
        if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
            raise GC.Abort()

    # ---- the mat, and how far the corner markers' size reading is off
    frame, corners, intr, mat = find_mat(cam)
    Rm, tm = mat
    C = -Rm.T @ tm
    D = -C[2]
    print(f"Board found. Camera {D:.0f} mm above the mat.")
    meas0 = GC.measure(cam, det, [0, 1, 2, 3], 6, 0.0, ui, args.board_size, intr, mat)
    ks = []
    for mid, d in sorted(meas0.items()):
        fl = AP.flat_pose(d["pts"], args.board_size, intr, mat)
        if fl:
            kk = apparent_side(fl, args.board_size, D) / args.board_size     # 1.0 = reads right
            ks.append((np.array(fl["mat_xy"]), kk))
            print(f"  corner marker {mid}: reads {fl['height']:+.1f} mm (should be 0)  -> size factor {kk:.4f}")
    if not ks:
        print("  no corner markers seen: marker heights are not corrected")

    # One factor for the whole picture: the corners disagree with each other by lens
    # distortion, which is too uneven to correct marker by marker.
    k_mean = float(np.mean([k for _, k in ks])) if ks else 1.0
    if ks:
        print(f"  size factor used: {k_mean:.4f} (corners spread {np.std([k for _, k in ks]) * 100:.1f} %)")

    def size_factor(xy):
        return k_mean

    # ---- the machine
    if link is None:
        if args.server:
            link = GC.RemoteGantry(args.server)
        else:
            link = GantryLink(port=args.port)
            if link.sim is not None:
                raise SystemExit("No Arduino found: plug it in, give --port, or use --server.")
    GC._LINK[0] = link
    m = GC.Machine(link, ui)
    m.hello()
    t_end = time.time() + 300
    while m.st["state"] == "HOME" and time.time() < t_end:     # homing still running: wait for it
        m.pump()
        ui()
        time.sleep(0.05)
    if m.alarm or m.st["state"] == "ALARM":
        raise SystemExit("The controller is in ALARM: home it (or send 'unlock') first, then run again.")
    start = list(m.st["pos"])
    print(f"Controller at {start}.")

    def look(h_fixed=None):
        """Marker position (mat mm) and height, or None. Give h_fixed to compare positions:
        height noise of a few mm would otherwise shift the position by as much."""
        meas = GC.measure(cam, det, [args.id], args.frames, args.settle, ui, args.size, intr, mat)
        if args.id not in meas:
            return None
        d = meas[args.id]
        fl = AP.flat_pose(d["pts"], args.size, intr, mat)
        side = apparent_side(fl, args.size, D) / size_factor(np.array(fl["mat_xy"]))
        h = D * (1 - args.size / side)
        return d, h, GC.ray_to_height(d["uv"], h if h_fixed is None else h_fixed, intr, mat)

    def probe(axis):
        """Small test moves: which way +steps moves the marker, and roughly how far.
        Starts tiny and doubles, heading away from any pressed switch."""
        i = "xyz".index(axis)
        lim = m.link.status["lim"] if getattr(m.link, "status", None) else 0
        sign = -1 if (lim >> i & 1 and lim >> (8 + i) & 1) else 1      # pressed at the + end: probe -
        here = list(m.st["pos"])
        r0 = look()
        if r0 is None:
            raise SystemExit(f"Marker {args.id} not seen: put the gripper where the camera sees it.")
        n = 10
        while True:
            m.move(**{axis: here[i] + sign * n})
            r1 = look(r0[1])
            m.move(**{axis: here[i]})
            if r1 is None:
                raise SystemExit(f"Marker {args.id} lost during the {axis.upper()} test move.")
            dmm = r1[2] - r0[2]
            dist = float(np.linalg.norm(dmm))
            if dist >= 5.0 or n >= 5120:
                break
            n *= 2
        if dist < 0.5:
            raise SystemExit(f"{axis.upper()} did not move the marker ({dist:.2f} mm for {n} steps): drivers on? right axis?")
        v = dmm / (sign * n)                       # mm per +step
        print(f"  {axis.upper()} test: {n} steps moved the marker {dist:.1f} mm "
              f"(about {n / dist:.1f} steps/mm), +steps go {np.degrees(np.arctan2(v[1], v[0])):+.0f} deg on the mat")
        return v, r0

    BOARD_C = np.array([4 * CELL, 4 * CELL])           # middle of the chessboard (columns 0-7)
    MAT_LO, MAT_HI = np.array([15.0, 15.0]), np.array([AP.MAT_COLS * CELL - 15.0, AP.MAT_ROWS * CELL - 15.0])

    def plan(v, p0):
        """Step size and sign for about args.travel mm toward the board middle, ending over the mat."""
        u = v / np.linalg.norm(v)
        sign = 1 if (BOARD_C - p0) @ u >= 0 else -1
        d = sign * u
        room = np.inf                                  # how far along d before leaving the mat area
        for k in range(2):
            if abs(d[k]) > 1e-6:
                lim = MAT_HI[k] if d[k] > 0 else MAT_LO[k]
                room = min(room, (lim - p0[k]) / d[k])
        travel = min(args.travel, max(room, 0))
        if travel < 30:
            raise SystemExit(f"Only {travel:.0f} mm of room toward the board: move the gripper over the board first.")
        step = int(round(travel / args.count / np.linalg.norm(v))) * sign
        return step, travel

    results = {}
    try:
        for axis in args.axes:
            i = "xyz".index(axis)
            if args.step:
                step = args.step
            else:
                v, r0 = probe(axis)
                step, travel = plan(v, r0[2])
                print(f"  {axis.upper()}: {args.count} moves of {step:+d} steps (~{travel:.0f} mm, toward the board middle)")
            # the first point is one step out, so it is reached moving the same way as the
            # outward pass (backlash taken up), without backing toward a limit first
            seq = [start[i] + k * step for k in range(1, args.count + 2)]
            seq = seq + seq[-2::-1]                          # out, then back
            rows = []
            for n, s in enumerate(seq):
                m.move(**{axis: s})
                meas = GC.measure(cam, det, [args.id], args.frames, args.settle, ui, args.size, intr, mat)
                if args.id not in meas:
                    print(f"  {axis.upper()} {s}: marker {args.id} not seen - skipped")
                    continue
                d = meas[args.id]
                fl = AP.flat_pose(d["pts"], args.size, intr, mat)
                side = apparent_side(fl, args.size, D) / size_factor(np.array(fl["mat_xy"]))
                h = D * (1 - args.size / side)
                trail.append(d["uv"])
                rows.append({"steps": int(s), "uv": d["uv"], "h": h, "out": n <= args.count,
                             "jitter": d["jitter"]})
                print(f"  {axis.upper()} {s:7d}: marker at px ({d['uv'][0]:.1f}, {d['uv'][1]:.1f}), "
                      f"height {h:.1f} mm, jitter {d['jitter']:.2f} px")
            m.move(**{axis: start[i]})
            if len(rows) < 4:
                print(f"{axis.upper()}: too few measurements")
                continue
            h = float(np.median([r["h"] for r in rows]))
            P = np.array([GC.ray_to_height(r["uv"], h, intr, mat) for r in rows]) * args.cell / CELL
            S = np.array([r["steps"] for r in rows], float)
            out = np.array([r["out"] for r in rows])
            # straight line through the outward points: P = P0 + v * S
            A = np.c_[np.ones(out.sum()), S[out]]
            coef, *_ = np.linalg.lstsq(A, P[out], rcond=None)
            v = coef[1]
            mm_per_step = float(np.linalg.norm(v))
            spm = 1.0 / mm_per_step
            u = v / mm_per_step
            along = (P - coef[0]) @ u
            resid = P[out] - A @ coef
            rms = float(np.sqrt(np.mean(np.sum(resid ** 2, 1))))
            # backlash: the return pass at the same steps sits behind the outward pass
            bl = []
            for s in set(S[~out]):
                a, b = along[out & (S == s)], along[~out & (S == s)]
                if len(a) and len(b):
                    bl.append(float(b.mean() - a.mean()) * np.sign(step))
            # how much the answer moves if the height is 10 mm off
            dh = 10.0
            spm_hi = spm * (D - h) / (D - h - dh)
            ang = float(np.degrees(np.arctan2(u[1], u[0])))
            results[axis] = {"steps_per_mm": spm, "mm_per_step": mm_per_step, "height_mm": h,
                             "line_rms_mm": rms, "backlash_mm": float(np.mean(bl)) if bl else None,
                             "direction_deg": ang, "travel_mm": float(abs(along[out].max() - along[out].min())),
                             "points": [{"steps": r["steps"], "uv": [float(v) for v in r["uv"]], "out": bool(r["out"])}
                                        for r in rows]}
            print(f"\n{axis.upper()}: {spm:.2f} steps/mm  ({mm_per_step * 1000:.2f} um per step, "
                  f"{spm * 10:.0f} steps per cm)")
            print(f"   travelled {results[axis]['travel_mm']:.1f} mm for {abs(S[out].max() - S[out].min()):.0f} steps, "
                  f"straight within {rms:.2f} mm RMS, direction {ang:+.1f} deg from the mat's columns")
            print(f"   gripper plane {h:.0f} mm above the mat; if that is 10 mm off, steps/mm would be "
                  f"{spm_hi:.2f} ({(spm_hi / spm - 1) * 100:+.1f} %)")
            if bl:
                print(f"   backlash {np.mean(bl):.2f} mm")
            print()
    except GC.Abort:
        print("Stopped.")
        m.stop()
    finally:
        if window:
            cv2.destroyAllWindows()
        try:
            cam.close()
        except Exception:
            pass

    if results:
        if "x" in results and "y" in results:
            ux = np.array([np.cos(np.radians(results["x"]["direction_deg"])), np.sin(np.radians(results["x"]["direction_deg"]))])
            uy = np.array([np.cos(np.radians(results["y"]["direction_deg"])), np.sin(np.radians(results["y"]["direction_deg"]))])
            between = float(np.degrees(np.arccos(abs(ux @ uy))))
            print(f"X and Y are {between:.2f} deg apart (90 = square).")
        print("Dashboard > Settings > Steps / mm: " +
              "  ".join(f"{a.upper()} {r['steps_per_mm']:.2f}" for a, r in results.items()))
        if abs(args.cell - CELL) < 1e-9:
            print(f"(mm here assume {CELL:.0f} mm chess squares; if a tape says otherwise, rerun with --cell <mm>)")
            if ks:
                sigma = 1.0 / float(np.mean([k for _, k in ks]))
                print(f"(the {args.board_size} mm corner markers, taken as the ruler instead, say the squares are "
                      f"{CELL * sigma:.1f} mm; then: " +
                      "  ".join(f"{a.upper()} {r['steps_per_mm'] / sigma:.2f}" for a, r in results.items()) + " steps/mm)")
        with open(OUT_FILE, "w") as f:
            json.dump({"time": time.strftime("%Y-%m-%d %H:%M:%S"), "cell_mm": args.cell, "results": results}, f, indent=1)
        print("Saved", OUT_FILE)
    return results


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--server", help="game server URL, e.g. http://localhost:8080")
    ap.add_argument("--port", help="Arduino serial port (instead of --server)")
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--width", type=int, default=2592)
    ap.add_argument("--height", type=int, default=1520)
    ap.add_argument("--axes", nargs="+", default=["x", "y"], choices=["x", "y"])
    ap.add_argument("--step", type=int, default=0,
                    help="steps per move, negative = the - direction (default 0: test-move first, then head for the board)")
    ap.add_argument("--travel", type=float, default=100.0, help="mm to cover per axis when --step is auto")
    ap.add_argument("--count", type=int, default=5, help="moves out (and as many back)")
    ap.add_argument("--frames", type=int, default=8)
    ap.add_argument("--settle", type=float, default=0.6)
    ap.add_argument("--id", type=int, default=6, help="gripper marker to track (flat one)")
    ap.add_argument("--size", type=float, default=22.5, help="gripper marker size, mm")
    ap.add_argument("--board-size", type=float, default=43.1, help="corner marker size, mm")
    ap.add_argument("--cell", type=float, default=CELL, help="real chess square size, mm (tape-measured)")
    ap.add_argument("--no-window", action="store_true")
    args = ap.parse_args()
    try:
        run(args)
    except KeyboardInterrupt:
        if GC._LINK[0] is not None:
            GC._LINK[0].send("stop\n")
            print("\nStopped the machine.")


if __name__ == "__main__":
    main()
