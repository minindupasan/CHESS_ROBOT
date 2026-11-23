"""
Drive the simulated robot square by square with the last simulator calibration, and watch
in a 3D view you can turn, where the jaws really land (the red beacon: a beam down from the
jaw centre and a cross on the mat).

    python3 gantry_calibrate.py --sim --rotation 0      # first: calibrate (writes sim_out/)
    python3 -m sim.view3d                               # then: check the squares
    python3 -m sim.view3d --square a1 --camera          # also show the overhead camera

3D view:  drag = turn   mouse wheel or + / - = zoom   i j k l = tilt / turn
Squares:  w / s = rank + / -   a / d = file - / +   c = tour of the four corners
          z = lower the jaws to the pick height and up again   q / Esc = quit
"""
import argparse
import json
import os
import time

import cv2
import numpy as np

from board_vision import square_to_cell
from gantry_calibrate import CELL, FILES, Machine, SIM_WIN
from sim import world as sim_world


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--calib-file", default=os.path.join(sim_world.ROOT, "sim_out", "gantry_motor_calibration.json"))
    ap.add_argument("--square", default="e4")
    ap.add_argument("--camera", action="store_true", help="also show the overhead camera's picture")
    args = ap.parse_args()

    try:
        res = json.load(open(args.calib_file))
        game = res["game"]
    except (OSError, ValueError, KeyError, TypeError):
        raise SystemExit(f"No calibration with square positions in {args.calib_file}: run "
                         "python3 gantry_calibrate.py --sim --rotation 0 first (with the touch-off).")
    rot = int(res["rotation"])
    shift = int(game.get("x_shift") or 0)        # the run moved X 0; this fresh Uno still has the old one
    squares = {q: (v[0] + shift, v[1]) for q, v in game["squares"].items()}
    z_pick = game.get("zPick")

    world, link, cam = sim_world.make(overview=True)
    g = link.sim
    state = {"key": -1, "mouse": False}

    def ui():
        ov = cam.overview
        if ov is not None:
            cv2.imshow(SIM_WIN, ov)
            if not state["mouse"]:
                cv2.setMouseCallback(SIM_WIN, cam.on_mouse)
                state["mouse"] = True
        if args.camera:
            f = cam.latest()
            cv2.imshow("simulated camera", cv2.resize(f, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA))
        k = cv2.waitKey(1) & 0xFF
        if k != 255 and not cam.on_key(k):
            state["key"] = k

    def report(sq):
        col, row = square_to_cell(FILES.index(sq[0]), int(sq[1]) - 1, rot)
        c = np.array([(col + 0.5) * CELL, (row + 0.5) * CELL])
        jaw = world.finger_point(*g.physical_now())
        err = jaw[:2] - c
        cam.hud = [f"square {sq}: steps {list(squares[sq])}",
                   f"jaws at ({jaw[0]:.1f}, {jaw[1]:.1f}) mm, h {jaw[2]:.0f};  centre ({c[0]:.0f}, {c[1]:.0f})",
                   f"off by {np.linalg.norm(err):.2f} mm  (x {err[0]:+.2f}, y {err[1]:+.2f})"]
        cam.view_dirty = True
        print(f"{sq}: steps {list(squares[sq])}  jaws off the centre by {np.linalg.norm(err):.2f} mm "
              f"(x {err[0]:+.2f}, y {err[1]:+.2f})")
        return float(np.linalg.norm(err))

    m = Machine(link, lambda force=False: ui())
    print("homing the simulated robot ...")
    m.hello()
    m.home()

    def goto(sq):
        m.move(z=0)
        m.move(*squares[sq])
        return report(sq)

    sq = args.square
    goto(sq)
    print(__doc__.split("3D view:")[1])
    while True:
        state["key"] = -1
        while state["key"] == -1:
            ui()
            m.pump()
            time.sleep(0.03)
        k = chr(state["key"]) if state["key"] < 128 else ""
        if k in ("q", "\x1b"):
            break
        f, r = FILES.index(sq[0]), int(sq[1])
        if k in "wsad" and k:
            f = min(7, max(0, f + {"a": -1, "d": 1}.get(k, 0)))
            r = min(8, max(1, r + {"w": 1, "s": -1}.get(k, 0)))
            sq = f"{FILES[f]}{r}"
            goto(sq)
        elif k == "c":
            errs = [goto(q) for q in ("a1", "h1", "h8", "a8")]
            sq = "a8"
            print(f"corners: worst {max(errs):.2f} mm")
        elif k == "z":
            if z_pick is None:
                print("no pick height in the calibration (the touch-off didn't lower Z)")
                continue
            m.move(z=z_pick)
            report(sq)
            for _ in range(20):           # a moment down there to look
                ui()
                time.sleep(0.05)
            m.move(z=0)
            report(sq)
    cam.close()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
