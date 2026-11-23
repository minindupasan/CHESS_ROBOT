"""
ArUco marker tracker.

Finds ArUco markers in the camera picture (or an image / video file) and reports,
for each one: its ID, centre in pixels, rotation and size. With --board it also
says where the marker is on the 12 x 8 mat: the chess square (e.g. "e4") or
capture slot under it, and its position in millimetres from the mat's top-left
corner. That uses the board corners saved by "Find board" (grid_corners.json),
or finds the board itself with --find-board.

Examples:
  python3 tools/aruco_tracker.py                          live, camera 0, DICT_4X4_50
  python3 tools/aruco_tracker.py --camera 1 --ids 0 1     only report markers 0 and 1
  python3 tools/aruco_tracker.py --board                  also map markers onto the mat
  python3 tools/aruco_tracker.py --file frame.jpg --save out.jpg
  python3 tools/aruco_tracker.py --any-dict --file frame.jpg   which dictionary is this?
  python3 tools/aruco_tracker.py --scale 2                small or far-away markers

Keys in the window: q / Esc quit, s save a snapshot, b find the board again.

Notes:
  * Markers need a white margin (at least one pattern cell wide) around the
    black square, or they are not found.
  * With the 640 x 480 USB camera a 4x4 marker must be about 50 mm (one chess
    square) to be read reliably.
  * --board maps the marker as if it lay flat on the mat. A marker on top of
    the gripper sits higher, so its square can be off by a little towards the
    edge of the picture (parallax).
"""

import argparse
import json
import math
import os
import sys
import time

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))  # repo root

import cv2
import numpy as np

MAT_MM = (610.0, 400.0)          # whole 12 x 8 mat, width x height


# ---------------------------------------------------------------- detection

def dictionary_names():
    return sorted(n[5:] for n in dir(cv2.aruco) if n.startswith("DICT_"))


def make_detector(dict_name, scale=1.0):
    key = "DICT_" + dict_name.upper().replace("DICT_", "")
    if not hasattr(cv2.aruco, key):
        sys.exit(f"Unknown dictionary {dict_name!r}. Choose from: {', '.join(dictionary_names())}")
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    if scale > 1:                 # upscaled picture: allow smaller markers relative to the frame
        params.minMarkerPerimeterRate = 0.01
    return cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, key)), params)


def detect(detector, frame, scale=1.0, ids_wanted=None):
    """Returns a list of markers: {id, corners (4 x 2 px), center, angle, size}."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    if scale != 1:
        gray = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
    corners, ids, _ = detector.detectMarkers(gray)
    found = []
    if ids is None:
        return found
    for mid, c in zip(ids.flatten(), corners):
        mid = int(mid)
        if ids_wanted and mid not in ids_wanted:
            continue
        pts = c.reshape(4, 2) / scale                     # TL, TR, BR, BL of the marker
        top = pts[1] - pts[0]
        found.append({
            "id": mid,
            "corners": pts,
            "center": pts.mean(axis=0),
            "angle": math.degrees(math.atan2(top[1], top[0])),   # 0 = marker upright in the picture
            "size": float(np.mean([np.linalg.norm(pts[i] - pts[(i + 1) % 4]) for i in range(4)])),
        })
    return sorted(found, key=lambda m: m["id"])


# ---------------------------------------------------------------- board mapping

class MatMap:
    """Camera pixel -> place on the mat, using the 4 outer mat corners."""

    def __init__(self, corners, rotation):
        from grid_mask import GridMask, CELL_PX, COLS, ROWS, BOARD_COLS
        self.g = GridMask(corners, rotation)
        self.cell_px, self.cols, self.rows, self.board_cols = CELL_PX, COLS, ROWS, BOARD_COLS

    def locate(self, pt):
        w = cv2.perspectiveTransform(np.float32([[pt]]), self.g.M)[0, 0]
        col, row = int(w[0] // self.cell_px), int(w[1] // self.cell_px)
        mm = (w[0] / (self.cols * self.cell_px) * MAT_MM[0], w[1] / (self.rows * self.cell_px) * MAT_MM[1])
        if not (0 <= col < self.cols and 0 <= row < self.rows):
            where = "off the mat"
        elif col < self.board_cols:
            where = self.g.square_name(col, row)
        else:
            where = f"slot {self.g.capture_slot_index(col, row)}"
        return {"cell": (col, row), "where": where, "mm": (round(float(mm[0]), 1), round(float(mm[1]), 1))}


def load_mat_map(frame=None, find=False):
    from grid_mask import load_corners, load_rotation, save_corners
    rotation = load_rotation()
    if find:
        from board_vision import find_board, rotations_for
        res = find_board(frame)
        print(f"[board] {res['message']}")
        if not res["ok"]:
            return None
        valid = rotations_for(res["dark_corners"])
        if rotation not in valid:
            rotation = valid[0]
        save_corners(res["corners"], rotation)
        return MatMap(res["corners"], rotation)
    if not os.path.exists("grid_corners.json"):
        print("[board] No grid_corners.json yet: press 'Find board' on the dashboard, or use --find-board.")
    return MatMap(load_corners(), rotation)


# ---------------------------------------------------------------- drawing / output

def draw(frame, markers, mat=None):
    out = frame.copy()
    if mat is not None:
        cv2.polylines(out, [mat.g.corners.astype(np.int32)], True, (255, 0, 255), 1)
    for m in markers:
        pts = m["corners"].astype(np.int32)
        cv2.polylines(out, [pts], True, (0, 255, 0), 2)
        cv2.circle(out, tuple(pts[0]), 4, (0, 0, 255), -1)          # marker's own top-left corner
        c = tuple(m["center"].astype(int))
        cv2.circle(out, c, 3, (0, 255, 255), -1)
        label = f"id {m['id']}"
        if "mat" in m:
            label += f"  {m['mat']['where']}"
        cv2.putText(out, label, (c[0] + 8, c[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
        cv2.putText(out, label, (c[0] + 8, c[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    return out


def describe(m):
    s = (f"id {m['id']:>3}  centre ({m['center'][0]:6.1f}, {m['center'][1]:6.1f}) px  "
         f"angle {m['angle']:7.1f} deg  size {m['size']:5.1f} px")
    if "mat" in m:
        s += f"  -> {m['mat']['where']:<11} at {m['mat']['mm'][0]:6.1f}, {m['mat']['mm'][1]:6.1f} mm"
    return s


def as_json(markers):
    return [{"id": m["id"], "center": [round(float(v), 1) for v in m["center"]],
             "angle": round(m["angle"], 1), "size": round(m["size"], 1),
             **({"square": m["mat"]["where"], "mm": m["mat"]["mm"]} if "mat" in m else {})}
            for m in markers]


def try_all_dictionaries(frame, scale):
    print("Markers found per dictionary (an unknown marker usually shows up in one family):")
    any_found = False
    for name in dictionary_names():
        ms = detect(make_detector(name, scale), frame, scale)
        if ms:
            any_found = True
            print(f"  {name:<16} ids {[m['id'] for m in ms]}")
    if not any_found:
        print("  none - check the marker has a white margin and is big and sharp enough")


# ---------------------------------------------------------------- main

def open_source(args):
    if args.file:
        if os.path.splitext(args.file)[1].lower() in (".jpg", ".jpeg", ".png", ".bmp"):
            img = cv2.imread(args.file)
            if img is None:
                sys.exit(f"Can't read {args.file}")
            return None, img
        cap = cv2.VideoCapture(args.file)
    else:
        cap = cv2.VideoCapture(args.camera)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    if not cap.isOpened():
        sys.exit("Can't open the camera. On a Mac, run this from your own Terminal app "
                 "(it needs camera permission); on Linux check /dev/video* and the 'video' group.")
    return cap, None


def main():
    ap = argparse.ArgumentParser(description="Detect and track ArUco markers.")
    ap.add_argument("--camera", type=int, default=0, help="camera index (default 0)")
    ap.add_argument("--file", help="image or video file instead of a camera")
    ap.add_argument("--dict", default="4X4_50", help="ArUco dictionary, e.g. 4X4_50, 5X5_100, 6X6_250")
    ap.add_argument("--ids", type=int, nargs="*", help="only report these marker IDs")
    ap.add_argument("--any-dict", action="store_true", help="try every dictionary once and list what is found")
    ap.add_argument("--scale", type=float, default=1.0, help="upscale the picture first, helps small markers (try 2)")
    ap.add_argument("--board", action="store_true", help="map markers onto the mat using grid_corners.json")
    ap.add_argument("--find-board", action="store_true", help="find the board in the first frame (implies --board)")
    ap.add_argument("--width", type=int, default=1280, help="requested camera width")
    ap.add_argument("--height", type=int, default=720, help="requested camera height")
    ap.add_argument("--save", help="save the annotated picture here (still image), or on exit (live)")
    ap.add_argument("--json", action="store_true", help="print one JSON line per frame instead of text")
    ap.add_argument("--no-window", action="store_true", help="don't open a window (headless, e.g. over SSH)")
    args = ap.parse_args()

    cap, still = open_source(args)
    detector = make_detector(args.dict, args.scale)
    ids_wanted = set(args.ids) if args.ids else None
    use_board = args.board or args.find_board
    show = not args.no_window and (os.environ.get("DISPLAY") or sys.platform in ("darwin", "win32"))

    # ---- one picture
    if still is not None:
        if args.any_dict:
            try_all_dictionaries(still, args.scale)
        mat = load_mat_map(still, args.find_board) if use_board else None
        markers = detect(detector, still, args.scale, ids_wanted)
        for m in markers:
            if mat:
                m["mat"] = mat.locate(m["center"])
        print(json.dumps(as_json(markers)) if args.json else
              ("\n".join(describe(m) for m in markers) or f"No {args.dict} markers found."))
        out = draw(still, markers, mat)
        if args.save:
            cv2.imwrite(args.save, out)
            print(f"Saved {args.save}")
        if show:
            cv2.imshow("ArUco", out)
            cv2.waitKey(0)
        return

    # ---- live camera / video
    mat, frame, last_print, last_out, fps_t, n = None, None, 0.0, None, time.time(), 0
    print(f"Tracking {args.dict} markers{' ' + str(sorted(ids_wanted)) if ids_wanted else ''}. "
          f"{'Press q to quit.' if show else 'Ctrl+C to stop.'}")
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                if args.file:
                    break
                time.sleep(0.05)
                continue
            if mat is None and use_board:
                mat = load_mat_map(frame, args.find_board)
                use_board = mat is not None
            if args.any_dict:
                try_all_dictionaries(frame, args.scale)
                args.any_dict = False
            markers = detect(detector, frame, args.scale, ids_wanted)
            for m in markers:
                if mat:
                    m["mat"] = mat.locate(m["center"])

            n += 1
            now = time.time()
            if now - last_print > 0.25:                     # ~4 lines a second
                if args.json:
                    print(json.dumps({"t": round(now, 2), "markers": as_json(markers)}), flush=True)
                else:
                    fps = n / (now - fps_t)
                    print(f"[{fps:4.1f} fps] " + (" | ".join(describe(m) for m in markers) or "no markers"),
                          flush=True)
                last_print = now

            last_out = draw(frame, markers, mat)
            if show:
                cv2.putText(last_out, f"{len(markers)} marker(s)  q quit  s snapshot  b find board",
                            (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
                cv2.imshow("ArUco", last_out)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    break
                if key == ord("s"):
                    name = time.strftime("aruco_%H%M%S.jpg")
                    cv2.imwrite(name, last_out)
                    print(f"Saved {name}")
                if key == ord("b"):
                    mat = load_mat_map(frame, find=True)
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
        if show:
            cv2.destroyAllWindows()
        if args.save and last_out is not None:
            cv2.imwrite(args.save, last_out)
            print(f"Saved {args.save}")


if __name__ == "__main__":
    main()
