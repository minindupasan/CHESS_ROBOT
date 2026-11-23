#!/usr/bin/env python3
"""3D picture of the mat plane and the ArUco markers above it, from one camera frame.

    python3 tools/marker_planes.py                       # grab a frame from camera 0
    python3 tools/marker_planes.py --image frame.png     # or use a saved frame
    python3 tools/marker_planes.py --calib camera_calib.npz

Draws the mat (z = 0) with the chessboard and capture area, the corner markers
(IDs 0-3, 43.1 mm) and the gripper markers (IDs 6 flat, 4 vertical, 22.5 mm) at
their full 3D poses, a translucent plane at the gripper's height, and the camera.
Prints every marker's height and tilt. Saves marker_planes.png.
"""
import argparse
import math
import time

import cv2
import numpy as np

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))  # repo root

import aruco_pose as AP
import gantry_calibrate as GC
from board_vision import find_board

CELL = AP.CELL_MM


def grab(cam_idx, w, h):
    cap = cv2.VideoCapture(cam_idx)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    frame = None
    t = time.time()
    while time.time() - t < 2.0:            # let exposure settle
        ok, f = cap.read()
        if ok:
            frame = f
    cap.release()
    if frame is None:
        raise SystemExit(f"Can't read camera {cam_idx}")
    return frame


def square3d(pose, size, mat):
    """The marker's 4 corners in mat mm (x, y, height)."""
    Rm, tm = mat
    s = size / 2
    obj = np.float64([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]])
    cam = (pose["R"] @ obj.T).T + pose["tvec"]
    m = (Rm.T @ (cam - tm).T).T
    m[:, 2] *= -1                           # mat z points into the table: flip to height
    return m


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--image")
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--width", type=int, default=2592)
    ap.add_argument("--height", type=int, default=1520)
    ap.add_argument("--calib", help="camera_calib.npz (default: focal length from the mat, no distortion)")
    ap.add_argument("--board-size", type=float, default=43.1)
    ap.add_argument("--size", type=float, default=22.5)
    ap.add_argument("--out", default="marker_planes.png")
    ap.add_argument("--save-frame", help="also save the raw camera frame here (e.g. frame.png)")
    args = ap.parse_args()

    frame = cv2.imread(args.image) if args.image else grab(args.camera, args.width, args.height)
    if args.save_frame:
        cv2.imwrite(args.save_frame, frame)
        print("raw frame saved:", args.save_frame)
    H, W = frame.shape[:2]
    k = min(1.0, 1200 / W)
    r = find_board(cv2.resize(frame, None, fx=k, fy=k, interpolation=cv2.INTER_AREA))
    if not r["ok"]:
        raise SystemExit("Board not found: " + r["message"])
    corners = np.float64(r["corners"]) / k
    if args.calib:
        intr = AP.Intrinsics(W, H, calib=args.calib)
    else:
        intr = AP.Intrinsics(W, H)
        f, why = AP.focal_from_rectangle(corners, W, H, (AP.MAT_COLS * CELL, AP.MAT_ROWS * CELL))
        if f is None:
            raise SystemExit("No focal length from the mat: " + why)
        intr.K = np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1]])
        intr.source = f"from mat, f {f:.0f} px, no lens distortion"
    mat = AP.mat_pose(corners, intr)
    Rm, tm = mat
    C = -Rm.T @ tm
    cam = np.array([C[0], C[1], -C[2]])
    print(f"camera at mat ({cam[0]:.0f}, {cam[1]:.0f}) mm, {cam[2]:.0f} mm above it  [{intr.source}]")

    det = GC.make_detector()
    found = GC.detect(det, frame, [0, 1, 2, 3, 4, 6])
    markers = []
    for mid, pts in sorted(found.items()):
        size = args.board_size if mid <= 3 else args.size
        p = AP.marker_pose(pts, size, intr, mat)
        if not p:
            continue
        sq = square3d(p, size, mat)
        flat = p.get("flat") or {}
        markers.append((mid, size, p, sq))
        role = "corner" if mid <= 3 else ("gripper flat" if mid == 6 else "gripper vertical")
        line = (f"ID {mid} ({role}, {size} mm): centre ({sq[:, 0].mean():6.1f}, {sq[:, 1].mean():6.1f}) mm, "
                f"height {p['height']:6.1f} mm, tilt {p['tilt_mat']:5.1f} deg")
        if mid != 4 and flat:
            line += f"   | flat-model height {flat['height']:.1f} mm"
        print(line)
    if not markers:
        raise SystemExit("No markers seen")

    # ---------------------------------------------------------------- figure
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    fig = plt.figure(figsize=(15, 9))
    ax = fig.add_subplot(2, 2, (1, 3), projection="3d")
    side = fig.add_subplot(2, 2, 2)
    img_ax = fig.add_subplot(2, 2, 4)

    # mat, chessboard squares (columns 0-7), capture area (8-11)
    tiles = []
    colours = []
    for c in range(AP.MAT_COLS):
        for rr in range(AP.MAT_ROWS):
            x0, y0 = c * CELL, rr * CELL
            tiles.append([(x0, y0, 0), (x0 + CELL, y0, 0), (x0 + CELL, y0 + CELL, 0), (x0, y0 + CELL, 0)])
            if c < 8:
                colours.append("#6b5b4b" if (c + rr) % 2 == 0 else "#e8dcc8")
            else:
                colours.append("#cfd8dc")
    ax.add_collection3d(Poly3DCollection(tiles, facecolors=colours, edgecolors="#888", linewidths=0.3, alpha=0.9))

    grip = [m for m in markers if m[0] in (4, 6)]
    hs = [m[2]["height"] for m in grip if m[0] == 6] or [m[2]["height"] for m in grip]
    if hs:
        h = float(np.mean(hs))
        gx, gy = np.mean(np.vstack([m[3] for m in grip])[:, :2], 0)
        half = 120
        plane = [(gx - half, gy - half, h), (gx + half, gy - half, h), (gx + half, gy + half, h), (gx - half, gy + half, h)]
        ax.add_collection3d(Poly3DCollection([plane], facecolors="#42a5f5", alpha=0.18, edgecolors="#1e88e5"))
        ax.text(gx + half, gy + half, h, f"  gripper plane {h:.0f} mm", color="#1565c0", fontsize=9)

    col = {0: "#2e7d32", 1: "#2e7d32", 2: "#2e7d32", 3: "#2e7d32", 6: "#d81b60", 4: "#8e24aa"}
    for mid, size, p, sq in markers:
        ax.add_collection3d(Poly3DCollection([sq], facecolors=col[mid], alpha=0.85, edgecolors="k"))
        cx, cy, cz = sq.mean(0)
        ax.text(cx, cy, cz + 8, f"{mid}", fontsize=9, weight="bold")
        if mid in (4, 6):
            ax.plot([cx, cx], [cy, cy], [0, cz], color=col[mid], ls=":", lw=1)   # drop line to the mat
            n = (Rm.T @ p["R"][:, 2]); n = np.array([n[0], n[1], -n[2]])
            ax.quiver(cx, cy, cz, *(n * 40), color=col[mid], lw=1.5)

    ax.scatter(*cam, color="k", s=40)
    ax.text(*cam, "  camera", fontsize=9)
    ax.set_xlabel("x mm (12 columns)")
    ax.set_ylabel("y mm (8 rows)")
    ax.set_zlabel("height mm")
    ax.set_xlim(-50, AP.MAT_COLS * CELL + 50)
    ax.set_ylim(-50, AP.MAT_ROWS * CELL + 50)
    ax.set_zlim(0, max(cam[2], 100))
    ax.set_box_aspect((AP.MAT_COLS * CELL + 100, AP.MAT_ROWS * CELL + 100, max(cam[2], 100)))
    ax.view_init(elev=22, azim=-60)
    ax.set_title("Mat plane (z = 0) and markers, from one frame")

    # side elevation: x vs height, to show the two planes clearly
    side.axhline(0, color="#6b5b4b", lw=3, label="mat / chessboard (z = 0)")
    for mid, size, p, sq in markers:
        xs = list(sq[:, 0]) + [sq[0, 0]]
        zs = list(sq[:, 2]) + [sq[0, 2]]
        side.plot(xs, zs, color=col[mid], lw=2)
        side.annotate(f"ID {mid}: {p['height']:.1f} mm", (sq[:, 0].mean(), sq[:, 2].max()),
                      textcoords="offset points", xytext=(0, 6), ha="center", fontsize=8, color=col[mid])
    if hs:
        side.axhline(h, color="#1e88e5", ls="--", lw=1, label=f"gripper plane ({h:.1f} mm)")
    side.set_xlim(-50, AP.MAT_COLS * CELL + 50)
    top = max([m[3][:, 2].max() for m in markers] + [10])
    side.set_ylim(-15, top * 1.35 + 10)
    side.set_xlabel("x mm along the mat")
    side.set_ylabel("height above the mat, mm")
    side.set_title("Side view (y squashed)")
    side.legend(loc="upper left", fontsize=8)
    side.grid(alpha=0.3)

    # the frame with the markers outlined
    vis = frame.copy()
    for mid, pts in found.items():
        cv2.polylines(vis, [np.int32(pts)], True, (0, 255, 0) if mid <= 3 else (255, 0, 255), 4)
        cv2.putText(vis, str(mid), tuple(np.int32(pts.mean(0)) + [0, -30]), cv2.FONT_HERSHEY_SIMPLEX, 2, (0, 255, 255), 4)
    cv2.polylines(vis, [np.int32(corners)], True, (0, 200, 255), 3)
    img_ax.imshow(cv2.cvtColor(vis, cv2.COLOR_BGR2RGB))
    img_ax.set_axis_off()
    img_ax.set_title("Camera frame")

    fig.tight_layout()
    fig.savefig(args.out, dpi=110)
    print("saved", args.out)


if __name__ == "__main__":
    main()
