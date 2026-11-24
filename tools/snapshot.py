"""Saves one raw full-resolution frame from the board camera (no overlays).

    python3 CHESS_ROBOT/tools/snapshot.py board_clear
    python3 CHESS_ROBOT/tools/snapshot.py gripper_h1 --camera 0

Writes CHESS_ROBOT/vision_snapshots/<name>.png at the camera calibration's size
(2592 x 1520). Run it from Terminal (macOS camera permission). If the game server
holds the camera and this cannot open it, stop the server first.
"""
import argparse
import os
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("name", help="file name without extension")
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--warmup", type=int, default=20, help="frames to skip while exposure settles")
    args = ap.parse_args()

    w, h = 2592, 1520
    calib = os.path.join(ROOT, "camera_calib.npz")
    if os.path.exists(calib):
        w, h = (int(v) for v in np.load(calib)["size"])

    cap = cv2.VideoCapture(args.camera)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    if not cap.isOpened():
        raise SystemExit(f"could not open camera {args.camera}")
    frame = None
    for _ in range(args.warmup):
        ok, f = cap.read()
        if ok:
            frame = f
        time.sleep(0.03)
    cap.release()
    if frame is None:
        raise SystemExit("no frame from the camera")
    got = (frame.shape[1], frame.shape[0])
    out_dir = os.path.join(ROOT, "vision_snapshots")
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, args.name + ".png")
    cv2.imwrite(path, frame)
    print(f"saved {path}  ({got[0]} x {got[1]})" + ("" if got == (w, h) else f"  WARNING: asked for {w} x {h}"))


if __name__ == "__main__":
    main()
