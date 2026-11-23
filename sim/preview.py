"""
One picture from the simulated camera, next to a real one, with the markers found.

    python3 -m sim.preview                            # gripper where it is in the real photo
    python3 -m sim.preview --pose 2000 1200 0         # physical steps X Y Z
    python3 -m sim.preview --real vision_snapshots/new_frame.png --out sim_preview.png
"""
import argparse
import os
import time

import cv2
import numpy as np

from sim.world import World, BlenderRenderer, SimCamera, ROOT


class _Still:
    """Stands in for the gantry: always at one pose."""

    def __init__(self, pose):
        self.pose = list(pose)

    def physical_now(self):
        return self.pose


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pose", type=float, nargs=3, metavar=("X", "Y", "Z"),
                    help="physical motor steps (default: the real photo's pose)")
    ap.add_argument("--real", default=os.path.join(ROOT, "vision_snapshots", "new_frame.png"))
    ap.add_argument("--out", default=os.path.join(ROOT, "sim_preview.png"))
    args = ap.parse_args()

    world = World()
    t = world.cfg["truth"]
    # default: the pose the real photo was taken at (gripper marker 6 measured there)
    pose = args.pose or [*world.steps_for_finger((601.8, 167.6)), 0]
    t0 = time.time()
    cam = SimCamera(world, _Still(pose), BlenderRenderer(world))
    img = cam.latest()
    print(f"first picture after {time.time() - t0:.1f} s (Blender start + scene)")

    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
                                  cv2.aruco.DetectorParameters())
    corners, ids, _ = det.detectMarkers(img)
    found = sorted(int(i) for i in ids.ravel()) if ids is not None else []
    print("markers found in the simulated picture:", found)

    # where the truth says the gripper markers are, projected with the real camera
    K, dist, _ = world.intrinsics()
    cam_cfg = world.cfg["camera"]
    shown = img.copy()
    if ids is not None:
        cv2.aruco.drawDetectedMarkers(shown, corners, ids)
    for mid, (x, y, h) in world.marker_truth(*pose).items():
        uv, _ = cv2.projectPoints(np.float64([[x, y, -h]]), np.float64(cam_cfg["rvec"]),
                                  np.float64(cam_cfg["tvec"]), K, dist)
        u, v = uv.ravel()
        cv2.drawMarker(shown, (int(u), int(v)), (0, 0, 255), cv2.MARKER_CROSS, 40, 3)
        if ids is not None and mid in ids.ravel():
            c = corners[list(ids.ravel()).index(mid)].reshape(4, 2).mean(0)
            print(f"  ID {mid}: truth projects to ({u:.1f}, {v:.1f}) px, detected at ({c[0]:.1f}, {c[1]:.1f})"
                  f"  -> {np.hypot(u - c[0], v - c[1]):.2f} px apart")
    real = cv2.imread(args.real) if args.real and os.path.exists(args.real) else None
    out = shown if real is None else np.vstack([cv2.resize(real, (shown.shape[1], shown.shape[0])), shown])
    cv2.imwrite(args.out, out)
    print("saved", args.out, "(top: real camera, bottom: simulator)" if real is not None else "")
    cam.close()


if __name__ == "__main__":
    main()
