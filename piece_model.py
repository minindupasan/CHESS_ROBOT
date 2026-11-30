"""
Piece detector (learned): finds every piece in a raw camera picture - its type, colour and the
centre of its BASE - and turns that point into mat mm. A YOLO pose model with one keypoint (the
base centre), trained on photos the robot labelled itself (piece_collect.py,
tools/train_piece_model.py), run here through OpenCV's DNN module from the exported ONNX file:
the server needs no PyTorch.

Shared by training (labels) and the server (inference), so both crop and project the same way:
  - Geometry: mat mm <-> raw camera pixels, from the camera calibration and the mat's pose
    (gripper_vision.json "board_pose", the same pose the gripper's closed loop uses)
  - crop_rect: the part of the picture that holds the mat (and pieces leaning out of it)
  - label_lines: YOLO pose label lines for a photo
"""

import json
import os

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CALIB_FILE = os.path.join(HERE, "camera_calib.npz")
POSE_FILE = os.path.join(HERE, "gripper_vision.json")
MODEL_FILE = os.path.join(HERE, "models", "piece_pose.onnx")
MODEL_META = os.path.join(HERE, "models", "piece_pose.json")

MAT_W, MAT_H = 600.0, 400.0
CROP_MARGIN_MM = 30.0          # around the mat ...
CROP_TOP_MM = 110.0            # ... and the tops of the tallest pieces, wherever they lean

# 12 classes: white then black, pawn .. king (the FEN letter is the class name)
CLASSES = ["P", "N", "B", "R", "Q", "K", "p", "n", "b", "r", "q", "k"]
# rough piece heights (mm) - only for the training boxes; the keypoint (base centre) is what counts
HEIGHT_MM = {"p": 45.0, "n": 55.0, "b": 60.0, "r": 45.0, "q": 70.0, "k": 80.0}
BASE_MM = {"p": 28.0, "n": 30.0, "b": 30.0, "r": 30.0, "q": 33.0, "k": 33.0}


def load_intrinsics(path=CALIB_FILE):
    z = np.load(path)
    return np.float64(z["K"]), np.float64(z["dist"]), tuple(int(v) for v in z["size"])


def current_pose(path=POSE_FILE):
    with open(path) as f:
        bp = json.load(f).get("board_pose")
    return {"rv": bp["rv"], "tv": bp["tv"]} if bp else None


class Geometry:
    """Mat frame: x, y on the mat in mm, z = 0 on the mat, height above it is -z."""

    def __init__(self, pose, K=None, D=None):
        if K is None:
            K, D, _ = load_intrinsics()
        self.K, self.D = K, D
        self.rv = np.float64(pose["rv"]).reshape(3)
        self.tv = np.float64(pose["tv"]).reshape(3)
        self.R, _ = cv2.Rodrigues(self.rv)

    def project(self, pts_mm):
        """[(x, y, h_above_mat), ...] mm -> raw pixels, shape (n, 2)."""
        p = np.float64(pts_mm).reshape(-1, 3).copy()
        p[:, 2] = -p[:, 2]
        img, _ = cv2.projectPoints(p, self.rv, self.tv, self.K, self.D)
        return img.reshape(-1, 2)

    def to_mat(self, px):
        """Raw pixel (u, v) of a point ON the mat -> mat (x, y) mm."""
        n = cv2.undistortPoints(np.float64(px).reshape(1, 1, 2), self.K, self.D).reshape(2)
        d = self.R.T @ np.float64([n[0], n[1], 1.0])          # the ray in mat axes
        c = -self.R.T @ self.tv                               # the camera in mat axes
        s = -c[2] / d[2]
        p = c + s * d
        return float(p[0]), float(p[1])


def crop_rect(geo, size):
    """(x0, y0, x1, y1) raw pixels holding the mat, its margin and the pieces' tops."""
    m = CROP_MARGIN_MM
    corners = [(-m, -m), (MAT_W + m, -m), (MAT_W + m, MAT_H + m), (-m, MAT_H + m)]
    pts = geo.project([(x, y, 0.0) for x, y in corners] + [(x, y, CROP_TOP_MM) for x, y in corners])
    x0, y0 = np.floor(pts.min(axis=0)).astype(int)
    x1, y1 = np.ceil(pts.max(axis=0)).astype(int)
    w, h = size
    return max(0, x0), max(0, y0), min(w, x1), min(h, y1)


def piece_box(geo, piece, mat):
    """Raw-pixel box (x0, y0, x1, y1) round a piece standing at mat (x, y), and its base centre."""
    t = piece.lower()
    r, H = 0.5 * BASE_MM.get(t, 30.0), HEIGHT_MM.get(t, 60.0)
    a = np.linspace(0, 2 * np.pi, 16, endpoint=False)
    ring = [(mat[0] + r * np.cos(v), mat[1] + r * np.sin(v)) for v in a]
    pts = geo.project([(x, y, 0.0) for x, y in ring] + [(x, y, H) for x, y in ring])
    base = geo.project([(mat[0], mat[1], 0.0)])[0]
    return (*pts.min(axis=0), *pts.max(axis=0)), base


def label_lines(sample, geo, crop):
    """YOLO pose lines ("cls cx cy w h kx ky 2", all 0..1 of the crop) for a collected photo."""
    x0, y0, x1, y1 = crop
    W, H = float(x1 - x0), float(y1 - y0)
    out = []
    for p in sample["pieces"]:
        (bx0, by0, bx1, by1), (kx, ky) = piece_box(geo, p["piece"], p["mat"])
        bx0, bx1 = np.clip([bx0 - x0, bx1 - x0], 0, W)
        by0, by1 = np.clip([by0 - y0, by1 - y0], 0, H)
        if bx1 - bx0 < 4 or by1 - by0 < 4:
            continue
        out.append(f"{CLASSES.index(p['piece'])} {(bx0 + bx1) / 2 / W:.6f} {(by0 + by1) / 2 / H:.6f} "
                   f"{(bx1 - bx0) / W:.6f} {(by1 - by0) / H:.6f} {(kx - x0) / W:.6f} {(ky - y0) / H:.6f} 2")
    return out


# ---------- inference (server) ----------
class PieceModel:
    """The exported model through cv2.dnn. detect(frame) -> [{"piece", "conf", "base_px", "mat"}]."""

    def __init__(self, path=MODEL_FILE, meta=MODEL_META):
        self.net = cv2.dnn.readNetFromONNX(path)
        with open(meta) as f:
            self.meta = json.load(f)
        self.imgsz = int(self.meta.get("imgsz", 1280))
        self.names = self.meta.get("classes", CLASSES)
        self.mtime = os.path.getmtime(path)

    @staticmethod
    def available(path=MODEL_FILE, meta=MODEL_META):
        return os.path.exists(path) and os.path.exists(meta)

    def detect(self, frame, pose=None, conf=0.35, iou=0.5):
        pose = pose or current_pose()
        geo = Geometry(pose)
        x0, y0, x1, y1 = crop_rect(geo, (frame.shape[1], frame.shape[0]))
        img = frame[y0:y1, x0:x1]
        h, w = img.shape[:2]
        s = self.imgsz / max(h, w)                          # letterbox, as the model was trained
        nw, nh = int(round(w * s)), int(round(h * s))
        pad = np.full((self.imgsz, self.imgsz, 3), 114, np.uint8)
        px, py = (self.imgsz - nw) // 2, (self.imgsz - nh) // 2
        pad[py:py + nh, px:px + nw] = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_AREA)
        blob = cv2.dnn.blobFromImage(pad, 1 / 255.0, (self.imgsz, self.imgsz), swapRB=True, crop=False)
        self.net.setInput(blob)
        out = self.net.forward()[0].T                       # (anchors, 4 + nc + 3)
        nc = len(self.names)
        scores = out[:, 4:4 + nc]
        cls = scores.argmax(axis=1)
        cf = scores[np.arange(len(cls)), cls]
        keep = cf >= conf
        out, cls, cf = out[keep], cls[keep], cf[keep]
        if not len(out):
            return []
        boxes = [[float(b[0] - b[2] / 2), float(b[1] - b[3] / 2), float(b[2]), float(b[3])] for b in out[:, :4]]
        idx = cv2.dnn.NMSBoxes(boxes, cf.tolist(), conf, iou)
        res = []
        for i in np.array(idx).reshape(-1):
            k = out[i, 4 + nc:4 + nc + 2]
            u = (float(k[0]) - px) / s + x0                 # back to raw camera pixels
            v = (float(k[1]) - py) / s + y0
            mx, my = geo.to_mat((u, v))
            res.append({"piece": self.names[int(cls[i])], "conf": round(float(cf[i]), 3),
                        "base_px": [round(u, 1), round(v, 1)], "mat": [round(mx, 2), round(my, 2)]})
        return res
