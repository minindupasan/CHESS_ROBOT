"""
3D pose of ArUco markers, in the camera frame and in the mat (board) frame.

Needs
  * the printed marker size (black square side, mm)
  * the camera intrinsics. In order of preference:
      1. a calibration file (--calib, .npz with K and dist, or OpenCV .yml/.yaml with
         camera_matrix / distortion_coefficients)
      2. estimated from the mat in the picture: the 12 x 8 grid is a known
         600 x 400 mm rectangle, and a rectangle seen with some perspective fixes
         the focal length (principal point at the picture centre, square pixels,
         no lens distortion). Weak when the camera looks exactly straight down.
      3. an assumed horizontal field of view (--fov, default 60 deg)

Frames
  camera  x right, y down, z forward (out of the lens), mm
  mat     origin at the mat grid's corner 0 (top-left of the 12 x 8 grid as the
          detector stores it), x along the 12 columns, y along the 8 rows, mm;
          "height" = distance above the mat surface (towards the camera)
  marker  x = corner 0 -> 1 (red), y = corner 3 -> 0 (green), z = out of the printed
          face (blue, towards the camera for a marker facing it) - OpenCV's convention
"""

import math

import cv2
import numpy as np

def make_detector(dictionary=None, **params):
    """An ArUco detector with .detectMarkers(gray) on any OpenCV.

    OpenCV >= 4.7 has cv2.aruco.ArucoDetector; 4.6 (Ubuntu's python3-opencv on the Pi) only has
    the free function, and its DetectorParameters() is an empty object that segfaults
    when a field is set - it needs DetectorParameters_create().
    """
    aru = cv2.aruco
    d = aru.getPredefinedDictionary(aru.DICT_4X4_50 if dictionary is None else dictionary)
    p = aru.DetectorParameters_create() if hasattr(aru, "DetectorParameters_create") else aru.DetectorParameters()
    for k, v in params.items():
        setattr(p, k, v)
    if hasattr(aru, "ArucoDetector"):
        return aru.ArucoDetector(d, p)

    class _Legacy:
        def detectMarkers(self, image):
            return aru.detectMarkers(image, d, parameters=p)
    return _Legacy()


CELL_MM = 50.0
MAT_COLS, MAT_ROWS = 12, 8


# ---------------------------------------------------------------- intrinsics

def K_from_fov(w, h, hfov_deg):
    f = (w / 2) / math.tan(math.radians(hfov_deg) / 2)
    return np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]], np.float64)


def load_calib(path):
    """(K, dist, (w, h) or None) from a .npz (K, dist, size) or an OpenCV .yml/.yaml
    (camera_matrix, distortion_coefficients, image_width, image_height)."""
    if path.endswith(".npz"):
        d = np.load(path)
        K = d["K"] if "K" in d else d["camera_matrix"]
        dist = d["dist"] if "dist" in d else d.get("dist_coeffs", np.zeros(5))
        size = tuple(int(v) for v in d["size"]) if "size" in d else None
        return np.float64(K), np.float64(dist).ravel(), size
    fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
    K = fs.getNode("camera_matrix").mat()
    dist = fs.getNode("distortion_coefficients").mat()
    w, h = fs.getNode("image_width").real(), fs.getNode("image_height").real()
    fs.release()
    if K is None:
        raise SystemExit(f"{path}: no camera_matrix in the file")
    return np.float64(K), (np.zeros(5) if dist is None else np.float64(dist).ravel()), \
        ((int(w), int(h)) if w and h else None)


def focal_from_rectangle(img_corners, w, h, rect_mm, max_spread=0.08):
    """Like _focal_once, but only trusted when it is well conditioned: the corners are
    jittered by half a pixel (about the detection noise) and the result must not move
    more than max_spread (8 %). A camera looking almost straight down fails this."""
    f, why = _focal_once(img_corners, w, h, rect_mm)
    if f is None:
        return None, why
    rng = np.random.default_rng(0)
    fs = []
    for _ in range(24):
        fj, _ = _focal_once(np.float64(img_corners) + rng.normal(0, 0.5, (4, 2)), w, h, rect_mm)
        fs.append(np.nan if fj is None else fj)
    fs = np.float64(fs)
    if np.isnan(fs).mean() > 0.2:
        return None, "unstable (too little perspective)"
    spread = float(np.nanstd(fs) / f)
    if spread > max_spread:
        return None, f"unstable: +-{spread * 100:.0f} % (too little perspective)"
    return f, f"ok (+-{spread * 100:.1f} %)"


def _focal_once(img_corners, w, h, rect_mm):
    """Focal length (px) from one view of a known rectangle (Zhang's constraints with
    principal point = picture centre, square pixels). Returns (f, quality) or (None, why)."""
    W, Hm = rect_mm
    obj = np.float64([[0, 0], [W, 0], [W, Hm], [0, Hm]])
    Hmat = cv2.getPerspectiveTransform(np.float32(obj), np.float32(img_corners)).astype(np.float64)
    T = np.array([[1, 0, -w / 2], [0, 1, -h / 2], [0, 0, 1]], np.float64)
    G = T @ Hmat
    a1, b1, c1 = G[:, 0]
    a2, b2, c2 = G[:, 1]
    # u = 1/f^2 :   u (a1 a2 + b1 b2) + c1 c2 = 0 ;   u (a1^2 + b1^2 - a2^2 - b2^2) + c1^2 - c2^2 = 0
    A = np.array([a1 * a2 + b1 * b2, a1 * a1 + b1 * b1 - a2 * a2 - b2 * b2])
    B = np.array([c1 * c2, c1 * c1 - c2 * c2])
    if not A.any():
        return None, "no perspective"
    u = -float(A @ B) / float(A @ A)
    if u <= 0:
        return None, "inconsistent (camera looks almost straight down)"
    f = 1 / math.sqrt(u)
    hfov = math.degrees(2 * math.atan((w / 2) / f))
    if not 25 <= hfov <= 120:
        return None, f"implausible field of view {hfov:.0f} deg"
    return f, "ok"


class Intrinsics:
    def __init__(self, w, h, calib=None, fov=60.0):
        self.w, self.h, self.fov = w, h, fov
        self.dist = np.zeros(5)
        if calib:
            self.K, self.dist, size = load_calib(calib)
            self.source = f"file {calib}"
            if size and size != (w, h):
                if abs(size[0] / size[1] - w / h) < 0.01:      # same shape, other resolution: scale
                    k = w / size[0]
                    self.K = self.K.copy()
                    self.K[:2] *= k
                    self.source += f" (made at {size[0]} x {size[1]}, scaled)"
                else:
                    print(f"WARNING: {calib} was made at {size[0]} x {size[1]} but the picture is {w} x {h} "
                          "(different shape, the camera crops): calibrate at this resolution.")
                    self.source += " (WRONG resolution)"
        else:
            self.K = K_from_fov(w, h, fov)
            self.source = f"assumed {fov:.0f} deg FOV"
        self.fixed = bool(calib)
        self._fs = []

    def update_from_mat(self, mat_corners):
        """Refine f from the mat (only without a calibration file). Uses the median
        of the estimates so far, so it settles as frames come in."""
        if self.fixed or mat_corners is None:
            return
        f, q = focal_from_rectangle(mat_corners, self.w, self.h, (MAT_COLS * CELL_MM, MAT_ROWS * CELL_MM))
        if f is None:
            return
        self._fs = (self._fs + [f])[-30:]
        fm = float(np.median(self._fs))
        self.K = np.array([[fm, 0, self.w / 2], [0, fm, self.h / 2], [0, 0, 1]], np.float64)
        self.source = f"from mat: f {fm:.0f} px ({math.degrees(2 * math.atan(self.w / 2 / fm)):.0f} deg FOV)"

    @property
    def f(self):
        return float(self.K[0, 0])


# ---------------------------------------------------------------- poses

def mat_pose(mat_corners, intr):
    """Pose of the mat plane: (R, t) mapping mat mm -> camera mm, or None."""
    if mat_corners is None:
        return None
    obj = np.float64([[0, 0, 0], [MAT_COLS * CELL_MM, 0, 0],
                      [MAT_COLS * CELL_MM, MAT_ROWS * CELL_MM, 0], [0, MAT_ROWS * CELL_MM, 0]])
    ok, rvec, tvec = cv2.solvePnP(obj, np.float64(mat_corners), intr.K, intr.dist, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return None
    R, _ = cv2.Rodrigues(rvec)
    return R, tvec.ravel()


def euler_zyx(R):
    """Yaw (z), pitch (y), roll (x) in degrees, R = Rz(yaw) Ry(pitch) Rx(roll)."""
    sy = math.hypot(R[0, 0], R[1, 0])
    if sy > 1e-6:
        roll = math.atan2(R[2, 1], R[2, 2])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:
        roll, pitch, yaw = math.atan2(-R[1, 2], R[1, 1]), math.atan2(-R[2, 0], sy), 0.0
    return math.degrees(yaw), math.degrees(pitch), math.degrees(roll)


def marker_pose(pts, size_mm, intr, mat=None):
    """Full pose of one marker (4 x 2 image corners, OpenCV order).
    Returns a dict with camera-frame and (if mat given) mat-frame values."""
    s = size_mm / 2
    obj = np.float64([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]])          # IPPE_SQUARE order
    img = np.float64(pts).reshape(4, 1, 2)
    n, rvecs, tvecs, errs = cv2.solvePnPGeneric(obj, img, intr.K, intr.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not n:
        return None
    errs = np.float64(errs).ravel()
    order = np.argsort(errs)
    best = order[0]
    # IPPE gives two poses (a tilt and its mirror). With a small marker they can fit
    # almost equally well: then the tilt direction is ambiguous.
    ambiguity = float(errs[order[1]] / max(errs[best], 1e-9)) if n > 1 else float("inf")
    rvec, tvec = rvecs[best], tvecs[best].ravel()
    R, _ = cv2.Rodrigues(rvec)
    yaw, pitch, roll = euler_zyx(R)
    normal_cam = R[:, 2]                        # marker z axis in camera frame
    tilt_cam = math.degrees(math.acos(min(1.0, abs(float(normal_cam @ np.array([0, 0, 1.0]))))))
    out = {"rvec": rvec, "tvec": tvec, "R": R, "dist": float(np.linalg.norm(tvec)),
           "yaw": yaw, "pitch": pitch, "roll": roll, "tilt_cam": tilt_cam,
           "err": float(errs[best]), "ambiguity": ambiguity}
    if mat is not None:
        Rm, tm = mat
        p = Rm.T @ (tvec - tm)                   # marker centre in mat mm (mat z = x cross y points into the table)
        Rmk = Rm.T @ R                           # marker axes in the mat frame
        face = Rmk[:, 2]                         # out of the printed face
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(face @ np.array([0, 0, -1.0]))))))  # 0 = flat, facing up
        heading = math.degrees(math.atan2(Rmk[1, 0], Rmk[0, 0]))   # marker x axis vs mat columns
        # point of the mat straight below the marker
        foot = p[:2]
        out.update({"mat_xy": foot, "height": float(-p[2]), "tilt_mat": tilt, "heading": heading,
                    "cell": (int(foot[0] // CELL_MM), int(foot[1] // CELL_MM))})
        out["flat"] = flat_pose(pts, size_mm, intr, mat)
    return out


def flat_pose(pts, size_mm, intr, mat):
    """Steadier estimate for a marker lying parallel to the mat (e.g. on top of the
    gripper): its corners are cast onto the mat along the camera rays; a marker h mm
    above the mat looks D / (D - h) times bigger there (D = camera height above the
    mat). Uses the size of the whole square instead of its exact shape, so pixel noise
    hardly matters; only the tilt is assumed (0)."""
    Rm, tm = mat
    C = -Rm.T @ tm                                   # camera centre in mat mm (z < 0: above the mat)
    D = -C[2]
    if D <= 0:
        return None
    rays = np.linalg.inv(intr.K) @ np.vstack([np.float64(pts).T, np.ones(4)])
    if np.any(intr.dist):                            # undistort first if the lens model is known
        und = cv2.undistortPoints(np.float64(pts).reshape(-1, 1, 2), intr.K, intr.dist).reshape(-1, 2)
        rays = np.vstack([und.T, np.ones(4)])
    dirs = Rm.T @ rays
    on_mat = (C[:, None] + dirs * (-C[2] / dirs[2])).T[:, :2]          # 4 x 2, mat mm
    side = float(np.mean([np.linalg.norm(on_mat[i] - on_mat[(i + 1) % 4]) for i in range(4)]))
    h = D * (1 - size_mm / side)
    centre = on_mat.mean(0)
    foot = C[:2] + (centre - C[:2]) * (D - h) / D
    e = on_mat[1] - on_mat[0]
    return {"mat_xy": foot, "height": float(h), "heading": math.degrees(math.atan2(e[1], e[0])),
            "cam_height": float(D), "cell": (int(foot[0] // CELL_MM), int(foot[1] // CELL_MM))}


def project(intr, pts3, rvec, tvec):
    return cv2.projectPoints(np.float64(pts3), rvec, tvec, intr.K, intr.dist)[0].reshape(-1, 2)
