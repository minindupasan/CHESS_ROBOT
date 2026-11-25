"""
A simulated chess robot you can calibrate and play against without the hardware.

    python3 -m sim.preview                    # one picture from the simulated camera
    python3 gantry_calibrate.py --sim --rotation 0

Pieces
  World        the truth: where the gantry really puts the fingers and markers for a
               given motor position, the mat, the camera (your real lens + mount pose)
  WorldGantry  the Uno: same serial protocol as firmware/chess_robot.ino, homing onto
               switches at fixed places, Y switches at both ends, soft limits, limit
               alarms, backlash. Plugs into gantry.GantryLink(simulate=True, sim_class=...)
  SimCamera    same interface as gantry_calibrate.Camera; frames come from Blender
               (sim/blender_server.py), rendered from the camera's pose with the CAD
               model of the robot (sim/robot_parts.npz, from sim/import_step.py), then
               bent by your lens distortion and given sensor noise

Everything adjustable is in sim/robot_sim.json.
"""
import json
import math
import os
import queue
import subprocess
import sys
import tempfile
import threading
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from gantry import SimGantry  # noqa: E402

BLENDER = os.environ.get("BLENDER", "/Applications/Blender.app/Contents/MacOS/Blender")
LONG_MEMBERS = ("shaft", "20x20_profile", "Component42", "Component43", "LEAD SCREW")  # stretched vertex by vertex;
                                                                                     # other parts slide whole


def load_config(path=None):
    with open(path or os.path.join(HERE, "robot_sim.json")) as f:
        return json.load(f)


def _rel(path):
    return path if os.path.isabs(path) else os.path.join(ROOT, path)


# ====================================================================== the truth

class World:
    """Geometry of the simulated machine. Mat frame: x along the 12 columns, y along the
    8 rows (down in the picture), h up. Blender's frame is (x, -y, h): right-handed, and
    equal to the CAD frame up to a shift (CAD Y = mat -y)."""

    def __init__(self, cfg=None):
        self.cfg = cfg = cfg or load_config()
        t = cfg["truth"]
        self.spm = np.float64(t["spm"])
        self.z_spm = float(t["z_spm"])
        ax, ay = math.radians(t["x_dir_deg"]), math.radians(t["y_dir_deg"])
        self.ux = np.array([math.cos(ax), math.sin(ax)])
        self.uy = np.array([math.cos(ay), math.sin(ay)])
        self.a1_steps = np.float64(t["a1_steps"])
        m = cfg["mat"]
        from board_vision import square_to_cell
        col, row = square_to_cell(0, 0, m["rotation"])
        self.a1_mm = np.array([(col + 0.5) * m["cell"], (row + 0.5) * m["cell"]])
        self.backlash = np.float64(t["backlash_mm"]) * self.spm      # steps
        md = cfg["model"]
        self.finger_cad = np.float64(md["finger_cad"])
        # static parts: CAD -> Blender shift, and the stretches that turn the CAD frame
        # (cad_bbox) into the real one (size, centred at centre on the mat)
        fr = md["frame"]
        cx0, cy0, cz0, cx1, cy1, cz1 = fr["cad_bbox"]
        L, Wd, Ht = fr["size"]
        mx, my = fr["centre"]
        self.T_static = np.array([(mx - L / 2) - cx0, -(my - Wd / 2) - cy1, Ht - cz1])
        self.stretch = {0: ((cx0 + cx1) / 2, L - (cx1 - cx0)), 1: ((cy0 + cy1) / 2, -(Wd - (cy1 - cy0)))}
        # the CAD pose: X as given; Y and Z put the bridge on the rails at the real height
        fy = -(self.finger_cad[1] + self.T_static[1])
        xc = float(md["cad_pose_x"])
        yc = self.a1_steps[1] + (fy - self.a1_mm[1]) * self.spm[1]
        for _ in range(3):                       # the Y axis is slightly skewed: refine
            yc += (fy - self.finger_xy(xc, yc)[1]) * self.spm[1]
        zc = (t["finger_h_at_z0"] - (self.finger_cad[2] + self.T_static[2])) * self.z_spm
        self.cad_pose = np.array([xc, yc, zc])

    # --- where the machine puts things (physical motor positions, steps) ---
    def finger_xy(self, x, y):
        return (self.a1_mm + self.ux * (x - self.a1_steps[0]) / self.spm[0]
                + self.uy * (y - self.a1_steps[1]) / self.spm[1])

    def finger_h(self, z):
        t = self.cfg["truth"]
        return t["finger_h_at_z0"] - z / self.z_spm

    def steps_for_finger(self, xy):
        """Physical X / Y steps that put the fingers over mat point xy."""
        A = np.column_stack([self.ux / self.spm[0], self.uy / self.spm[1]])
        return self.a1_steps + np.linalg.solve(A, np.float64(xy) - self.a1_mm)

    def group_offsets(self, x, y, z):
        """Blender-frame shifts of the moving groups from the CAD pose."""
        cx, cy, cz = self.cad_pose
        b = self.ux * (x - cx) / self.spm[0]
        c = b + self.uy * (y - cy) / self.spm[1]
        dh = -(z - cz) / self.z_spm
        return {"bridge": [b[0], -b[1], 0.0], "carriage": [c[0], -c[1], 0.0], "zslide": [c[0], -c[1], dh]}

    def cad_shift(self):
        """CAD point -> Blender point for the moving groups, at the CAD pose (equals the
        static shift in Y and Z, so the bridge sits on the rails)."""
        fx, fy = self.finger_xy(*self.cad_pose[:2])
        h = self.finger_h(self.cad_pose[2])
        return np.array([fx, -fy, h]) - self.finger_cad

    def finger_point(self, x, y, z):
        """Mat (x, y, h) of the finger point for physical steps."""
        fx, fy = self.finger_xy(x, y)
        return np.array([fx, fy, self.finger_h(z)])

    def marker_corners(self, mk, finger, side):
        """Corners 0..3 (OpenCV order) of a gripper marker, mat (x, y, h)."""
        c = finger + np.float64(mk["offset"])
        xa, ya = np.float64(mk["x_axis"]), np.float64(mk["y_axis"])
        s = side / 2
        return [c - s * xa + s * ya, c + s * xa + s * ya, c + s * xa - s * ya, c - s * xa - s * ya]

    def marker_truth(self, x, y, z):
        """{id: (mat x, mat y, h)} of the gripper markers' centres."""
        f = self.finger_point(x, y, z)
        return {mk["id"]: tuple(f + np.float64(mk["offset"])) for mk in self.cfg["markers"]["list"]}

    # --- the scene for Blender ---
    def group_of(self, name):
        for g, keys in self.cfg["model"]["groups"].items():
            if any(name.startswith(k) for k in keys):
                return g
        return "static"

    def color_of(self, name):
        for key, col in self.cfg["model"]["colors"]:
            if key in name:
                return col
        return [0.55, 0.55, 0.57]

    def gripper_rig(self):
        """The gripper (CAD frame): vertices, faces and its linkage (sim/gripper_rig.py).
        Either meshes per role from the gripper's STEP (parts_npz + the rig in gripper_body.json,
        tools/gripper_from_step.py) or the old printed gripper's STL, rigged from its shape."""
        if getattr(self, "_rig", None) is None:
            from sim import gripper_rig as gr
            c = self.cfg["model"]["gripper"]
            T = np.float64(c.get("translation", [0, 0, 0]))
            if c.get("parts_npz"):
                z = np.load(os.path.join(HERE, c["parts_npz"]))
                with open(os.path.join(HERE, c.get("body", "../gripper_body.json"))) as f:
                    rig = json.load(f)["rig"]
                Vs, Fs, roles, n = [], [], [], 0
                for r in rig["roles"]:
                    V, F = z[r + "_v"].astype(np.float64), z[r + "_f"]
                    Vs.append(V)
                    Fs.append(F + n)
                    roles += [r] * len(F)
                    n += len(V)
                V, F, roles = np.concatenate(Vs) + T, np.concatenate(Fs), np.array(roles)
                ty, tz = T[1], T[2]
                mv = lambda p: [p[0] + ty, p[1] + tz]
                rg = {"yc": rig["yc"] + ty,
                      "servo": {"centre": mv(rig["servo"]["centre"]), "r": rig["servo"]["r"]},
                      "sides": {sd: dict({k: mv(v[k]) for k in "ABCD"}, arm_r=v["arm_r"]) for sd, v in rig["sides"].items()},
                      "tips": {"L": rig["tips"]["L"] + ty, "R": rig["tips"]["R"] + ty, "z": rig["tips"]["z"] + tz},
                      "parts": [{"role": r, "mask": roles == r} for r in rig["roles"]]}
                self._rig = (V, F, rg)
            else:
                V, F = gr.load_stl(os.path.join(HERE, c["stl"]))
                V = V @ np.float64(c["rotation"]).T + T
                self._rig = (V, F, gr.rig(V, F))
        return self._rig

    def gripper_travel(self):
        """Crank angles (deg) of the left gear-arm at servo 180 (widest open) and servo 0 (jaws
        nearly touching, closed_gap_mm apart)."""
        if getattr(self, "_travel", None) is None:
            from sim import gripper_rig as gr
            _, _, rg = self.gripper_rig()
            phis = np.arange(-60.0, 60.01, 0.25)
            gaps = np.array([gr.gap(rg, p) for p in phis], dtype=object)
            ok = np.array([g is not None for g in gaps])
            phis, gaps = phis[ok], gaps[ok].astype(np.float64)
            grip = self.cfg["model"]["gripper"]
            p_open = grip.get("crank_open_deg")
            if p_open is None:
                keep = phis <= 39.0                       # the old printed gripper's range
                phis, gaps = phis[keep], gaps[keep]
                p_open = float(phis[np.argmax(gaps)])
            closing = np.sign(gr.gap(rg, p_open + 1.0) - gr.gap(rg, p_open)) < 0      # which way closes
            side = phis > p_open if closing else phis < p_open
            ph, gp = phis[side], gaps[side]
            self._travel = (float(p_open), float(ph[np.argmin(np.abs(gp - grip.get("closed_gap_mm", 3.0)))]))
        return self._travel

    def closed_drop(self):
        """How far (mm) the finger tips sit below the jaw point (finger_cad) with the jaws closed."""
        if "gripper" not in self.cfg["model"]:
            return 0.0
        from sim import gripper_rig as gr
        _, _, rg = self.gripper_rig()
        r = gr.solve_side(rg["sides"]["L"], self.gripper_travel()[1])
        return max(0.0, -(r["C"][1] - r["C0"][1]))

    def bottom_jaw_h(self):
        """Jaw point height (mm) with the Z slide on the bottom switch: the closed jaws' tips are
        then z_bottom_clearance above the mat."""
        return self.cfg["truth"]["z_bottom_clearance"] + self.closed_drop()

    def _add_gripper(self, grip, shift, out, meta):
        from sim import gripper_rig as gr
        V, F, rg = self.gripper_rig()
        Vb = (V + shift).astype(np.float32)
        col = self.color_of("Gripper v1")
        fixed = {"base": None, "servo": "Servo MG996R", "extender": "Gripper Extender"}
        for part in rg["parts"]:
            key = "o%03d" % len(meta["objects"])
            out[key + "_v"], out[key + "_f"] = Vb, F[part["mask"]]
            r = part["role"]
            name = fixed.get(r) or "Gripper v1 " + r
            meta["objects"].append({"key": key, "name": name, "group": "zslide",
                                    "color": self.color_of(name) if r in ("servo", "extender") else col,
                                    "rig": None if r in fixed else r})
        # servo angle (deg, 180 open .. 0 closed) -> crank angle of the left gear-arm: linear over
        # the linkage's useful travel, from nearly touching jaws to the widest opening
        p_open, p_close = self.gripper_travel()
        to_b = lambda p: [float(p[0] + shift[1]), float(p[1] + shift[2])]          # CAD (y, z) -> scene
        table = []
        for s in range(0, 181, 3):
            phi = p_close + (p_open - p_close) * s / 180.0
            row = [s]
            for side, sg in (("L", 1), ("R", -1)):
                r = gr.solve_side(rg["sides"][side], sg * phi)
                d = np.float64(r["C"]) - np.float64(r["C0"])
                row += [round(r["crank"], 3), round(r["rocker"], 3), round(float(d[0]), 3), round(float(d[1]), 3)]
            row.append(round(gr.gap(rg, phi), 2))
            table.append(row)
        meta["gripper"] = {
            "pivots": {"servo": to_b(rg["servo"]["centre"]),
                       **{k + sd: to_b(rg["sides"][sd][k]) for sd in "LR" for k in "AB"}},
            "table": table, "cols": ["servo", "crankL", "rockerL", "dyL", "dzL", "crankR", "rockerR", "dyR", "dzR", "gap"],
            "crank_open": p_open, "crank_close": p_close}

    def build_scene(self, path):
        """Writes the meshes (Blender frame, CAD pose), mat texture, markers and camera
        for blender_server.py."""
        md = self.cfg["model"]
        parts = np.load(os.path.join(HERE, md["parts"]))
        with open(os.path.join(HERE, md["parts"].replace(".npz", ".json"))) as f:
            info = json.load(f)
        sz = dict(md["stretch_z"])
        clr = self.cfg["truth"].get("z_bottom_clearance")
        if clr is not None:
            # lead screw, rods and the Z- limit mount reach down so that, with the Z slide on the
            # bottom switch (as in the CAD), the jaw tips are `clr` mm above the mat
            sz["by"] = -(self.finger_h(self.cad_pose[2]) - self.bottom_jaw_h())
        shift = self.cad_shift()
        grip = md.get("gripper")
        out, meta = {}, {"objects": []}
        for d in info:
            name, g = d["name"].strip(), self.group_of(d["name"].strip())
            if any(name.startswith(k) for k in md.get("remove", [])):
                continue
            V = parts[d["key"] + "_v"].astype(np.float64)
            F = parts[d["key"] + "_f"]
            bb = np.float64(d["bbox"])
            for mv in md.get("moves", []):            # parts placed differently from the CAD
                if name.startswith(mv["prefix"]):
                    V, bb = _move(V, mv), np.concatenate([_move(bb[None, :3], mv)[0], _move(bb[None, 3:], mv)[0]])
                    bb = np.concatenate([np.minimum(bb[:3], bb[3:]), np.maximum(bb[:3], bb[3:])])
            centre = (bb[:3] + bb[3:]) / 2
            long_member = any(name.startswith(k) for k in LONG_MEMBERS)
            moves = []                               # (axis, split, by, past = above / below split)
            if g == "static":
                moves.append((0, *self.stretch[0], True))
            if g in ("static", "bridge"):
                moves.append((1, *self.stretch[1], False))
            if g == "carriage":
                moves.append((2, sz["split"], sz["by"], False))
            for i, split, by, above in moves:
                side = (V[:, i] > split) if above else (V[:, i] < split)
                whole = (centre[i] > split) if above else (centre[i] < split)
                V[side if long_member else np.full(len(V), whole), i] += by
            stop = sz.get("screw_stop")
            if g == "carriage" and stop and name.startswith(stop["part"]):
                # the lead screw only has to reach the T8 nut with the slide on the bottom
                # switch; any longer and its end hangs over the servo's top (ID 6) at Z home
                nut = next(np.float64(e["bbox"]) for e in info if e["name"].strip().startswith(stop["nut"]))
                V[:, 2] = np.maximum(V[:, 2], nut[2] + sz["by"])
            V += self.T_static if g == "static" else shift
            if grip is not None and grip.get("parts_npz") and name.startswith(("Gripper v1", "Gripper Extender")):
                continue                             # the gripper's own STEP has these (and its servo)
            if grip is not None and name.startswith("Gripper v1"):
                # the printed linkage comes from the STL; only the servo is kept from the CAD
                lo, hi = np.float64(grip["servo_box"][:3]) + shift, np.float64(grip["servo_box"][3:]) + shift
                inside = np.all((V >= lo - 0.5) & (V <= hi + 0.5), axis=1)
                F = F[inside[F].all(1)]
                if not len(F):
                    continue
                V = V + np.float64(grip.get("servo_move", [0, 0, 0]))     # follows the gripper
                if grip.get("servo_turn"):                                # (turned in the CAD frame)
                    V = _move(V - shift, grip["servo_turn"]) + shift
                name, g = "Servo MG996R", "zslide"
            key = "o%03d" % len(meta["objects"])
            out[key + "_v"], out[key + "_f"] = V.astype(np.float32), F
            meta["objects"].append({"key": key, "name": name, "group": g, "color": self.color_of(name)})
        if grip is not None:
            self._add_gripper(grip, shift, out, meta)

        # mat texture (mat frame, 4 px / mm)
        mat_img, rect = self.mat_texture(4.0)
        cv2.imwrite(path + ".mat.png", mat_img)
        meta["mat"] = {"image": path + ".mat.png", "rect": rect}
        m = self.cfg["mat"]
        meta["table"] = m["table"]

        # the frame: 4 legs and a top ring of square profiles (Blender frame)
        fr = md["frame"]
        L, Wd, Ht = fr["size"]
        mx, my = fr["centre"]
        pf = fr["profile"]
        x0, x1, y0, y1 = mx - L / 2, mx + L / 2, my - Wd / 2, my + Wd / 2
        boxes = []
        for x in (x0 + pf / 2, x1 - pf / 2):
            for y in (y0 + pf / 2, y1 - pf / 2):
                boxes.append(([x, -y, Ht / 2], [pf, pf, Ht]))                       # legs
        for y in (y0 + pf / 2, y1 - pf / 2):
            boxes.append(([mx, -y, Ht - pf / 2], [L, pf, pf]))                       # long rails
        for x in (x0 + pf / 2, x1 - pf / 2):
            boxes.append(([x, -my, Ht - pf / 2], [pf, Wd - 2 * pf, pf]))             # short rails
        meta["boxes"] = [{"centre": c, "size": sz_, "color": fr["color"]} for c, sz_ in boxes]

        # gripper markers: quads on the Z slide, OpenCV corner order, Blender frame, at the CAD pose
        size = self.cfg["markers"]["size"]
        finger = self.finger_point(*self.cad_pose)
        meta["markers"] = []
        for mk in self.cfg["markers"]["list"]:
            q = self.marker_corners(mk, finger, size * 8 / 6)          # with the white quiet zone
            out_n = -np.cross(mk["x_axis"], mk["y_axis"])             # (x, y, h) is left-handed
            q = [v + 0.15 * out_n for v in q]                         # just proud of the surface
            img = marker_image(mk["id"], 240, quiet=True)
            p = f"{path}.m{mk['id']}.png"
            cv2.imwrite(p, img)
            meta["markers"].append({"id": mk["id"], "image": p,
                                    "corners": [[x, -y, h] for x, y, h in q]})

        # camera
        cam = self.cfg["camera"]
        K, dist, size_wh = self.intrinsics()
        R, _ = cv2.Rodrigues(np.float64(cam["rvec"]))
        t = np.float64(cam["tvec"])
        D = np.diag([1.0, -1.0, -1.0])
        C = -(D @ R.T @ t)
        Rw = D @ R.T @ D
        W, H = size_wh
        f = float(K[0, 0])
        meta["camera"] = {"matrix": np.vstack([np.hstack([Rw, C[:, None]]), [0, 0, 0, 1]]).tolist(),
                          "size": [W, H], "lens_mm": f * 36.0 / W, "sensor_mm": 36.0,
                          "shift": [(W / 2 - 0.5 - K[0, 2]) / W, (K[1, 2] + 0.5 - H / 2) / W]}   # OpenCV: pixel centres at integers
        # a second camera that shows the whole machine (for watching, not measuring)
        ov = self.cfg.get("overview", {})
        ex, ey, eh = ov.get("eye", [1500, 1250, 1150])
        tx, ty, th = ov.get("target", [300, 205, 150])
        meta["overview"] = {"eye": [ex, -ey, eh], "target": [tx, -ty, th], "lens_mm": ov.get("lens_mm", 26),
                            "size": ov.get("size", [1280, 800]),
                            "cam_box": (C + Rw @ np.array([0, 0, -30.0])).tolist(), "cam_matrix": Rw.tolist()}
        # beacon (3D view only): a red beam straight down from the jaw centre and a cross on the
        # mat under it, at the CAD pose (the beam rides on the Z slide, the cross on the carriage)
        jx, jy, jh = self.finger_point(*self.cad_pose)
        meta["beacon"] = {"jaw": [jx, -jy, jh], "color": [1.0, 0.05, 0.05]}
        np.savez_compressed(path + ".npz", **out)
        with open(path + ".json", "w") as fh:
            json.dump(meta, fh)
        return path + ".json"

    def intrinsics(self):
        cam = self.cfg["camera"]
        z = np.load(_rel(cam["calib"]))
        K, dist = z["K"].astype(np.float64), z["dist"].astype(np.float64).ravel()
        W, H = cam["size"]
        size = tuple(int(v) for v in z["size"]) if "size" in z.files else (W, H)
        if size != (W, H):
            K = K.copy()
            K[:2] *= W / size[0]
        return K, dist, (W, H)

    def mat_texture(self, ppmm):
        """Top view of paper + grid + board + corner markers (BGR), and its mat rect."""
        m = self.cfg["mat"]
        x0, y0, x1, y1 = m["paper"]
        W, H = int(round((x1 - x0) * ppmm)), int(round((y1 - y0) * ppmm))
        img = np.full((H, W, 3), 238, np.uint8)

        def px(x, y):
            return int(round((x - x0) * ppmm)), int(round((y - y0) * ppmm))

        cell = m["cell"]
        for col in range(m["cols"]):
            for row in range(m["rows"]):
                a, b = px(col * cell, row * cell), px((col + 1) * cell, (row + 1) * cell)
                if col < m["board_cols"]:
                    dark = (col + row) % 2 == (1 if m["rotation"] in (0, 2) else 0)
                    if dark:
                        cv2.rectangle(img, a, b, (52, 52, 55), -1)
                else:
                    cx, cy = px((col + 0.5) * cell, (row + 0.5) * cell)
                    cv2.circle(img, (cx, cy), int(cell * 0.32 * ppmm), (228, 228, 230), -1, cv2.LINE_AA)
        for col in range(m["cols"] + 1):
            cv2.line(img, px(col * cell, 0), px(col * cell, m["rows"] * cell), (60, 60, 60), max(1, int(ppmm * 0.6)))
        for row in range(m["rows"] + 1):
            cv2.line(img, px(0, row * cell), px(m["cols"] * cell, row * cell), (60, 60, 60), max(1, int(ppmm * 0.6)))
        cm = m["corner_markers"]
        for sid, (cx, cy, ang) in cm["ids"].items():
            q = marker_quad_mat((cx, cy), ang, cm["size"])
            mk = marker_image(int(sid), 360, quiet=False)
            src = np.float32([[0, 0], [359, 0], [359, 359], [0, 359]])
            dst = np.float32([[(x - x0) * ppmm, (y - y0) * ppmm] for x, y in q])
            Hm = cv2.getPerspectiveTransform(src, dst)
            warped = cv2.warpPerspective(mk, Hm, (W, H), flags=cv2.INTER_NEAREST, borderValue=(255, 255, 255))
            mask = cv2.warpPerspective(np.full((360, 360), 255, np.uint8), Hm, (W, H), flags=cv2.INTER_NEAREST)
            img[mask > 0] = warped[mask > 0]
        return img, [x0, y0, x1, y1]


def marker_quad_mat(centre, angle_deg, side):
    """Corners 0..3 (OpenCV order) of a square marker on the mat plane, mat coords."""
    a = math.radians(angle_deg)
    u = np.array([math.cos(a), math.sin(a)])
    v = np.array([-u[1], u[0]])
    c, h = np.float64(centre), side / 2
    return [c - h * u - h * v, c + h * u - h * v, c + h * u + h * v, c - h * u + h * v]


def marker_image(mid, px, quiet):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    if not quiet:
        return cv2.cvtColor(cv2.aruco.generateImageMarker(d, mid, px), cv2.COLOR_GRAY2BGR)
    inner = int(round(px * 6 / 8))
    img = np.full((px, px), 255, np.uint8)
    o = (px - inner) // 2
    img[o:o + inner, o:o + inner] = cv2.aruco.generateImageMarker(d, mid, inner)
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


# ====================================================================== the Uno

class WorldGantry(SimGantry):
    """Speaks firmware/chess_robot.ino's protocol against World's machine: homing onto
    switches at fixed physical places, an X switch at its + end, Y switches at both ends,
    a Z switch at the top, soft limits, '@ALARM limit Y+' when a move runs into a switch,
    and backlash between the motor and the carriage."""

    def __init__(self, out, world):
        self.world = world
        t = world.cfg["truth"]
        # switch positions, physical steps: (axis, end, place)
        z_bottom = t.get("z_plus_switch", t["z_low_end"] + 500)
        if t.get("z_bottom_clearance") is not None:      # the bottom switch: jaws that far above the mat
            z_bottom = (t["finger_h_at_z0"] - world.bottom_jaw_h()) * world.z_spm
        self.switches = [(0, 1, t["x_switch"]), (1, -1, t["y_minus_switch"]), (1, 1, t["y_plus_switch"]),
                         (2, -1, t["z_switch"]), (2, 1, z_bottom)]
        self.off = [0.0, 0.0, 0.0]               # physical = commanded + off (fixed by homing)
        self.home_state = None                   # [axis, phase] while homing
        self.drift_known = [False] * 3
        self.lock = threading.RLock()
        super().__init__(out)
        self.pos = [2600.0, 1300.0, 2000.0]      # somewhere in the middle, not homed
        self.tgt = list(self.pos)
        self.carriage = [p + o for p, o in zip(self.pos, self.off)]

    def defaults(self):
        fw = self.world.cfg["firmware"]
        self.ax = []
        for n in "XYZ":
            c = fw[n]
            self.ax.append(dict(speed=c["speed"], accel=c["accel"], hspeed=c["hspeed"], travel=c["travel"],
                                backoff=c["backoff"], hdir=c["hdir"], inv=0, nc=0, home=1))
        self.g = dict(open=180, close=0, speed=180)

    # --- physics helpers ---
    def phys(self, i):
        return self.pos[i] + self.off[i]

    def pressed(self, i):
        """End (-1 / +1) of the switch axis i is on, or 0."""
        p = self.phys(i)
        for a, end, place in self.switches:
            if a == i and ((end > 0 and p >= place) or (end < 0 and p <= place)):
                return end
        return 0

    def physical_now(self):
        """Carriage position (physical steps, after backlash) - what the camera sees."""
        with self.lock:
            return list(self.carriage)

    def _backlash(self):
        for i in range(3):
            p = self.phys(i)
            half = (self.world.backlash[i] / 2) if i < 2 else 0.0
            if p - self.carriage[i] > half:
                self.carriage[i] = p - half
            elif self.carriage[i] - p > half:
                self.carriage[i] = p + half

    def limit_alarm(self, i, end):
        for j in range(3):
            if self.pos[j] != self.tgt[j]:
                self.homed[j] = False
            self.tgt[j] = self.pos[j]
            self.vel[j] = 0.0
        self.homed[i] = False
        self.homing, self.home_state, self.home_all = [], None, False
        self.alarm = True
        self.out(f"@ALARM limit {'XYZ'[i]}{'+' if end > 0 else '-'}")
        self.status_now = True

    # --- status line with the real switch states ---
    def print_status(self):
        st = "ALARM" if self.alarm else "HOME" if self.homing else "RUN" if self.busy() else "IDLE"
        p = [int(round(v)) for v in self.pos]
        t = [int(round(v)) for v in self.tgt]
        v = [int(round(x)) for x in self.vel]
        lim = 0
        for i in range(3):
            e = self.pressed(i)
            if e:
                lim |= 1 << i
                lim |= (32 if e < 0 else 256) << i      # which end, as firmware 1.3+ reports it
                if i == 0:
                    lim |= 8 | 16
        hom = sum(1 << i for i in range(3) if self.homed[i])
        self.out(f"@S {st} {p[0]} {p[1]} {p[2]} {t[0]} {t[1]} {t[2]} {v[0]} {v[1]} {v[2]} "
                 f"{lim} {hom} {int(round(self.grip_pos))} {int(self.grip_on)} {int(self.drivers)} 0")

    def handle(self, line):
        with self.lock:
            tok = line.lower().split()
            if tok and tok[0] == "home":
                self.home_state = None
            super().handle(line)

    # --- motion ---
    def _tick(self, dt):
        with self.lock:
            self._tick_locked(dt)
            self._backlash()

    def _home_step(self, dt):
        i = self.homing[0]
        c = self.ax[i]
        hd = c["hdir"]
        if self.home_state is None or self.home_state[0] != i:
            # on the home switch already: pull off first
            self.home_state = [i, "off" if self.pressed(i) == hd else "seek", self.pos[i]]
        _, phase, mark = self.home_state
        step = c["hspeed"] * dt
        if phase == "off":
            self.pos[i] -= hd * step
            self.vel[i] = -hd * c["hspeed"]
            if self.pressed(i) != hd and abs(self.pos[i] - mark) >= c["backoff"]:
                self.home_state = [i, "seek", self.pos[i]]
        elif phase == "seek":
            self.pos[i] += hd * step
            self.vel[i] = hd * c["hspeed"]
            if self.pressed(i) == hd:
                self.home_state = [i, "back", self.pos[i]]
            elif abs(self.pos[i] - mark) > 200000:
                self.homing, self.home_state = [], None
                self.out(f"@HOME {'XYZ'[i]} fail switch not found")
        elif phase == "back":
            self.pos[i] -= hd * step
            self.vel[i] = -hd * c["hspeed"]
            if abs(self.pos[i] - mark) >= c["backoff"]:
                home = c["travel"] if hd > 0 else 0
                drift = 0                                 # no lost steps in the simulator
                self.off[i] = self.phys(i) - home
                self.pos[i] = self.tgt[i] = float(home)
                self.vel[i] = 0.0
                self.homed[i] = True
                self.out(f"@HOME {'XYZ'[i]} ok {drift if self.drift_known[i] else '-'}")
                self.drift_known[i] = True
                self.homing.pop(0)
                self.home_state = None
                if not self.homing and self.home_all:
                    self.out("@HOME ALL ok")
                    self.home_all = False
                self.status_now = True
        if self.homing and self.homing[0] == i:
            self.tgt[i] = self.pos[i]

    def _tick_locked(self, dt):
        now = time.time()
        if self.homing:
            self._home_step(dt)
            return
        for i in range(3):
            if self.jog_until[i] and now > self.jog_until[i]:
                self.tgt[i] = self.pos[i]
                self.jog_until[i] = 0
            d = self.tgt[i] - self.pos[i]
            if d == 0:
                self.vel[i] = 0.0
                continue
            was = self.pressed(i)
            step = self.ax[i]["speed"] * dt
            self.pos[i] = self.tgt[i] if abs(d) <= step else self.pos[i] + math.copysign(step, d)
            self.vel[i] = 0.0 if self.pos[i] == self.tgt[i] else math.copysign(self.ax[i]["speed"], d)
            hit = self.pressed(i)
            if hit and hit != was and hit == (1 if d > 0 else -1):
                self.limit_alarm(i, hit)
                return
        if self.grip_on and self.grip_pos != self.grip_tgt:
            step = self.g["speed"] * dt if self.g["speed"] > 0 else 999
            d = self.grip_tgt - self.grip_pos
            self.grip_pos = self.grip_tgt if abs(d) <= step else self.grip_pos + math.copysign(step, d)
            if self.grip_pos == self.grip_tgt:
                self.status_now = True

    def _run(self):
        time.sleep(0.3)
        self.out("@BOOT ChessBot-SIM-WORLD 1.0")
        self.print_cfg()
        self.print_cal()
        last = time.time()
        while self.alive:
            try:
                while True:
                    text = self.q.get_nowait()
                    for ch in text:
                        if ch == "!":
                            with self.lock:
                                self.estop()
                        elif ch == "\n":
                            line, self.buf = self.buf, ""
                            self.handle(line)
                        elif ch != "\r":
                            self.buf += ch
            except queue.Empty:
                pass
            now = time.time()
            self._tick(min(now - last, 0.05))
            last = now
            moving = self.busy()
            if self.status_now or now - self.last_status >= (0.05 if moving else 0.25):
                self.status_now = False
                self.last_status = now
                with self.lock:
                    self.print_status()
            time.sleep(0.005)


# ====================================================================== rendering

class BlenderRenderer:
    """Keeps one background Blender running; render(offsets) -> BGR picture (pinhole)."""

    def __init__(self, world, verbose=False):
        self.world = world
        self.dir = tempfile.mkdtemp(prefix="chess_sim_")
        scene = world.build_scene(os.path.join(self.dir, "scene"))
        if not os.path.exists(BLENDER):
            raise SystemExit(f"Blender not found at {BLENDER} (set BLENDER=/path/to/blender)")
        self.p = subprocess.Popen([BLENDER, "-b", "--factory-startup", "--python",
                                   os.path.join(HERE, "blender_server.py"), "--", scene],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                  text=True, bufsize=1)
        self.verbose = verbose
        self.lock = threading.Lock()
        self.n = 0
        self._wait("@@READY", 120)

    def _wait(self, tag, timeout):
        end = time.time() + timeout
        while time.time() < end:
            line = self.p.stdout.readline()
            if not line:
                raise RuntimeError("Blender stopped (run with verbose=True to see its output)")
            if self.verbose:
                print("[blender]", line.rstrip())
            if line.startswith("@@ERR"):
                raise RuntimeError("Blender: " + line[5:].strip())
            if line.startswith(tag):
                return line[len(tag):].strip()
        raise RuntimeError(f"Blender did not answer {tag} in {timeout} s")

    def render(self, offsets, overview=False, view=None, main=True):
        """The camera's picture; with overview=True (picture, 3D overview picture). view:
        {"eye", "target"} of the 3D view (Blender frame); main=False skips the camera's picture."""
        with self.lock:
            self.n += 1
            out = os.path.join(self.dir, f"frame{self.n % 2}.bmp")
            job = {"offsets": offsets, "out": out, "main": main}
            if overview:
                job["overview"] = os.path.join(self.dir, f"over{self.n % 2}.bmp")
                if view:
                    job["view"] = view
            self.p.stdin.write(json.dumps(job) + "\n")
            self.p.stdin.flush()
            self._wait("@@DONE", 60)
            img = cv2.imread(out) if main else None
            ov = cv2.imread(job["overview"]) if overview else None
        if main and img is None:
            raise RuntimeError("Blender wrote no picture")
        return (img, ov) if overview else img

    def close(self):
        try:
            self.p.stdin.write("quit\n")
            self.p.stdin.flush()
            self.p.wait(5)
        except Exception:
            self.p.kill()


class SimCamera:
    """Same interface as gantry_calibrate.Camera. Re-renders whenever the carriage has
    moved; between renders it hands out noisy copies, time-stamped 'now' while the
    machine still stands where the picture was taken."""

    def __init__(self, world, gantry, renderer=None, fps=10.0, overview=False):
        self.world, self.gantry = world, gantry
        self.want_overview = overview
        self.overview = None                    # 3D view of the whole machine (BGR), when asked for
        # the 3D view orbits a target (mat x, y, h): drag = turn, wheel / +- = zoom
        ov = world.cfg.get("overview", {})
        e, tg = np.float64(ov.get("eye", [1500, 1250, 1150])), np.float64(ov.get("target", [300, 205, 150]))
        d = e - tg
        self.orbit = {"target": tg, "dist": float(np.linalg.norm(d)),
                      "az": math.degrees(math.atan2(d[1], d[0])),
                      "el": math.degrees(math.asin(d[2] / np.linalg.norm(d)))}
        self.view_dirty = False
        self._drag = None
        self.hud = None                         # extra text lines for the 3D view
        self.r = renderer or BlenderRenderer(world)
        K, dist, (W, H) = world.intrinsics()
        Kr = K.copy()
        Kr[1, 1] = K[0, 0]                      # Blender renders square pixels with fx
        uv = np.stack(np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32)), -1)
        und = cv2.undistortPoints(uv.reshape(-1, 1, 2), K, dist, P=Kr).reshape(H, W, 2)
        self.mapx, self.mapy = und[..., 0].copy(), und[..., 1].copy()
        cam = world.cfg["camera"]
        self.noise, self.blur = float(cam.get("noise", 2.5)), float(cam.get("blur", 0.8))
        self.cond = threading.Condition()
        self.frame, self.t, self.n = None, 0.0, 0
        self.base, self.base_pose, self.base_t = None, None, 0.0
        self.period = 1.0 / fps
        self.alive = True
        self.paused = False                     # True: no renders (nobody is watching)
        self.n16 = np.empty((H, W, 3), np.int16)
        threading.Thread(target=self._run, daemon=True).start()

    def _pose(self):
        return tuple(round(v, 2) for v in self.gantry.physical_now())

    def view(self):
        """Eye and target of the 3D view, Blender frame (x, -y, h)."""
        o = self.orbit
        az, el = math.radians(o["az"]), math.radians(o["el"])
        e = o["target"] + o["dist"] * np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
        flip = np.array([1, -1, 1])
        return {"eye": (e * flip).tolist(), "target": (o["target"] * flip).tolist()}

    def on_mouse(self, event, x, y, flags, param=None):
        """cv2 mouse callback for the 3D view window."""
        if event == cv2.EVENT_LBUTTONDOWN:
            self._drag = (x, y, self.orbit["az"], self.orbit["el"])
        elif event == cv2.EVENT_LBUTTONUP:
            self._drag = None
        elif event == cv2.EVENT_MOUSEMOVE and self._drag and (flags & cv2.EVENT_FLAG_LBUTTON):
            x0, y0, az0, el0 = self._drag
            self.orbit["az"] = az0 - (x - x0) * 0.4
            self.orbit["el"] = float(np.clip(el0 + (y - y0) * 0.3, 2, 89))
            self.view_dirty = True
        elif event in (cv2.EVENT_MOUSEWHEEL, getattr(cv2, "EVENT_MOUSEHWHEEL", -99)):
            self.zoom(0.9 if cv2.getMouseWheelDelta(flags) > 0 else 1.1)

    def zoom(self, k):
        self.orbit["dist"] = float(np.clip(self.orbit["dist"] * k, 150, 6000))
        self.view_dirty = True

    def on_key(self, key):
        """Keys for the 3D view: + / - zoom, arrow-free orbit with j / l (turn) i / k (tilt), o = reset."""
        if key in (ord("+"), ord("=")):
            self.zoom(0.85)
        elif key in (ord("-"), ord("_")):
            self.zoom(1 / 0.85)
        elif key in (ord("j"), ord("l")):
            self.orbit["az"] += 10 if key == ord("j") else -10
            self.view_dirty = True
        elif key in (ord("i"), ord("k")):
            self.orbit["el"] = float(np.clip(self.orbit["el"] + (5 if key == ord("i") else -5), 2, 89))
            self.view_dirty = True
        else:
            return False
        return True

    def _decorate(self, ov, pose):
        lines = [f"X {pose[0]:.0f}  Y {pose[1]:.0f}  Z {pose[2]:.0f} steps (physical)"] + list(self.hud or [])
        lines.append("drag: turn   wheel or + / -: zoom   i j k l: tilt / turn")
        for k, txt in enumerate(lines):
            yy = 34 + 30 * k if k < len(lines) - 1 else ov.shape[0] - 16
            cv2.putText(ov, txt, (16, yy), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(ov, txt, (16, yy), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 2, cv2.LINE_AA)
        return ov

    def _render_view(self, pose):
        """Only the 3D view (orbit changed, machine still)."""
        self.view_dirty = False
        _, ov = self.r.render(self.world.group_offsets(*pose), overview=True, view=self.view(), main=False)
        if ov is not None:
            self.overview = self._decorate(ov, pose)

    def _render(self, pose):
        img = self.r.render(self.world.group_offsets(*pose), overview=self.want_overview,
                            view=self.view() if self.want_overview else None)
        if self.want_overview:
            img, ov = img
            self.view_dirty = False
            if ov is not None:
                self.overview = self._decorate(ov, pose)
        img = cv2.remap(img, self.mapx, self.mapy, cv2.INTER_LINEAR, borderValue=(40, 40, 40))
        if self.blur > 0:
            img = cv2.GaussianBlur(img, (0, 0), self.blur)
        return img.astype(np.int16)

    def _run(self):
        while self.alive:
            if self.paused:
                time.sleep(0.2)
                continue
            t_start = time.time()
            pose = self._pose()
            if pose != self.base_pose:
                try:
                    self.base = self._render(pose)
                except Exception as e:
                    print("[SimCamera] render failed:", e)
                    time.sleep(1)
                    continue
                self.base_pose, self.base_t = pose, t_start
            elif self.want_overview and self.view_dirty:
                try:
                    self._render_view(pose)
                except Exception as e:
                    print("[SimCamera] 3D view failed:", e)
            cv2.randn(self.n16, 0, self.noise)
            f = np.clip(self.base + self.n16, 0, 255).astype(np.uint8)
            stamp = time.time() if self._pose() == self.base_pose else self.base_t
            with self.cond:
                self.frame, self.t, self.n = f, stamp, self.n + 1
                self.cond.notify_all()
            time.sleep(max(0.0, self.period - (time.time() - t_start)))

    def latest(self, timeout=60.0):
        end = time.time() + timeout
        with self.cond:
            while self.frame is None:
                if not self.cond.wait(max(0.0, end - time.time())):
                    raise SystemExit("The simulated camera gives no pictures (Blender?).")
            return self.frame

    def frames_after(self, t0, n, timeout):
        out, last, end = [], -1, time.time() + timeout + 5
        with self.cond:
            while len(out) < n and time.time() < end:
                if self.frame is not None and self.t > t0 and self.n != last:
                    out.append(self.frame)
                    last = self.n
                self.cond.wait(0.2)
        return out

    def close(self):
        self.alive = False
        self.r.close()


# ====================================================================== wiring

def make(cfg=None, overview=False):
    """(world, GantryLink to the simulated Uno, SimCamera). overview: also render a 3D view."""
    from gantry import GantryLink
    world = World(cfg)
    box = []

    def factory(out):
        g = WorldGantry(out, world)
        box.append(g)
        return g

    link = GantryLink(simulate=True, sim_class=factory)
    cam = SimCamera(world, box[0], overview=overview)
    return world, link, cam


def _move(V, mv):
    """A part moved from its CAD place: turned rotate_z deg about the vertical through `about`,
    then shifted by `translate` (CAD frame, mm)."""
    V = np.array(V, dtype=np.float64)
    if mv.get("rotate_z"):
        a = math.radians(mv["rotate_z"])
        c = np.float64(mv["about"][:2])
        d = V[:, :2] - c
        V[:, :2] = c + d @ np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])
    return V + np.float64(mv.get("translate", [0, 0, 0]))


def export_web(world, out_dir, force=False):
    """The scene for the dashboard's three.js view (sim_out/web): scene.json (groups, colours,
    mat, frame, markers, camera, beacon; Blender frame = mat (x, -y, h), mm) and scene.bin
    (float32 positions, then uint32 triangle indices, per mesh). Meshes of one group and colour
    are merged. Rebuilt only when the model or its settings are newer."""
    os.makedirs(out_dir, exist_ok=True)
    js = os.path.join(out_dir, "scene.json")
    srcs = [os.path.join(HERE, "robot_sim.json"), os.path.join(HERE, world.cfg["model"]["parts"]), __file__,
            os.path.join(HERE, "gripper_rig.py")]
    g = world.cfg["model"].get("gripper") or {}
    if g.get("parts_npz"):
        srcs += [os.path.join(HERE, g["parts_npz"]), os.path.join(HERE, g.get("body", "../gripper_body.json"))]
    elif g.get("stl"):
        srcs.append(os.path.join(HERE, g["stl"]))
    if not force and os.path.exists(js) and os.path.getmtime(js) > max(os.path.getmtime(p) for p in srcs):
        return js
    base = os.path.join(out_dir, "build")
    world.build_scene(base)
    meta = json.load(open(base + ".json"))
    arr = np.load(base + ".npz")
    merged = {}
    for o in meta["objects"]:
        key = (o["group"], tuple(round(c, 3) for c in o["color"]), o.get("rig"))
        m = merged.setdefault(key, {"v": [], "f": [], "n": 0, "names": []})
        V, F = arr[o["key"] + "_v"], arr[o["key"] + "_f"]
        used = np.unique(F)                                  # only the vertices this part uses
        remap = np.zeros(len(V), np.uint32)
        remap[used] = np.arange(len(used), dtype=np.uint32)
        V, F = V[used], remap[F]
        m["v"].append(V.astype(np.float32))
        m["f"].append(F.astype(np.uint32) + m["n"])
        m["n"] += len(V)
        m["names"].append(o["name"])
    blobs, meshes, at = [], [], 0
    for (g, col, rig), m in merged.items():
        V, F = np.concatenate(m["v"]).ravel(), np.concatenate(m["f"]).ravel()
        meshes.append({"group": g, "color": list(col), "pos": [at, len(V)], "idx": [at + V.nbytes, len(F)],
                       "parts": sorted(set(m["names"]))[:12], **({"rig": rig} if rig else {})})
        blobs += [V.tobytes(), F.tobytes()]
        at += V.nbytes + F.nbytes
    with open(os.path.join(out_dir, "scene.bin"), "wb") as f:
        f.write(b"".join(blobs))
    os.replace(meta["mat"]["image"], os.path.join(out_dir, "mat.png"))
    markers = []
    for mk in meta["markers"]:
        name = f"marker{mk['id']}.png"
        os.replace(mk["image"], os.path.join(out_dir, name))
        markers.append({"id": mk["id"], "image": name, "corners": mk["corners"]})
    m = world.cfg["mat"]
    K, dist, (W, H) = world.intrinsics()
    web = {"meshes": meshes, "mat": {"image": "mat.png", "rect": meta["mat"]["rect"]},
           "table": meta["table"], "boxes": meta["boxes"], "markers": markers,
           "camera": {"matrix": meta["camera"]["matrix"], "size": [W, H], "fy": float(K[1, 1]),
                      "cx": float(K[0, 2]), "cy": float(K[1, 2])},
           "overview": meta["overview"], "beacon": meta["beacon"],
           "grid": {"cell": m["cell"], "cols": m["cols"], "rows": m["rows"], "board_cols": m["board_cols"]},
           "frame": world.cfg["model"]["frame"], "gripper": meta.get("gripper")}
    with open(js, "w") as f:
        json.dump(web, f)
    for ext in (".json", ".npz"):
        try:
            os.remove(base + ext)
        except OSError:
            pass
    return js


def truth_report(world, gantry):
    """What the calibration should have found."""
    t = world.cfg["truth"]
    between = t["y_dir_deg"] - t["x_dir_deg"]
    off = gantry.off
    lines = ["Simulator truth:",
             f"  steps / mm   X {world.spm[0]:.3f}  Y {world.spm[1]:.3f}",
             f"  angle between X and Y {between:.2f} deg; +X {t['x_dir_deg']:.2f} deg, +Y {t['y_dir_deg']:.2f} deg",
             f"  backlash X {t['backlash_mm'][0]:.2f} mm  Y {t['backlash_mm'][1]:.2f} mm",
             f"  current homing offsets (physical - commanded): X {off[0]:.0f}  Y {off[1]:.0f}  Z {off[2]:.0f}"]
    from board_vision import square_to_cell
    m = world.cfg["mat"]
    for sq in ("a1", "h8"):
        col, row = square_to_cell("abcdefgh".index(sq[0]), int(sq[1]) - 1, m["rotation"])
        s = world.steps_for_finger(((col + 0.5) * m["cell"], (row + 0.5) * m["cell"]))
        lines.append(f"  fingers over {sq}: X {s[0] - off[0]:.0f}  Y {s[1] - off[1]:.0f} steps (commanded)")
    mk = world.marker_truth(*gantry.physical_now())
    lines.append("  gripper markers now: " + ", ".join(f"ID {i} at ({p[0]:.1f}, {p[1]:.1f}) mm, h {p[2]:.1f}"
                                                     for i, p in mk.items()))
    return "\n".join(lines)
