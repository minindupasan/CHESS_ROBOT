"""
Digital twin for the dashboard: one 3D model of the machine (sim/world.py's), fed either by
the 3D simulator or by the real robot, plus "go to this cell" navigation.

* LinkSwitch looks like one gantry.GantryLink to the rest of the server (game loop, dashboard
  serial relay); behind it sits the real Uno or the simulated one, and Twin swaps them.
* Sim mode: the simulated Uno (WorldGantry) and its rendered camera. The arm uses the last
  simulator calibration (sim_out/gantry_motor_calibration.json, from
  `gantry_calibrate.py --sim`), or the simulator's true geometry when there is none. Nothing
  of the real robot's calibration is read or written.
* Real mode: the Arduino. Its @S positions go through the real board calibration (a1, file
  and rank vectors) onto the mat, so the 3D model shows where the real gripper is.
* pose() -> what the browser draws: jaw point (mat x, y, h mm), the moving groups' shifts
  (Blender frame), target, state, and the navigation in progress.
"""
import json
import math
import os
import threading
import time

import numpy as np

import arm_kinematics as ak
from board_vision import square_to_cell
from gantry import GantryError, GantryLink

HERE = os.path.dirname(os.path.abspath(__file__))
WEB_DIR = os.path.join(HERE, "sim_out", "web")
SIM_CAL_FILE = os.path.join(HERE, "sim_out", "gantry_motor_calibration.json")
PICK_H = 20.0             # jaw height above the mat at zPick (what the touch-off sets); the bottom
                          # switch stops the jaw point at 17.7 mm (closed tips 10 mm above the mat)
FILES = "abcdefgh"


class LinkSwitch:
    """Stands in for a GantryLink; Twin.swap() changes which link is behind it. SSE
    subscribers move over to the new link, and the calibration hook follows the active one."""

    def __init__(self, link):
        d = self.__dict__
        d["_link"], d["_queues"], d["_on_cal"], d["busy_reason"] = link, set(), None, None
        self._hook(link)

    def _hook(self, link):
        def on_cal(cal, l=link):
            if self._on_cal and self._link is l:
                self._on_cal(cal)
        link.on_cal = on_cal

    def __getattr__(self, k):
        return getattr(self.__dict__["_link"], k)

    def __setattr__(self, k, v):
        if k == "on_cal":
            self.__dict__["_on_cal"] = v
        elif k in self.__dict__:
            self.__dict__[k] = v
        else:
            setattr(self._link, k, v)

    @property
    def active(self):
        return self._link

    def subscribe(self):
        q = self._link.subscribe()
        self._queues.add(q)
        return q

    def unsubscribe(self, q):
        self._queues.discard(q)
        self._link.unsubscribe(q)

    def info(self):
        d = self._link.info()
        d["busy"] = self.busy_reason
        return d

    def swap(self, new):
        old = self._link
        for q in list(self._queues):
            old.unsubscribe(q)
            new.subscribers.add(q)
        self.__dict__["_link"] = new
        self._hook(new)
        if self._on_cal:
            self._on_cal(dict(new.board_cal) if new.board_cal_seen else {})
        return old


class SimFeed:
    """The simulated camera as a cv2.VideoCapture-like source for the game's capture loop."""
    def __init__(self, cam, scale=0.5, fps=8.0):
        self.cam, self.scale, self.period = cam, scale, 1.0 / fps
        cam.paused = False

    def read(self):
        import cv2
        time.sleep(self.period)
        try:
            f = self.cam.latest(timeout=30)
        except SystemExit:
            return False, None
        return True, cv2.resize(f, None, fx=self.scale, fy=self.scale, interpolation=cv2.INTER_AREA)

    def release(self):
        self.cam.paused = True


class Twin:
    def __init__(self, serial_port=None, start="auto"):
        from sim import world as sw
        self.sw = sw
        self.world = sw.World()
        self.cell = float(self.world.cfg["mat"]["cell"])
        self.serial_port = serial_port
        self.mode = None
        self.sim_link = self.sim_g = self.cam = None
        self.sim_cal_source = None
        self.cam_error = None
        self.lock = threading.RLock()
        self.on_mode = []                     # callbacks(mode) after a switch
        self.nav = {"seq": 0, "busy": False, "phase": "idle", "target": None, "path": [],
                    "message": "", "error": None, "result": None}
        self.arm = None
        link = None
        if start != "sim":
            try:
                link = GantryLink(port=serial_port, fallback=False)
                self.mode = "real"
            except GantryError as e:
                print(f"[Twin] {e}: starting the 3D simulator")
        if link is None:
            link = self._sim()
            self.mode = "sim"
        self.link = LinkSwitch(link)
        self.arm = ak.ArmKinematics(self.link)
        self.arm.rotation_fn = self.rotation
        try:
            sw.export_web(self.world, WEB_DIR)
        except Exception as e:
            print(f"[Twin] could not export the 3D scene: {e}")
        self.cond = threading.Condition()
        self.latest, self.pose_n = None, 0
        threading.Thread(target=self._pose_loop, daemon=True).start()
        # camera sync (real robot): where the ArUco markers put the jaws vs where the steps do
        self.cam = None                          # latest camera look {"t", "jaw", "steps_jaw", "h_from"}
        self.cam_off = None                      # smoothed camera - steps jaw point (mm, x y h)
        self._cam_home = None
        threading.Thread(target=self._cam_loop, daemon=True).start()

    # ---------------------------------------------------------------- modes
    def _sim(self):
        """The simulated Uno (made once, then kept running) and its camera when Blender is there."""
        if self.sim_link is None:
            box = []

            def factory(out):
                g = self.sw.WorldGantry(out, self.world)
                box.append(g)
                return g
            self.sim_link = GantryLink(simulate=True, sim_class=factory)
            self.sim_g = box[0]
            threading.Thread(target=self._sim_setup, daemon=True).start()
            if os.path.exists(self.sw.BLENDER):
                try:
                    self.cam = self.sw.SimCamera(self.world, self.sim_g)
                    self.cam.paused = True          # renders only while the game's camera loop reads it
                except Exception as e:
                    self.cam, self.cam_error = None, str(e)
            else:
                self.cam_error = f"Blender not found at {self.sw.BLENDER}"
        return self.sim_link

    def _sim_setup(self):
        """Puts the simulator calibration on the simulated Uno and homes it."""
        l = self.sim_link
        t0 = time.time()
        while not l.boot and time.time() - t0 < 5:
            time.sleep(0.05)
        try:
            l.cmd("home", timeout=5)
            l.wait_idle(timeout=90)
            l.write_cal(ak.cal_to_uno(self.sim_calibration()))
            print(f"[Twin] simulator homed; calibration from {self.sim_cal_source}")
        except GantryError as e:
            print(f"[Twin] simulator setup: {e}")

    def sim_calibration(self):
        """Board calibration for the simulated Uno (commanded steps, fresh homing)."""
        try:
            res = json.load(open(SIM_CAL_FILE))
            g = res["game"]
            sx = int(g.get("x_shift") or 0)     # that run moved X 0; the fresh simulated Uno has not
            cal = {"a1": [g["a1"][0] + sx, g["a1"][1]], "h8": [g["h8"][0] + sx, g["h8"][1]],
                   "fileVec": g["fileVec"], "rankVec": g["rankVec"], "filesAlongY": bool(g["filesAlongY"]),
                   "spm": list(g["spm"])[:2] + [self.world.z_spm], "zPick": int(g.get("zPick") or 11900),
                   "zTravel": 0}
            self.sim_cal_source = "the simulator calibration (" + res.get("date", "sim_out") + ")"
        except (OSError, ValueError, KeyError, TypeError):
            w, off = self.world, self.sim_g.off
            cmd = lambda xy: [float(v - o) for v, o in zip(w.steps_for_finger(xy), off)]
            c = lambda sq: [(square_to_cell(FILES.index(sq[0]), int(sq[1]) - 1, self.sim_rotation())[i] + 0.5) * self.cell
                            for i in (0, 1)]
            a1, b1, a2, h8 = cmd(c("a1")), cmd(c("b1")), cmd(c("a2")), cmd(c("h8"))
            t = w.cfg["truth"]
            cal = {"a1": [round(v) for v in a1], "h8": [round(v) for v in h8],
                   "fileVec": [b1[0] - a1[0], b1[1] - a1[1]], "rankVec": [a2[0] - a1[0], a2[1] - a1[1]],
                   "filesAlongY": False, "spm": list(w.spm) + [w.z_spm],
                   "zPick": int(round((t["finger_h_at_z0"] - PICK_H) * w.z_spm - off[2])), "zTravel": 0}
            self.sim_cal_source = "the simulator's true geometry (no sim calibration yet)"
        fv, rv = cal["fileVec"], cal["rankVec"]
        cal["park"] = [round(cal["a1"][0] - 0.5 * fv[0] - 0.5 * rv[0]),     # a1's outer corner
                       round(cal["a1"][1] - 0.5 * fv[1] - 0.5 * rv[1])]
        return cal

    def sim_rotation(self):
        return int(self.world.cfg["mat"]["rotation"])

    def rotation(self):
        if self.mode == "sim":
            return self.sim_rotation()
        from grid_mask import load_rotation
        return load_rotation()

    def set_mode(self, mode):
        """Switches between "sim" and "real". Raises GantryError when it can't."""
        with self.lock:
            if mode == self.mode:
                return self.mode
            if self.nav["busy"] or self.link.busy_reason:
                raise GantryError(f"busy - {self.link.busy_reason or 'navigating'}")
            if mode == "real":
                new = GantryLink(port=self.serial_port, fallback=False)     # raises: no Arduino
            elif mode == "sim":
                new = self._sim()
            else:
                raise GantryError(f"unknown mode {mode!r}")
            old = self.link.swap(new)
            if old is not self.sim_link:
                old.close()                    # free the serial port for other tools
            self.mode = mode
            if mode == "real":
                threading.Thread(target=self._ask_cal, args=(new,), daemon=True).start()
            if self.cam is not None and mode == "real":
                self.cam.paused = True
        for fn in self.on_mode:
            try:
                fn(mode)
            except Exception as e:
                print(f"[Twin] mode hook failed: {e}")
        print(f"[Twin] now in {mode} mode ({self.link.port})")
        return mode

    def _ask_cal(self, link):
        time.sleep(3)
        if self.link.active is link and not link.board_cal_seen:
            try:
                link.read_cal()
            except GantryError as e:
                print(f"[Twin] no calibration from the Uno ({e})")

    def sim_corners(self, scale=0.5):
        """Where the 12 x 8 grid's outer corners are in the simulated camera's picture (px)."""
        import cv2
        cam = self.world.cfg["camera"]
        K, dist, _ = self.world.intrinsics()
        g = self.world.cfg["mat"]
        W, H = g["cols"] * g["cell"], g["rows"] * g["cell"]
        pts = np.float64([[0, 0, 0], [W, 0, 0], [W, H, 0], [0, H, 0]])
        uv, _ = cv2.projectPoints(pts, np.float64(cam["rvec"]), np.float64(cam["tvec"]), K, dist)
        return (uv.reshape(-1, 2) * scale).astype(np.float32)

    # ---------------------------------------------------------------- geometry
    def _cal(self):
        self.arm.cal = ak.load_calibration()
        return self.arm.cal

    def _z_spm(self, cal):
        spm = cal.get("spm") or []
        return float(spm[2]) if len(spm) > 2 and spm[2] else self.world.z_spm

    def steps_to_jaw(self, x, y, z, cal=None):
        """Commanded steps -> jaw point (mat x, y, h mm), through the board calibration."""
        cal = cal or self.arm.cal
        col, row = self.arm.steps_to_cell(x, y)
        h = PICK_H + (cal["zPick"] - z) / self._z_spm(cal)
        return [(col + 0.5) * self.cell, (row + 0.5) * self.cell, h]

    def jaw_to_phys(self, jaw):
        """Mat jaw point -> the simulated machine's physical steps that put the model there."""
        x, y = self.world.steps_for_finger(jaw[:2])
        z = (self.world.cfg["truth"]["finger_h_at_z0"] - jaw[2]) * self.world.z_spm
        return [float(x), float(y), float(z)]

    def cell_name(self, col, row):
        g = self.world.cfg["mat"]
        if col >= g["board_cols"]:
            return f"C{(col - g['board_cols']) * g['rows'] + row}"
        rot = self.rotation()
        for f in range(8):
            for r in range(8):
                if square_to_cell(f, r, rot) == (col, row):
                    return f"{FILES[f]}{r + 1}"
        return f"{col},{row}"

    def parse_cell(self, text):
        """'e4' | 'C5' (capture box) | 'col,row' -> (col, row)."""
        t = str(text).strip().lower()
        g = self.world.cfg["mat"]
        if len(t) == 2 and t[0] in FILES and t[1] in "12345678":
            return square_to_cell(FILES.index(t[0]), int(t[1]) - 1, self.rotation())
        if t.startswith("c") and t[1:].isdigit() and 0 <= int(t[1:]) < 32:
            k = int(t[1:])
            return g["board_cols"] + k // g["rows"], k % g["rows"]
        if "," in t:
            c, r = (int(v) for v in t.split(","))
            if 0 <= c < g["cols"] and 0 <= r < g["rows"]:
                return c, r
        raise ValueError(f"no cell {text!r}: use a square (e4), a capture box (C0..C31) or col,row")

    def travel(self):
        """{axis index: max commanded steps} from the firmware's @C lines (0 = no limit)."""
        out = {}
        for i, a in enumerate("XYZ"):
            line = self.link.replay.get(a)
            if line:
                try:
                    out[i] = int(line.split()[5])
                except (IndexError, ValueError):
                    pass
        return out

    def reach(self, x, y):
        tr = self.travel()
        for i, v in ((0, x), (1, y)):
            if v < 0 or (tr.get(i) and v > tr[i]):
                return False
        return True

    def cells(self):
        """Every mat cell with its name, steps and whether the gantry can get there."""
        cal = self._cal()
        g = self.world.cfg["mat"]
        out = []
        for col in range(g["cols"]):
            for row in range(g["rows"]):
                x, y = self.arm.cell_to_jaw_steps(col, row)
                out.append({"col": col, "row": row, "name": self.cell_name(col, row),
                            "steps": [x, y], "reach": self.reach(x, y)})
        return {"cells": out, "zPick": cal["zPick"], "zTravel": cal["zTravel"]}

    # ---------------------------------------------------------------- pose stream
    def pose(self):
        st = self.link.status
        cal = self.arm.cal
        out = {"mode": self.mode, "t": time.time(), "port": self.link.port, "nav": self.nav,
               "busy": self.link.busy_reason}
        if st is None:
            out["state"] = "OFFLINE"
            return out
        out.update(state=st["state"], pos=st["pos"], tgt=st["tgt"], homed=st["homed"], grip=st.get("grip"),
                   grip_on=st.get("grip_on"))
        try:
            if self.mode == "sim" and self.sim_g is not None:
                phys = self.sim_g.physical_now()
                jaw = self.world.finger_point(*phys).tolist()
                tphys = [t + o for t, o in zip(self.sim_g.tgt, self.sim_g.off)]
                tjaw = self.world.finger_point(*tphys).tolist()
            else:
                jaw = self.real_jaw(st["pos"], cal)
                tjaw = self.real_jaw(st["tgt"], cal)
                src = "steps"
                off = self._cam_offset()
                if off is not None:                  # the camera's correction: model follows the real gripper
                    jaw = [a + b for a, b in zip(jaw, off)]
                    tjaw = [a + b for a, b in zip(tjaw, off)]
                    src = "camera" if self.cam and time.time() - self.cam["t"] < 1.5 else "steps + last camera fix"
                out["jaw_src"] = src
                if self.cam:
                    out["cam"] = {"age_s": round(time.time() - self.cam["t"], 2), "jaw": self.cam["jaw"],
                                  "off": [round(v, 2) for v in (off or [0, 0, 0])], "h_from": self.cam["h_from"]}
                phys = self.jaw_to_phys(jaw)
            out["jaw"] = [round(v, 2) for v in jaw]
            out["tjaw"] = [round(v, 2) for v in tjaw]
            out["off"] = {k: [round(v, 2) for v in d] for k, d in self.world.group_offsets(*phys).items()}
            c, r = self.arm.steps_to_cell(*st["pos"][:2])
            out["over"] = [round(c, 3), round(r, 3)]
        except Exception as e:                   # e.g. a calibration without vectors yet
            out["error"] = str(e)
        return out

    def real_jaw(self, pos, cal=None):
        """Where the steps put the jaw point (mat x, y, tip h mm), the jaw offset taken out
        (the steps include it so the jaws, not the camera point, land on the square)."""
        cal = cal or self.arm.cal
        jx, jy = self.arm._jaw_steps()
        jaw = self.steps_to_jaw(pos[0] - jx, pos[1] - jy, pos[2], cal=cal)
        vis = self.arm.vision_fn() if self.arm.vision_fn else None
        if vis is not None:                      # height from the camera's gripper model, not the touch-off guess
            try:
                mdl = vis.model()
                if mdl.h0 is not None:
                    jaw[2] = mdl.h_at(pos[2])
            except Exception:
                pass
        return jaw

    def _cam_offset(self):
        hc = getattr(self.link, "home_count", None)
        if hc != self._cam_home:                 # homed: the counters are exact again
            self._cam_home, self.cam_off = hc, None
        return self.cam_off

    def _cam_loop(self):
        """Real robot: looks at the gripper markers ~4 times a second and keeps the camera - steps
        offset of the jaw point. Pictures lag the motors, so the offset is only updated while the
        gantry is (nearly) still; during a move the steps carry the model with the last offset."""
        import config
        while True:
            time.sleep(0.25)
            try:
                if self.mode != "real" or not getattr(config, "TWIN_CAMERA_SYNC", True):
                    continue
                vis = self.arm.vision_fn() if self.arm.vision_fn else None
                st = self.link.status
                if vis is None or st is None or st["homed"] != 7:
                    continue
                still = all(abs(v) < 30 for v in st.get("vel", [0, 0, 0]))
                if not still:
                    continue
                pos = list(st["pos"])
                if not vis.lock.acquire(blocking=False):     # a camera fix is running: leave it the camera
                    continue
                try:
                    r = vis.measure(pos[2], n=1, log=None, skip=1, keep=False)
                finally:
                    vis.lock.release()
                st2 = self.link.status
                if "error" in r or not r.get("trusted") or st2 is None or list(st2["pos"]) != pos:
                    continue
                cx, cy = r["mat"]
                if not self.arm._tcp_taught():   # untaught camera point: the real jaws sit the jaw offset back
                    jx, jy = self.arm._jaw_mm(pos[0], pos[1])
                    cx, cy = cx - jx, cy - jy
                cam = [cx, cy, float(r["height_mm"])]
                sj = self.real_jaw(pos)
                new = [cam[0] - sj[0], cam[1] - sj[1], (cam[2] - sj[2]) if r.get("h_from") == "markers" else 0.0]
                old = self._cam_offset()
                self.cam_off = new if old is None else [0.5 * a + 0.5 * b for a, b in zip(old, new)]
                if old is not None and r.get("h_from") != "markers":
                    self.cam_off[2] = old[2]     # keep the last height the markers measured
                self.cam = {"t": time.time(), "jaw": [round(v, 2) for v in cam], "steps_jaw": [round(v, 2) for v in sj],
                            "h_from": r.get("h_from")}
            except Exception as e:
                print(f"[twin] camera sync: {e}")
                time.sleep(2)

    def _pose_loop(self):
        k = 0
        while True:
            if k % 20 == 0:
                try:
                    self._cal()
                except Exception:
                    pass
            k += 1
            p = self.pose()
            with self.cond:
                self.latest, self.pose_n = p, self.pose_n + 1
                self.cond.notify_all()
            time.sleep(0.05)

    def wait_pose(self, last_n, timeout=15):
        with self.cond:
            self.cond.wait_for(lambda: self.pose_n != last_n, timeout)
            return self.latest, self.pose_n

    # ---------------------------------------------------------------- navigation
    def goto(self, cell, lower=False):
        """Starts moving the jaws over a mat cell: lift to the travel height, cross, and (lower)
        go down to the pick height and back up. Returns the plan; progress shows in pose()["nav"]."""
        col, row = self.parse_cell(cell)
        with self.lock:
            if self.nav["busy"]:
                raise GantryError("already navigating")
            if self.link.busy_reason:
                raise GantryError(f"busy - {self.link.busy_reason}")
            st = self.link.status
            if st is None:
                raise GantryError("no status from the robot yet")
            if st["state"] == "ALARM":
                raise GantryError("the robot is in ALARM - unlock and home it first")
            if st["homed"] != 7 and self.mode == "real":
                raise GantryError("the robot is not homed - press Home all first")
            cal = self._cal()
            x, y = self.arm.cell_to_jaw_steps(col, row)      # jaws over the centre (config.JAW_OFFSET_STEPS)
            if not self.reach(x, y):
                raise GantryError(f"{self.cell_name(col, row)} is outside the gantry's travel (x {x}, y {y})")
            zt, zp = cal["zTravel"], cal["zPick"]
            if zp and self.mode == "real":
                zp += self.arm.jaw_offset()[2]               # jaw offset Z (+ = lower)
            here = self.steps_to_jaw(*st["pos"], cal=cal)
            path = [here, self.steps_to_jaw(st["pos"][0], st["pos"][1], zt, cal), self.steps_to_jaw(x, y, zt, cal)]
            if lower:
                path += [self.steps_to_jaw(x, y, zp, cal), self.steps_to_jaw(x, y, zt, cal)]
            name = self.cell_name(col, row)
            centre = [(col + 0.5) * self.cell, (row + 0.5) * self.cell]
            self.nav = {"seq": self.nav["seq"] + 1, "busy": True, "phase": "start", "target": name,
                        "cell": [col, row], "centre": centre, "steps": [x, y], "lower": bool(lower),
                        "path": [[round(v, 1) for v in p] for p in path], "message": f"Going to {name}",
                        "error": None, "result": None, "t0": time.time()}
            self.link.busy_reason = f"navigating to {name}"
        threading.Thread(target=self._run_nav, args=(x, y, zt, zp, lower, name, centre), daemon=True).start()
        return self.nav

    def _phase(self, phase, msg):
        self.nav = dict(self.nav, phase=phase, message=msg)

    def _run_nav(self, x, y, zt, zp, lower, name, centre):
        try:
            st = self.link.status
            if st["homed"] != 7:                     # simulator only (checked in goto)
                self._phase("home", "Homing the simulated robot first")
                self.link.cmd("home", timeout=5)
                self.link.wait_idle(timeout=120)
            self._phase("lift", "Lifting to the travel height")
            self.arm._move(z=zt)
            self._phase("travel", f"Crossing to {name}")
            real = self.mode == "real" and self.arm.vision_fn
            x0, y0 = x, y                            # from the steps model
            if real:                                 # start from the slip the camera measured last
                dx, dy = self.arm._drift_now()
                x, y = max(0, x + dx), max(0, y + dy)
            self.arm._move(x=x, y=y)
            if real:
                self._phase("camera", f"Camera check over {name}")
                x, y = self.arm.vision_fix(x, y, centre, zt, f"goto {name}")
                if self.arm.last_fix.get("ok"):
                    self.arm._set_drift(x - x0, y - y0)
            if lower:
                self._phase("lower", f"Lowering onto {name}")
                self.arm._move(z=zp)
                time.sleep(0.8)
                if self.mode == "real" and self.arm.vision_fn:
                    self._phase("camera", f"Centring the jaws on {name}")
                    x, y = self.arm.vision_fix(x, y, centre, zp, f"goto {name} (lowered)", fix_z=True)
                    if self.arm.last_fix.get("ok"):
                        self.arm._set_drift(x - x0, y - y0)
            res = self._landing(centre)
            if lower:
                self._phase("raise", "Back up to the travel height")
                self.arm._move(z=zt)
            msg = f"At {name}"
            if res:
                msg += f": jaws {res['err_mm']:.2f} mm from the centre"
            self.nav = dict(self.nav, busy=False, phase="done", message=msg, result=res, t1=time.time())
        except Exception as e:
            self.nav = dict(self.nav, busy=False, phase="error", error=str(e), message=f"Stopped: {e}")
        finally:
            self.link.busy_reason = None

    def _landing(self, centre):
        """Sim: where the jaws really are against the cell centre (the beacon's check)."""
        if self.mode != "sim" or self.sim_g is None:
            return None
        jaw = self.world.finger_point(*self.sim_g.physical_now())
        e = jaw[:2] - np.float64(centre)
        return {"jaw": [round(v, 2) for v in jaw.tolist()], "err": [round(v, 2) for v in e.tolist()],
                "err_mm": round(float(math.hypot(*e)), 3)}

    def info(self):
        d = {"mode": self.mode, "port": self.link.port, "sim_camera": self.cam is not None,
             "sim_camera_error": self.cam_error, "sim_calibration": self.sim_cal_source,
             "real_port_hint": self.serial_port}
        try:
            d.update(self.cells())
        except Exception as e:
            d["cells_error"] = str(e)
        return d
