"""
Runs gantry_calibrate.py inside the game server, driven from the admin panel.

gantry_calibrate.run() is used as it is (the file is not changed). Around it:
  * camera   - the frames the server's capture loop already reads (no second camera open)
  * link     - the server's own gantry link (sim or real)
  * keys     - the admin panel's buttons/keys (touch-off: w a s d r f 1 2 3 Enter Esc)
  * print    - every line goes to the panel's log as well as to the terminal
  * input()  - the "write it to the Uno?" question is answered in the panel
  * saving   - through this server's POST /api/calibration, so sim runs never touch the real
               files (sim results go to sim_out/)

Also: ArUco detection on the current camera picture (ids, pixel corners, pose on the mat).
"""

import builtins
import os
import queue
import threading
import time
import types

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


class FrameCam:
    """gantry_calibrate's Camera interface on top of a function returning the newest frame."""

    def __init__(self, get_frame):
        self.get_frame = get_frame
        self.cond = threading.Condition()
        self.frame, self.t, self.n = None, 0.0, 0
        self.alive = True
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        last = None
        while self.alive:
            f = self.get_frame()
            if f is not None and f is not last:
                last = f
                with self.cond:
                    self.frame, self.t, self.n = f, time.time(), self.n + 1
                    self.cond.notify_all()
            time.sleep(0.01)

    def latest(self, timeout=5.0):
        end = time.time() + timeout
        with self.cond:
            while self.frame is None:
                if not self.cond.wait(max(0.0, end - time.time())):
                    raise SystemExit("The camera gives no pictures.")
            return self.frame

    def frames_after(self, t0, n, timeout):
        out, last, end = [], -1, time.time() + timeout
        with self.cond:
            while len(out) < n and time.time() < end:
                if self.frame is not None and self.t > t0 and self.n != last:
                    out.append(self.frame)
                    last = self.n
                self.cond.wait(0.2)
        return out

    def close(self):
        self.alive = False


class CalibRunner:
    def __init__(self):
        self.lock = threading.Lock()
        self.lines, self.seq = [], 0
        self.running, self.phase, self.result, self.error = False, "idle", None, None
        self.started = self.finished = None
        self.question, self._answer = None, None
        self._answered = threading.Event()
        self.keys = None
        self.opts = {}

    # ------------------------------------------------------------ log
    def log(self, text):
        with self.lock:
            for ln in str(text).split("\n"):
                self.seq += 1
                self.lines.append({"n": self.seq, "t": time.strftime("%H:%M:%S"), "text": ln})
            del self.lines[:-600]
            low = str(text).lower()
            if "touch-off on" in low:
                self.phase = "touch-off"
            elif "looking for the board" in low:
                self.phase = "board"
            elif "steps / mm" in low or "steps/mm" in low:
                self.phase = "fitting" if self.phase in ("board", "sweep", "starting") else self.phase
            elif "home" in low and self.phase == "starting":
                self.phase = "homing"

    def status(self, since=0):
        with self.lock:
            return {"running": self.running, "phase": self.phase, "error": self.error,
                    "question": self.question, "started": self.started, "finished": self.finished,
                    "opts": self.opts, "touch": self.phase == "touch-off",
                    "lines": [l for l in self.lines if l["n"] > since], "seq": self.seq,
                    "result": self.result}

    # ------------------------------------------------------------ web input
    def key(self, k):
        if not self.running or not self.keys:
            return False
        code = {"enter": 13, "esc": 27}.get(k, None)
        if code is None and len(k) == 1:
            code = ord(k.lower())
        if code is None:
            return False
        self.keys.q.put(code)
        return True

    def answer(self, yes):
        self._answer = "y" if yes else "n"
        self._answered.set()

    def stop(self, link):
        if not self.running:
            return
        self.log("■ Stop pressed")
        if self.question:
            self.answer(False)
        if self.keys:
            self.keys.q.put(27)
        try:
            link.send("stop\n")
        except Exception:
            pass

    # ------------------------------------------------------------ run
    def start(self, opts, link, get_frame, twin, server_url):
        with self.lock:
            if self.running:
                raise RuntimeError("a calibration is already running")
            self.running, self.phase, self.result, self.error = True, "starting", None, None
            self.lines, self.started, self.finished = [], time.time(), None
            self.opts = dict(opts)
        threading.Thread(target=self._run, args=(opts, link, get_frame, twin, server_url), daemon=True).start()

    def _run(self, opts, link, get_frame, twin, server_url):
        import gantry_calibrate as GC
        runner = self
        sim = twin.mode == "sim"

        class WebKeys:
            """Stands in for gantry_calibrate.TermKeys: the keys come from the admin panel."""
            all = []

            def __init__(self):
                WebKeys.all.append(self)
                self.q, self.on, self.saved = queue.Queue(), True, None
                runner.keys = self

            def get(self):
                try:
                    return self.q.get_nowait()
                except queue.Empty:
                    return 255

            def stop(self):
                pass

        def web_print(*a, sep=" ", end="\n", **k):
            text = sep.join(str(x) for x in a)
            builtins.print("[Calibrate]", text)
            runner.log(text)

        def web_input(prompt=""):
            runner.log(prompt)
            with runner.lock:
                runner.question, runner._answer = prompt.strip(), None
            runner._answered.clear()
            runner.phase = "question"
            runner._answered.wait(900)
            with runner.lock:
                ans, runner.question = runner._answer or "n", None
            runner.log("→ " + ("yes" if ans == "y" else "no"))
            return ans

        saved = {k: getattr(GC, k) for k in ("TermKeys", "OUT_FILE", "FINGERS_FILE")}
        had_print, had_input = "print" in GC.__dict__, "input" in GC.__dict__
        out_dir = os.path.join(HERE, "sim_out") if sim else HERE
        os.makedirs(out_dir, exist_ok=True)
        cam = FrameCam(get_frame)
        try:
            GC.TermKeys = WebKeys
            GC.print = web_print
            GC.input = web_input
            GC.OUT_FILE = os.path.join(out_dir, "gantry_motor_calibration.json")
            GC.FINGERS_FILE = os.path.join(out_dir, "gripper_fingers.json")
            args = types.SimpleNamespace(
                camera=0, width=2592, height=1520, calib=None, port=None, server=server_url, home=opts.get("home", True),
                x=None, y=None, grid=list(opts.get("grid") or [5, 4]), frames=int(opts.get("frames") or 8),
                settle=float(opts.get("settle") or 0.5), overshoot=20, ids=[6, 4], size=22.5, board_ids=[0, 1, 2, 3],
                board_size=41.9, rotation=opts.get("rotation"), touch=list(opts.get("touch") or ["a1", "h8"]),
                no_touch=bool(opts.get("no_touch")), touch_off=bool(opts.get("touch_off")), spm=50.0, ask=True,
                x_line_tol=16, no_window=True, sim=sim, manual_range=False, auto_margin=50.0, no_fence=False,
                fence_id=6, fence_margin=0.0, x_line=[1, 2], no_x_line=bool(opts.get("no_x_line", sim)), x_line_margin=5.0)
            if sim:
                from sim import world as sw
                args.calib = os.path.join(sw.ROOT, twin.world.cfg["camera"]["calib"])
                if not args.no_touch:              # the simulator's perfect operator
                    args.sim_touch = lambda m, sq, rot, state: GC.sim_touch_off(twin.world, twin.sim_g, m, sq, rot, state)
            self.log(f"▶ Gantry calibration ({'simulator' if sim else 'real robot'}): sweep {args.grid[0]} x {args.grid[1]}, "
                     f"{args.frames} frames per point, touch-off {'off' if args.no_touch else ' '.join(args.touch)}")
            res = GC.run(args, cam=cam, link=link)
            if isinstance(res, dict):
                g = res.get("game") or {}
                self.result = {k: g.get(k) for k in ("a1", "h8", "filesAlongY", "spm", "zPick", "fileVec", "rankVec")
                               if k in g}
                for k in ("steps_per_mm", "axis_angle_deg", "backlash", "repeatability"):
                    if k in res:
                        self.result[k] = res[k]
            self.log("✔ Calibration finished")
            self.phase = "done"
        except GC.Abort:
            self.log("■ Calibration stopped")
            self.phase, self.error = "stopped", "stopped"
        except SystemExit as e:
            if str(e).strip().rstrip(".").lower() == "stopped":     # Stop pressed mid-sweep
                self.log("■ Calibration stopped")
                self.phase, self.error = "stopped", "stopped"
            else:
                self.log(f"✖ {e}")
                self.phase, self.error = "failed", str(e)
        except Exception as e:
            import traceback
            traceback.print_exc()
            self.log(f"✖ {type(e).__name__}: {e}")
            self.phase, self.error = "failed", f"{type(e).__name__}: {e}"
        finally:
            for k, v in saved.items():
                setattr(GC, k, v)
            if not had_print:
                GC.__dict__.pop("print", None)
            if not had_input:
                GC.__dict__.pop("input", None)
            GC._LINK[0] = None
            cam.close()
            try:
                link.send("stop\n")
            except Exception:
                pass
            with self.lock:
                self.running, self.keys, self.question, self.finished = False, None, None, time.time()


# ================================================================ ArUco detector

_det = [None]
_intr = {}


def _intrinsics(w, h, calib):
    import aruco_pose as AP
    key = (w, h, calib)
    if key not in _intr:
        _intr[key] = AP.Intrinsics(w, h, calib=calib if calib and os.path.exists(calib) else None)
    return _intr[key]


def _gripper_ids():
    """IDs of the gripper's plates (gripper_body.json + gripper_track.json), or the old two."""
    try:
        from gripper_tracker import Model, load_body, load_track
        ids = tuple(sorted(Model(load_body(), load_track()).role_of))
        return ids or (6, 4)
    except Exception:
        return (6, 4)


def aruco_detect(frame, calib, board_ids=(0, 1, 2, 3), gripper_ids=None, board_size=41.9, gripper_size=22.5):
    """Every 4x4_50 marker in the picture: id, pixel corners, centre, and (with the four mat
    corner markers in view) where it is on the mat and how high above it."""
    if gripper_ids is None:
        gripper_ids = _gripper_ids()
    import aruco_pose as AP
    import gantry_calibrate as GC
    if _det[0] is None:
        _det[0] = GC.make_detector()
    H, W = frame.shape[:2]
    found = GC.detect(_det[0], frame)
    intr = _intrinsics(W, H, calib)
    # the mat's pose from the corner markers (their centres are known in mat mm)
    mat = None
    have = [i for i in board_ids if i in found]
    if len(have) >= 3:
        obj = np.float64([[*GC.BOARD_MARKER_XY[i], 0.0] for i in have])
        img = np.float64([GC.centre(found[i]) for i in have])
        flag = cv2.SOLVEPNP_SQPNP if len(have) >= 3 else cv2.SOLVEPNP_IPPE
        ok, rvec, tvec = cv2.solvePnP(obj, img, intr.K, intr.dist, flags=flag)
        if ok:
            mat = (cv2.Rodrigues(rvec)[0], tvec.ravel())
    out = []
    for mid in sorted(found):
        pts = found[mid]
        c = GC.centre(pts)
        size = gripper_size if mid in gripper_ids else board_size
        d = {"id": int(mid), "role": "corner" if mid in board_ids else "gripper" if mid in gripper_ids else "other",
             "center": [round(float(c[0]), 1), round(float(c[1]), 1)], "corners": np.round(pts, 1).tolist(),
             "side_px": round(float(np.mean([np.linalg.norm(pts[i] - pts[(i + 1) % 4]) for i in range(4)])), 1)}
        try:
            p = AP.marker_pose(pts, size, intr, mat)
        except Exception:
            p = None
        if p:
            d["dist_mm"] = round(p["dist"], 1)
            if mat is not None and p.get("flat"):
                f = p["flat"]
                d["mat_xy"] = [round(float(f["mat_xy"][0]), 1), round(float(f["mat_xy"][1]), 1)]
                d["height_mm"] = round(float(f["height"]), 1)
                d["heading"] = round(float(f["heading"]), 1)
                cell = f["cell"]
                d["cell"] = [int(cell[0]), int(cell[1])]
        out.append(d)
    cam_h = None
    if mat is not None:
        Rm, tm = mat
        cam_h = round(float((Rm.T @ tm)[2]), 1)
    return {"size": [W, H], "markers": out, "mat": mat is not None, "camera_height_mm": cam_h,
            "intrinsics": intr.source, "corners_seen": have}


def aruco_draw(frame, res):
    img = frame.copy()
    k = max(1.0, img.shape[1] / 1000)
    colors = {"corner": (60, 160, 255), "gripper": (80, 200, 120), "other": (200, 120, 255)}
    for m in res["markers"]:
        pts = np.int32(np.round(np.float64(m["corners"])))
        col = colors[m["role"]]
        cv2.polylines(img, [pts], True, col, max(2, int(2 * k)), cv2.LINE_AA)
        cv2.circle(img, tuple(pts[0]), max(3, int(4 * k)), (40, 40, 230), -1, cv2.LINE_AA)
        cx, cy = int(m["center"][0]), int(m["center"][1])
        label = f"#{m['id']}"
        if "height_mm" in m:
            label += f"  {m['height_mm']:.0f}mm"
        cv2.putText(img, label, (cx + int(8 * k), cy - int(8 * k)), cv2.FONT_HERSHEY_SIMPLEX, 0.6 * k, (0, 0, 0), int(4 * k), cv2.LINE_AA)
        cv2.putText(img, label, (cx + int(8 * k), cy - int(8 * k)), cv2.FONT_HERSHEY_SIMPLEX, 0.6 * k, col, max(1, int(1.6 * k)), cv2.LINE_AA)
    return img
