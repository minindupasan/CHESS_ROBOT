"""
Closed-loop board calibration with the camera (vision_correct.GripperVision).

For every square (or a 3 x 3 grid of them) at one working height:
  1. go to where the current calibration puts the square,
  2. measure where the jaws really are and nudge until they sit on the square's centre
     (within tol_mm), averaging several pictures per look,
  3. record the steps where the jaws are centred, refined by the last small residual.
Then:
  - least squares fit of the straight grid: steps = a1 + file * fileVec + rank * rankVec
    (saved to gantry_calibration.json and the Uno, like the old calibration),
  - what the straight grid still misses on each square (belt pitch, a bent rail) goes to
    square_corrections.json, which ArmKinematics adds on top while that grid is in use,
  - a check pass: a few squares revisited open-loop with the new calibration and measured.

The jaws travel at the working height between squares unless `lift` is set, so the board
has to be clear. The camera's scale comes from the marker height taught at that Z
(POST /api/vision/teach at a1 and h8 with the jaws centred by hand): teach it there first
for the best result.
"""
import json
import math
import os
import shutil
import threading
import time

import chess
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CORR_FILE = os.path.join(HERE, "square_corrections.json")
FILES = "abcdefgh"


class Stop(Exception):
    pass


def load_corrections():
    try:
        with open(CORR_FILE) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


class VisionCalibrator:
    def __init__(self, arm, link, vision):
        self.arm, self.link, self.vision = arm, link, vision
        self.lock = threading.Lock()
        self.running, self.phase, self.result, self.error = False, "idle", None, None
        self.lines, self.progress = [], [0, 0]
        self._stop = threading.Event()

    # ---------- control ----------
    def start(self, opts):
        with self.lock:
            if self.running:
                raise RuntimeError("the camera calibration is already running")
            st = self.link.status
            if st is None or st["state"] != "IDLE":
                raise RuntimeError("the robot is not idle")
            if st["homed"] != 7:
                raise RuntimeError("the robot is not homed - press Home all first")
            if self.link.busy_reason:
                raise RuntimeError(f"busy - {self.link.busy_reason}")
            z = int(opts.get("z", st["pos"][2]))
            if not self.vision.trusted_at(z):
                raise RuntimeError(f"the camera has no taught marker height near Z {z}: "
                                   "teach a1 and h8 at this height first (POST /api/vision/teach)")
            self.running, self.phase, self.result, self.error = True, "start", None, None
            self.lines, self._stop = [], threading.Event()
            self.link.busy_reason = "camera calibration"
        threading.Thread(target=self._run, args=(dict(opts), z), daemon=True).start()

    def stop(self):
        self._stop.set()

    def status(self, since=0):
        return {"running": self.running, "phase": self.phase, "progress": self.progress,
                "lines": self.lines[since:], "n": len(self.lines), "result": self.result, "error": self.error}

    def log(self, msg):
        print("[CamCal] " + msg, flush=True)
        self.lines.append(msg)

    def _check(self):
        if self._stop.is_set():
            raise Stop()

    # ---------- the run ----------
    def _run(self, opts, z):
        arm = self.arm
        try:
            tol = float(opts.get("tol_mm", 0.3))
            passes = int(opts.get("passes", 6))
            frames = int(opts.get("frames", 5))
            lift = bool(opts.get("lift", False))
            table = bool(opts.get("table", True))
            which = opts.get("squares", "all")
            z_travel = arm.cal["zTravel"]
            arm.cal = __import__("arm_kinematics").load_calibration()
            arm.use_corrections = False          # measure against the plain grid
            squares = self._squares(which)
            self.progress = [0, len(squares)]
            self.log(f"Camera calibration at Z {z}: {len(squares)} squares, centre within {tol} mm, "
                     f"{frames} pictures per look, {'lifting' if lift else 'staying low'} between squares")
            spm = np.float64(([*(arm.cal.get('spm') or [])][:2] + [50.0, 50.0])[:2])

            rows = []                            # (file, rank, x, y, residual mm, nudges)
            for k, sq in enumerate(squares):
                self._check()
                self.phase = f"square {sq}"
                f, r = FILES.index(sq[0]), int(sq[1]) - 1
                x, y = arm.square_to_steps(sq)
                if lift:
                    arm._move(z=z_travel)
                arm._move(x=x, y=y)
                if lift:
                    arm._move(z=z)
                fx, fy, res, n = self._centre(sq, x, y, z, tol, passes, frames)
                rows.append((f, r, fx, fy, res, n))
                self.progress = [k + 1, len(squares)]
                self.log(f"{sq}: centred at {fx:.1f}, {fy:.1f} steps "
                         f"(model {x}, {y}: off {(fx - x) / spm[0]:+.2f}, {(fy - y) / spm[1]:+.2f} mm) "
                         f"after {n} nudge(s), left {res:.2f} mm")

            # repeatability: back to the first square from the far end
            self._check()
            f0, r0, x0, y0, _, _ = rows[0]
            sq0 = FILES[f0] + str(r0 + 1)
            arm._move(x=int(round(x0)), y=int(round(y0)))
            m = self._look(sq0, z, frames)
            rep = None if m is None else math.hypot(*m)
            if rep is not None:
                self.log(f"repeatability: back on {sq0} the jaws are {rep:.2f} mm from where they were centred")

            # straight-grid fit
            self.phase = "fit"
            A = np.float64([[1, f, r] for f, r, *_ in rows])
            X = np.float64([[x, y] for _, _, x, y, _, _ in rows])
            coef, *_ = np.linalg.lstsq(A, X, rcond=None)
            a1, fv, rv = coef[0], coef[1], coef[2]
            resid = X - A @ coef
            resid_mm = resid / spm
            rms = float(np.sqrt((resid_mm ** 2).sum(1).mean()))
            worst = float(np.sqrt((resid_mm ** 2).sum(1)).max())
            angle = math.degrees(math.acos(abs(fv @ rv) / (np.linalg.norm(fv) * np.linalg.norm(rv))))
            self.log(f"grid fit: a1 {a1.round(1).tolist()}, file {fv.round(2).tolist()}, rank {rv.round(2).tolist()} "
                     f"(file {np.linalg.norm(fv) / 50:.3f} / rank {np.linalg.norm(rv) / 50:.3f} steps per mm, "
                     f"{angle:.2f} deg between them); off the straight grid: RMS {rms:.2f} mm, worst {worst:.2f} mm")
            old = {k: arm.cal.get(k) for k in ("a1", "h8", "fileVec", "rankVec")}
            new = {"a1": [int(round(a1[0])), int(round(a1[1]))],
                   "fileVec": [round(float(fv[0]), 3), round(float(fv[1]), 3)],
                   "rankVec": [round(float(rv[0]), 3), round(float(rv[1]), 3)]}
            new["h8"] = [int(round(new["a1"][i] + 7 * (new["fileVec"][i] + new["rankVec"][i]))) for i in (0, 1)]

            self._check()
            self.phase = "save"
            from arm_kinematics import CAL_FILE, save_calibration
            stamp = time.strftime("%Y%m%d-%H%M%S")
            if os.path.exists(CAL_FILE):
                shutil.copy(CAL_FILE, CAL_FILE.replace(".json", f".before-camcal-{stamp}.json"))
            try:
                cal = save_calibration(new, self.link)
                where = "gantry_calibration.json and the Uno"
            except Exception as e:
                cal = save_calibration(new)
                where = f"gantry_calibration.json only (Uno: {e})"
            arm.cal = __import__("arm_kinematics").load_calibration()
            self.log(f"saved to {where}: a1 {new['a1']}, h8 {new['h8']} (was a1 {old['a1']}, h8 {old['h8']})")

            corr = None
            if table and len(rows) < 64:
                self.log("per-square corrections need all 64 squares: kept the straight grid only")
            if table and len(rows) == 64:
                if os.path.exists(CORR_FILE):
                    shutil.copy(CORR_FILE, CORR_FILE.replace(".json", f".before-camcal-{stamp}.json"))
                dx = [[None] * 8 for _ in range(8)]
                dy = [[None] * 8 for _ in range(8)]
                for (f, r, *_), d in zip(rows, resid):
                    dx[f][r], dy[f][r] = round(float(d[0]), 1), round(float(d[1]), 1)
                corr = {"t": time.time(), "z": z, "grid": {k: new[k] for k in ("a1", "fileVec", "rankVec")},
                        "dx": dx, "dy": dy, "note": "steps to add per square [file][rank] on top of the straight grid"}
                with open(CORR_FILE + ".tmp", "w") as fh:
                    json.dump(corr, fh, indent=1)
                os.replace(CORR_FILE + ".tmp", CORR_FILE)
                self.log(f"per-square corrections saved ({sum(v is not None for c in dx for v in c)} squares)")
            arm.use_corrections = True

            # check pass: open loop with the new calibration
            self.phase = "check"
            checks = [s for s in ("a1", "h1", "a8", "h8", "d4", "e5") if s in squares] or squares[:4]
            errs = {}
            for sq in checks:
                self._check()
                x, y = arm.square_to_steps(sq)
                if lift:
                    arm._move(z=z_travel)
                arm._move(x=x, y=y)
                if lift:
                    arm._move(z=z)
                m = self._look(sq, z, frames)
                if m is not None:
                    errs[sq] = round(math.hypot(*m), 2)
                    self.log(f"check {sq}: open loop {m[0]:+.2f}, {m[1]:+.2f} mm from the centre")
            self.result = {"squares": len(rows), "fit_rms_mm": round(rms, 2), "fit_worst_mm": round(worst, 2),
                           "repeatability_mm": None if rep is None else round(rep, 2), "check_mm": errs,
                           "angle_deg": round(angle, 2), "new": new, "old": old, "table": corr is not None, "z": z}
            self.log("✔ done" + (f": open-loop check worst {max(errs.values()):.2f} mm" if errs else ""))
            self.phase = "done"
        except Stop:
            self.log("■ stopped - nothing saved" if self.phase not in ("check", "done") else "■ stopped")
            self.phase, self.error = "stopped", "stopped"
        except Exception as e:
            import traceback
            traceback.print_exc()
            self.log(f"✖ {type(e).__name__}: {e}")
            self.phase, self.error = "failed", f"{type(e).__name__}: {e}"
        finally:
            arm.use_corrections = True
            self.running = False
            self.link.busy_reason = None

    def _squares(self, which):
        if which == "grid":                      # 3 x 3: corners, edge middles, centre
            fs, rs = (0, 3, 7), (0, 3, 7)
        elif isinstance(which, list):
            return [s.lower() for s in which if chess.parse_square(s.lower()) is not None]
        else:
            fs, rs = range(8), range(8)
        out = []
        for i, r in enumerate(rs):               # serpentine: short hops
            row = [FILES[f] + str(r + 1) for f in fs]
            out += row if i % 2 == 0 else row[::-1]
        return out

    def _look(self, sq, z, frames):
        """(target - jaws) in mat mm, or None when the camera could not see them."""
        time.sleep(0.4)
        r = self.vision.measure(z, n=frames)
        if "error" in r:
            self.log(f"{sq}: camera - {r['error']}")
            return None
        t = self.arm.square_to_mat_mm(sq)
        return np.float64([t[0] - r["mat"][0], t[1] - r["mat"][1]])

    def _centre(self, sq, x, y, z, tol, passes, frames):
        """Nudges until the jaws are centred on sq; returns (x, y) steps of the centre
        (refined by the last residual, so sub-step), the residual mm, and the nudges made."""
        arm = self.arm
        t = arm.square_to_mat_mm(sq)
        e = None
        for n in range(passes + 1):
            self._check()
            e = self._look(sq, z, frames)
            if e is None:
                raise RuntimeError(f"{sq}: the gripper marker is not in view - is something covering it?")
            d = math.hypot(*e)
            if d > 30:
                raise RuntimeError(f"{sq}: the camera puts the jaws {d:.0f} mm away - a misread or a lost "
                                   "position; home and check the taught marker height")
            if d <= tol or n == passes:
                break
            dx, dy = arm._mm_delta_to_steps(t[0], t[1], e[0], e[1])
            x, y = x + dx, y + dy
            arm._move(x=x, y=y)
        dx, dy = self._delta_f(t, e)
        return x + dx, y + dy, math.hypot(*e), n

    def _delta_f(self, t, e):
        """Fractional steps for a small mm offset (the residual left after the last nudge)."""
        a = self.arm
        c, r = t[0] / 50.0 - 0.5, t[1] / 50.0 - 0.5
        f0, r0 = a._file_rank_of_cell(c, r)
        f1, r1 = a._file_rank_of_cell(c + e[0] / 50.0, r + e[1] / 50.0)
        fv, rv = a._vectors()
        df, dr = f1 - f0, r1 - r0
        return df * fv[0] + dr * rv[0], df * fv[1] + dr * rv[1]
