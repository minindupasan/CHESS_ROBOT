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
has to be clear. Where the camera puts the jaws comes from the gripper model
(gripper_tracker.GripperTracker); calibrate that first.

Mode "model" (opts {"mode": "model", "z_low": steps}) is that model's sweep instead: a few
squares, several Z levels each, the camera logging every gripper marker it sees, then
GripperTracker.fit().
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
CLOSED_MARGIN_MM = 2.0     # closed-jaw guard: closed tips kept this far above the mat
SWEEP_Z_LOW = 13600       # lowest Z of the model sweep and the height the board is calibrated at (steps);
                          # = the Uno's Z travel (soft limit): 3450 full steps, set 2026-11-25 after the bottom
                          # switch tripped at 3474, x4 since Z went to quarter steps (100 steps/mm) the same day


class Stop(Exception):
    pass


class NotSeen(Exception):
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
            mode = opts.get("mode")
            model = mode in ("model", "auto")
            if st is None:
                raise RuntimeError("no status from the robot")
            # the sweep homes all axes itself first (clears an alarm, e.g. a tripped Z switch)
            if model:
                if st["state"] not in ("IDLE", "ALARM"):
                    raise RuntimeError("the robot is moving - wait for it to stop")
            elif st["state"] != "IDLE":
                raise RuntimeError("the robot is not idle")
            elif st["homed"] != 7:
                raise RuntimeError("the robot is not homed - press Home all first")
            if self.link.busy_reason:
                raise RuntimeError(f"busy - {self.link.busy_reason}")
            z = int(opts.get("z", st["pos"][2]))
            if model:
                z_top = int(self.arm.cal.get("zTravel") or 0)
                z_low = SWEEP_Z_LOW
                try:
                    if int(opts.get("levels", 4)) < 2:
                        raise ValueError
                except (TypeError, ValueError):
                    raise RuntimeError("heights must be 2 or more: the parallax between heights is what "
                                       "pins the jaw height (there is no touch step)")
                if z_low <= z_top + 800:
                    raise RuntimeError(f"z_low ({z_low}) must be well below the travel height (Z {z_top})")
                # only a model that fitted knows where the mat is; a rejected fit's height guess
                # (e.g. from one height) can be tens of mm off and must not block the sweep
                zf = getattr(self.vision, "z_for_height", None)
                fit = ((self.vision.status() if hasattr(self.vision, "status") else {}) or {}).get("fit") or {}
                if fit.get("ok") and zf is not None and zf(5.0) is not None and z_low > zf(5.0):
                    raise RuntimeError(f"Z {z_low} would put the jaw tips within 5 mm of the mat "
                                       f"(they touch near Z {zf(0.0)})")
            elif not self.vision.trusted_at(z):
                raise RuntimeError(f"the camera's gripper model is not calibrated near Z {z}: run the "
                                   "camera calibration (model sweep) first")
            self.running, self.phase, self.result, self.error = True, "start", None, None
            self.lines, self._stop = [], threading.Event()
            self.link.busy_reason = "camera model sweep" if mode == "model" else "camera calibration"
        run = {"model": self._run_model, "auto": self._run_auto}.get(mode, self._run)
        threading.Thread(target=run, args=(dict(opts), z), daemon=True).start()

    def stop(self):
        self._stop.set()

    def status(self, since=0):
        return {"running": self.running, "phase": self.phase, "progress": self.progress,
                "lines": self.lines[since:], "n": len(self.lines), "result": self.result, "error": self.error}

    def log(self, msg):
        print("[CamCal] " + msg, flush=True)
        self.lines.append(msg)

    def _set_closed_guard(self, margin_mm=CLOSED_MARGIN_MM):
        """Tell the Uno how low Z may go with the jaws shut on nothing (firmware 1.19+: it holds Z
        there while the gripper's closed switch is pressed): closed tips margin_mm above the mat."""
        zf = getattr(self.vision, "z_for_height", None)
        z = zf(margin_mm, closed=True) if zf else None
        if z is None or z <= 0:
            return
        try:
            self.link.cmd(f"set g zclosed {int(z)}")
            self.link.cmd("save")
            self.log(f"closed-jaw guard: with the jaws shut, Z stays at or above {int(z)} "
                     f"(closed tips {margin_mm:g} mm above the mat)")
        except Exception as e:            # older firmware: no guard
            self.log(f"closed-jaw guard not set ({e}): flash firmware 1.19 or newer")

    def _home(self):
        """Home all axes (Z first) so the sweep starts from a fresh reference: a Z that lost
        steps would send the jaws lower than planned. Logs each axis' switch drift."""
        st = self.link.status or {}
        self.phase = "homing"
        self.log("homing all axes (Z first)" + (" - clears the alarm" if st.get("state") == "ALARM" else ""))

        def axis(text):                      # "Z ok 12" / "Z ok -"
            p = text.split()
            drift = p[2] if len(p) > 2 else "-"
            self.log(f"   {p[0]} homed" + ("" if drift == "-" else f", switch drift {drift} steps"))
        self.link.home_all(on_line=axis)
        if self._stop.is_set():
            raise Stop()

    def _open_jaws(self):
        """Open the jaws before going low: they clear the mat at SWEEP_Z_LOW when open, but
        closed jaws reach 20 mm lower and touch the mat ABOVE it (near Z 3300-3380; Z counts
        down), so closed jaws at SWEEP_Z_LOW would press into the mat."""
        self.log("opening the jaws (closed ones would hit the mat at the lowest Z)")
        self.link.grip("open")
        time.sleep(0.5)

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
            self._open_jaws()
            self.progress = [0, len(squares)]
            self.log(f"Camera calibration at Z {z}: {len(squares)} squares, centre within {tol} mm, "
                     f"{frames} pictures per look, {'lifting' if lift else 'staying low'} between squares")
            spm = np.float64(([*(arm.cal.get('spm') or [])][:2] + [50.0, 50.0])[:2])

            rows, skipped = [], []               # (file, rank, x, y, residual mm, nudges); squares not seen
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
                try:
                    fx, fy, res, n = self._centre(sq, x, y, z, tol, passes, frames)
                except NotSeen as e:            # skip it: the grid fit has the other squares
                    skipped.append(sq)
                    self.log(f"{sq}: skipped - {e}")
                    if len(skipped) > max(2, len(squares) // 10):
                        raise RuntimeError(f"the camera lost the gripper on {len(skipped)} squares "
                                           f"({', '.join(skipped)}) - is something covering the markers?")
                    continue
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

    def _run_auto(self, opts, z_unused):
        """The whole camera calibration, no hand steps: the model sweep, then (if the model
        fitted) the board calibration at SWEEP_Z_LOW, where the sweep ends."""
        if not self._run_model(opts, None, chained=True):
            self.running = False
            self.link.busy_reason = None
            return
        if not self.vision.trusted_at(SWEEP_Z_LOW):
            self.log(f"✖ the gripper model is not trusted at Z {SWEEP_Z_LOW}: board not calibrated")
            self.phase, self.error = "failed", "gripper model not trusted at the calibration height"
            self.running = False
            self.link.busy_reason = None
            return
        self.log(f"▶ board calibration at Z {SWEEP_Z_LOW}")
        self._run(opts, SWEEP_Z_LOW)

    def _run_model(self, opts, z_unused, chained=False):
        """The model sweep: a few squares at several Z levels, logging what the camera sees of
        the gripper (no nudging), then the fit of the gripper model (GripperTracker.fit).

        Height by height: Z moves once per level and the gripper crosses between the squares at
        that Z (no pieces on the board, so nothing to lift over); the square order snakes so the
        next level starts where the last one ended. It ends at the lowest Z (SWEEP_Z_LOW).
        Returns True when the model fitted."""
        arm = self.arm
        ok = False
        try:
            sites = [s.lower() for s in (opts.get("squares") if isinstance(opts.get("squares"), list) else None)
                     or ["a1", "h1", "h8", "a8", "d4", "e5"] if chess.parse_square(s.lower()) is not None]
            z_top = int(arm.cal.get("zTravel") or 0)
            z_low = SWEEP_Z_LOW
            levels = max(1, int(opts.get("levels", 4)))
            frames = int(opts.get("frames", 5))
            # levels spread from the travel height down to z_low; one level = z_low only
            zs = [z_low] if levels == 1 else sorted({int(round(z_top + (z_low - z_top) * i / (levels - 1)))
                                                     for i in range(levels)})
            self._home()
            if opts.get("forget"):
                self.vision.forget()
                self.log("older pictures forgotten (new gripper)")
            self._open_jaws()
            self.progress = [0, len(sites) * len(zs)]
            self.log(f"Model sweep: {len(sites)} squares ({', '.join(sites)}) at Z {zs}, {frames} pictures each, "
                     "one height at a time without lifting between squares. The board must be clear.")
            if len(zs) == 1:
                self.log("one height only: the jaw height is not pinned by parallax - use 2 or more heights")
            n, seen = 0, {}
            for li, z in enumerate(zs):
                self._check()
                self.phase = f"Z {z}"
                arm._move(z=z)                   # straight up/down, wherever the last level ended
                for sq in (sites if li % 2 == 0 else sites[::-1]):
                    self._check()
                    self.phase = f"{sq} Z {z}"
                    x, y = arm.square_to_steps(sq)
                    arm._move(x=x, y=y)          # across at this Z
                    time.sleep(0.5)
                    r = self.vision.measure(z, n=frames, log="sweep", site=sq)
                    for i in r.get("seen_ids") or []:
                        seen[i] = seen.get(i, 0) + 1
                    if "mat" in r:
                        self.log(f"{sq} Z {z}: markers {', '.join(r['markers'])}, jaws seen at "
                                 f"{r['mat'][0]:.1f}, {r['mat'][1]:.1f} mm (model so far)")
                    else:
                        self.log(f"{sq} Z {z}: {r['error']}")
                    n += 1
                    self.progress = [n, len(sites) * len(zs)]
            self._check()
            self.phase = "fit"
            self.log("IDs seen on the gripper: " + (", ".join(f"{i} ({c}x)" for i, c in sorted(seen.items())) or "none"))
            f = self.vision.fit()
            if f.get("n_obs"):
                self.log(f"fit: {f['n_obs']} pictures at {f['n_sites']} places, marker centres off the model by "
                         f"{f['rms_px']} px RMS {f['rms_px_by_marker']}, {f['multi_marker_pictures']} pictures "
                         f"with 2+ markers; tilt {f['tilt_deg']} deg; jaw tips at Z 0: {f['h0_mm']} mm "
                         f"(+-{f['h0_std_mm']}), {1 / f['mm_per_step']:.2f} Z steps per mm")
            if f.get("learned_ids"):
                self.log(f"learned marker IDs: {f['learned_ids']}")
            if f.get("plate_offset"):
                self.log(f"markers found away from their CAD plates (mm x, y, h): {f['plate_offset']}")
            ok = bool(f.get("ok"))
            if ok:
                self.log("✔ the camera's gripper model is ready")
                self._set_closed_guard()
            else:
                self.log("✖ model not ready: " + f.get("why", "the model is not usable yet"))
                self.phase, self.error = "failed", f.get("why", "the gripper model did not fit")
            self.result = {"mode": "model", "fit": f, "z_levels": zs, "squares": sites}
            if ok and not chained:
                self.phase = "done"
        except Stop:
            self.log("■ stopped")
            self.phase, self.error = "stopped", "stopped"
        except Exception as e:
            import traceback
            traceback.print_exc()
            self.log(f"✖ {type(e).__name__}: {e}")
            self.phase, self.error = "failed", f"{type(e).__name__}: {e}"
        finally:
            if not chained:
                self.running = False
                self.link.busy_reason = None
        return ok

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
        for tries in range(3):                   # a frame can miss them (blur, glare): look again
            r = self.vision.measure(z, n=frames)
            if "error" not in r:
                break
            time.sleep(0.5)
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
                raise NotSeen(f"{sq}: no gripper marker in view")
            d = math.hypot(*e)
            if d > 30:
                raise RuntimeError(f"{sq}: the camera puts the jaws {d:.0f} mm away - a misread or a lost "
                                   "position; home and check the camera's gripper model")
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
