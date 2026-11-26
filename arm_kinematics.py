"""
Gantry Kinematics & Move Planner Module
Translates chess moves (e.g. 'e2 to e4') into waypoints for the 3-axis
Cartesian gantry (X / Y / Z steppers + servo gripper) and runs them on
firmware/chess_robot/chess_robot.ino through gantry.GantryLink.

All coordinates are machine positions in motor steps, measured from the
limit switches after homing. They come from the board calibration in
gantry_calibration.json, which the dashboard's Board calibration card writes
(jog over a1 / h8 / park, press "= here", Save), overridden by the copy stored
on the Uno itself (firmware "cal" command), which gantry_calibrate.py writes.
"""

import json
import math
import os
import time

import chess

import config

CELL_MM = 50.0              # one mat cell (= one chess square)

CAL_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "gantry_calibration.json")

DEFAULT_CALIBRATION = {
    # X / Y run at 50 steps/mm (1/8 microstep, 16-tooth GT2 pulleys): placeholders until
    # gantry_calibrate.py measures the real ones.
    "a1": [2500, 2500],       # centre of a1 (x, y steps), ~50 mm from home
    "h8": [20000, 20000],     # centre of h8, 7 squares (350 mm) further
    "filesAlongY": False,     # True when files a..h run along the Y axis
    "zTravel": 0,             # Z that clears every piece while moving
    "zPick": 0,               # Z to grab a piece (quarter steps, 100/mm; 0 = not set). Only used
                              # without the camera's gripper model: see config.PIECE_GRIP_MM
    "zPlace": None,           # Z to release a piece (None = same as zPick)
    "park": [640, 640],       # where the gripper waits between moves (~13 mm from home)
    "grave0": None,           # centre of capture slot 0 (None = one square past rank 8)
    # Exact square-to-square steps (x, y) along a file (a->b) and along a rank (1->2), from
    # gantry_calibrate.py: they follow the board even when it is turned against the gantry
    # axes. Used only while they agree with a1 / h8 (a1 + 7 file + 7 rank = h8), so after
    # a1 / h8 are changed by hand the plain straight-axis model above takes over again.
    "fileVec": None,
    "rankVec": None,
    "spm": None,              # measured steps/mm [x, y, z] (z may be 0 = not measured)
}

# Board calibration read from the Uno's EEPROM ("cal" command, firmware 1.13+). It sits
# on top of gantry_calibration.json, so the machine carries its own calibration.
UNO_CALIBRATION = {}


def cal_to_uno(cal):
    """Calibration dict -> {uno key: [values]} for 'cal set <key> <values>'."""
    out = {}
    for k, uk in (("a1", "a1"), ("h8", "h8"), ("park", "park"), ("fileVec", "file"),
                  ("rankVec", "rank"), ("spm", "spm")):
        v = cal.get(k)
        if v:
            out[uk] = [float(x) for x in v]
    if cal.get("spm") and len(out["spm"]) == 2:
        out["spm"].append(0.0)
    if "filesAlongY" in cal:
        out["along"] = [1.0 if cal["filesAlongY"] else 0.0]
    for k, uk in (("zTravel", "ztravel"), ("zPick", "zpick")):
        if cal.get(k) is not None:
            out[uk] = [float(cal[k])]
    return out


def cal_from_uno(u):
    """{uno key: [values]} (from GantryLink.read_cal) -> calibration dict entries."""
    cal = {}
    for uk, k in (("a1", "a1"), ("h8", "h8"), ("park", "park")):
        if uk in u:
            cal[k] = [int(round(x)) for x in u[uk]]
    for uk, k in (("file", "fileVec"), ("rank", "rankVec"), ("spm", "spm")):
        if uk in u:
            cal[k] = [round(x, 4) for x in u[uk]]
    if "along" in u:
        cal["filesAlongY"] = u["along"][0] >= 0.5
    for uk, k in (("ztravel", "zTravel"), ("zpick", "zPick")):
        if uk in u:
            cal[k] = int(round(u[uk][0]))
    return cal


def load_calibration():
    cal = dict(DEFAULT_CALIBRATION)
    try:
        with open(CAL_FILE) as f:
            cal.update({k: v for k, v in json.load(f).items() if k in DEFAULT_CALIBRATION})
    except (OSError, ValueError):
        pass
    cal.update(UNO_CALIBRATION)
    return cal


def _take_uno(u):
    UNO_CALIBRATION.clear()
    UNO_CALIBRATION.update(cal_from_uno(u))
    if UNO_CALIBRATION:
        print(f"[ArmKinematics] Using the Uno's calibration: {UNO_CALIBRATION}")
    else:
        print(f"[ArmKinematics] The Uno has no calibration stored; using {os.path.basename(CAL_FILE)}")


def follow_uno_calibration(gantry, ask_after=3.0):
    """Keeps UNO_CALIBRATION in step with every "@CAL" listing the Uno prints (at boot,
    and after anyone sends "cal", e.g. gantry_calibrate.py through the server), and
    asks once if no listing has arrived after `ask_after` seconds."""
    gantry.on_cal = _take_uno
    if gantry.board_cal_seen:
        _take_uno(gantry.board_cal)

    def ask():
        time.sleep(ask_after)
        if not gantry.board_cal_seen:
            try:
                gantry.read_cal()
            except Exception as e:
                print(f"[ArmKinematics] No calibration from the Uno ({e}); using {os.path.basename(CAL_FILE)}")
    import threading
    threading.Thread(target=ask, daemon=True).start()


def save_calibration(new, gantry=None):
    """Saves to gantry_calibration.json and, when `gantry` is given, to the Uno's EEPROM
    (its values then override the file everywhere). Raises GantryError if the Uno write fails."""
    new = {k: v for k, v in new.items() if k in DEFAULT_CALIBRATION}
    cal = load_calibration()
    cal.update(new)
    file_cal = {k: cal[k] for k in DEFAULT_CALIBRATION}
    with open(CAL_FILE, "w") as f:
        json.dump(file_cal, f, indent=2)
    if gantry is not None:
        gantry.write_cal(cal_to_uno(cal))
        UNO_CALIBRATION.update(cal_from_uno(cal_to_uno(cal)))
    else:
        for k in new:                      # a file save must not be hidden by older Uno values
            UNO_CALIBRATION.pop(k, None)
    return load_calibration()


def piece_name(sym):
    """'P' -> 'white pawn', 'n' -> 'black knight', None -> 'piece'."""
    if not sym:
        return "piece"
    p = chess.Piece.from_symbol(sym)
    return ("white " if p.color else "black ") + chess.piece_name(p.piece_type)


class ArmKinematics:
    def __init__(self, gantry=None):
        if gantry is None:
            from gantry import GantryLink
            gantry = GantryLink()
        self.gantry = gantry
        self.cal = load_calibration()
        self.rotation_fn = None     # () -> where a1 sits on the mat (grid_mask rotation); None = the saved one
        self.vision_fn = None       # () -> vision_correct.GripperVision for the camera check, or None (simulator)
        self.vision_log = []        # the latest camera checks (dashboard)
        self.use_corrections = True # add square_corrections.json (camera calibration) to the grid
        self._corr = (None, None)   # (mtime, table)
        self.sim_fn = None          # () -> True while the simulator drives the gantry (no camera height model)

    def rotation(self):
        if self.rotation_fn:
            return self.rotation_fn()
        from grid_mask import load_rotation
        return load_rotation()

    def _file_rank_of_cell(self, col, row):
        """Mat cell (col 0..11, row 0..7, fractions allowed) -> (file, rank) indices, extended
        linearly past the board (so the capture columns 8..11 get file / rank values too)."""
        from board_vision import square_to_cell
        rot = self.rotation()
        o = square_to_cell(0, 0, rot)
        f1, r1 = square_to_cell(1, 0, rot), square_to_cell(0, 1, rot)
        a = [[f1[0] - o[0], r1[0] - o[0]], [f1[1] - o[1], r1[1] - o[1]]]   # (file, rank) -> (col, row)
        det = a[0][0] * a[1][1] - a[0][1] * a[1][0]
        dc, dr = col - o[0], row - o[1]
        return ((a[1][1] * dc - a[0][1] * dr) / det, (a[0][0] * dr - a[1][0] * dc) / det)

    def cell_to_steps(self, col, row):
        """Machine (x, y) steps over the centre of mat cell (col, row) - any of the 12 x 8."""
        f, r = self._file_rank_of_cell(col, row)
        fv, rv = self._vectors()
        ox, oy = self.cal["a1"]
        cx, cy = self._correction(f, r)
        return (round(ox + f * fv[0] + r * rv[0] + cx), round(oy + f * fv[1] + r * rv[1] + cy))

    def steps_to_cell(self, x, y):
        """Inverse of cell_to_steps, fractional: (col, row) of the cell whose centre is at (x, y)."""
        from board_vision import square_to_cell
        fv, rv = self._vectors()
        ox, oy = self.cal["a1"]
        dx, dy = x - ox, y - oy
        det = fv[0] * rv[1] - rv[0] * fv[1]
        f = (dx * rv[1] - rv[0] * dy) / det
        r = (fv[0] * dy - fv[1] * dx) / det
        rot = self.rotation()
        o = square_to_cell(0, 0, rot)
        f1, r1 = square_to_cell(1, 0, rot), square_to_cell(0, 1, rot)
        return (o[0] + f * (f1[0] - o[0]) + r * (r1[0] - o[0]), o[1] + f * (f1[1] - o[1]) + r * (r1[1] - o[1]))

    # ---------- geometry ----------
    def _vectors(self):
        a1, h8 = self.cal["a1"], self.cal["h8"]
        fv, rv = self.cal.get("fileVec"), self.cal.get("rankVec")
        if fv and rv:
            ex = a1[0] + 7 * (fv[0] + rv[0]) - h8[0]
            ey = a1[1] + 7 * (fv[1] + rv[1]) - h8[1]
            if abs(ex) <= 20 and abs(ey) <= 20:          # still matches a1 / h8
                return (float(fv[0]), float(fv[1])), (float(rv[0]), float(rv[1]))
        dx, dy = (h8[0] - a1[0]) / 7.0, (h8[1] - a1[1]) / 7.0
        if self.cal["filesAlongY"]:
            return (0.0, dy), (dx, 0.0)       # file vector, rank vector
        return (dx, 0.0), (0.0, dy)

    def _cell(self, file_idx, rank_idx, origin=None):
        fv, rv = self._vectors()
        ox, oy = origin or self.cal["a1"]
        cx, cy = (0.0, 0.0) if origin else self._correction(file_idx, rank_idx)
        return (round(ox + file_idx * fv[0] + rank_idx * rv[0] + cx),
                round(oy + file_idx * fv[1] + rank_idx * rv[1] + cy))

    def _correction(self, f, r):
        """Steps to add at (file, rank) from the camera calibration's per-square table
        (vision_calibrate.py), bilinear between squares and held at the board's edge.
        Zero when there is no table or it was made for a different grid (a1 / file / rank)."""
        if not self.use_corrections:
            return 0.0, 0.0
        from vision_calibrate import CORR_FILE
        try:
            mt = os.path.getmtime(CORR_FILE)
        except OSError:
            return 0.0, 0.0
        if self._corr[0] != mt:
            try:
                with open(CORR_FILE) as fh:
                    self._corr = (mt, json.load(fh))
            except (OSError, ValueError):
                self._corr = (mt, None)
        t = self._corr[1]
        if not t:
            return 0.0, 0.0
        g = t.get("grid") or {}
        fv, rv = self.cal.get("fileVec") or [0, 0], self.cal.get("rankVec") or [0, 0]
        same = (all(abs(a - b) <= 3 for a, b in zip(g.get("a1") or [1e9, 1e9], self.cal["a1"])) and
                all(abs(a - b) <= 0.05 for a, b in zip(g.get("fileVec") or [1e9, 1e9], fv)) and
                all(abs(a - b) <= 0.05 for a, b in zip(g.get("rankVec") or [1e9, 1e9], rv)))
        if not same:
            return 0.0, 0.0
        f, r = min(7.0, max(0.0, float(f))), min(7.0, max(0.0, float(r)))
        f0, r0 = min(6, int(f)), min(6, int(r))
        u, v = f - f0, r - r0
        out = []
        for key in ("dx", "dy"):
            m = t[key]
            q = [[m[f0][r0], m[f0][r0 + 1]], [m[f0 + 1][r0], m[f0 + 1][r0 + 1]]]
            if any(val is None for row in q for val in row):
                return 0.0, 0.0
            out.append((1 - u) * ((1 - v) * q[0][0] + v * q[0][1]) + u * ((1 - v) * q[1][0] + v * q[1][1]))
        return out[0], out[1]

    def square_to_mat_mm(self, square_name_or_int):
        """Mat (x, y) mm of a square's centre (the camera check's frame: cell (col, row) is centred
        at ((col + .5) * 50, (row + .5) * 50))."""
        from board_vision import square_to_cell
        sq = chess.parse_square(square_name_or_int) if isinstance(square_name_or_int, str) else square_name_or_int
        col, row = square_to_cell(chess.square_file(sq), chess.square_rank(sq), self.rotation())
        return ((col + 0.5) * CELL_MM, (row + 0.5) * CELL_MM)

    def square_to_steps(self, square_name_or_int):
        """Machine (x, y) in steps of a square's centre, e.g. 'e2' or chess.E2."""
        sq = chess.parse_square(square_name_or_int) if isinstance(square_name_or_int, str) else square_name_or_int
        return self._cell(chess.square_file(sq), chess.square_rank(sq))

    def capture_slot_to_steps(self, slot):
        """
        Capture boxes 0..31 sit in the 4 mat columns 8..11 past the board (see grid_mask):
        slot k is in column 8 + k // 8, row k % 8, whichever corner a1 is in.
        """
        slot = max(0, min(31, slot))
        if self.cal["grave0"]:
            return self._cell(slot % 8, slot // 8, origin=self.cal["grave0"])
        return self.cell_to_steps(8 + slot // 8, slot % 8)

    # ---------- heights ----------
    def _track(self):
        """The camera's fitted gripper model (gripper_track.json) when it may set the heights:
        on the real robot, after a successful fit. None in the simulator or without a model."""
        if self.sim_fn and self.sim_fn():
            return None
        try:
            from gripper_tracker import load_track
            t = load_track()
        except Exception:
            return None
        if t.get("h0") is None or not t.get("mm_per_step") or not (t.get("fit") or {}).get("ok"):
            return None
        return t

    @staticmethod
    def _z_at(t, h_mm, closed=False):
        """Z steps that put the (open, or closed) jaw tips h_mm above the mat."""
        h0 = float(t["h0"]) - (float(t.get("closed_extra_mm") or 0.0) if closed else 0.0)
        return int(round((h0 - h_mm) / float(t["mm_per_step"])))

    def heights(self, piece=None):
        """(z_grab, z_release) in Z steps for a piece ('P', 'n', ... or None). Z counts down:
        0 is the top, so a smaller Z is higher. From the camera model and config.PIECE_GRIP_MM
        when there is one, else the calibration's zPick / zPlace."""
        t = self._track()
        if t is not None:
            h = float(getattr(config, "PIECE_GRIP_MM", {}).get((piece or "p").lower(), 22.0))
            floor = self._z_at(t, float(getattr(config, "GRIP_FLOOR_MM", 2.0)), closed=True)
            zg = min(self._z_at(t, h), floor)           # closing on nothing must still clear the mat
            raise_steps = int(round(float(getattr(config, "PLACE_RAISE_MM", 1.0)) / float(t["mm_per_step"])))
            return zg, max(0, zg - raise_steps)
        zg = int(self.cal.get("zPick") or 0)
        zp = self.cal.get("zPlace")
        return zg, int(zp) if zp is not None else zg

    def travel_z(self):
        """Z to travel at: high enough that a held piece clears the tallest piece on the board
        (config.TALLEST_PIECE_MM with the camera model), else the calibration's zTravel."""
        zt = int(self.cal.get("zTravel") or 0)
        t, tall = self._track(), getattr(config, "TALLEST_PIECE_MM", None)
        if t is None or not tall:
            return zt
        hang = max(getattr(config, "PIECE_GRIP_MM", {"p": 22.0}).values())   # a held piece's base sits this far below the open tips
        return max(0, min(zt if zt > 0 else 10 ** 9, self._z_at(t, float(tall) + float(getattr(config, "TRAVEL_MARGIN_MM", 10.0)) + hang)))

    # ---------- planning ----------
    def generate_move_trajectory(self, board, move):
        """
        Plans the full pick-and-place sequence for `move` on `board` (the position
        BEFORE the move): captures go to the next free capture slot first, castling
        also moves the rook, then the gripper parks.

        Returns a list of waypoints:
            {"action": "MOVE", "x": steps, "y": steps, "z": steps, "gripper": "OPEN"|"GRIP", "desc": "...",
             "check": "grab"|"carry"|None, "where": "e2", "mat": (x, y) mm or None}
        The gripper state applies once the gantry reaches the point. "grab": the jaws must not
        shut on nothing after closing there; "carry": they must still hold the piece there.
        """
        self.cal = load_calibration()
        z_travel = self.travel_z()

        waypoints = []

        def pick(x, y, name, piece, mat=None):
            z_grab, _ = self.heights(piece)
            waypoints.append({"action": "MOVE", "x": x, "y": y, "z": z_travel, "gripper": "OPEN", "desc": f"Hover above {name}",
                              "mat": mat, "where": name})
            waypoints.append({"action": "MOVE", "x": x, "y": y, "z": z_grab, "gripper": "GRIP",
                              "desc": f"Lower and GRIP the {piece_name(piece)} at {name}", "mat": mat, "where": name, "check": "grab"})
            waypoints.append({"action": "MOVE", "x": x, "y": y, "z": z_travel, "gripper": "GRIP", "desc": "Lift piece to safe travel height",
                              "where": name})

        def place(x, y, name, piece, mat=None):
            _, z_release = self.heights(piece)
            waypoints.append({"action": "MOVE", "x": x, "y": y, "z": z_travel, "gripper": "GRIP", "desc": f"Transit above {name}",
                              "mat": mat, "where": name, "check": "carry"})
            waypoints.append({"action": "MOVE", "x": x, "y": y, "z": z_release, "gripper": "OPEN",
                              "desc": f"Place and RELEASE the {piece_name(piece)} at {name}", "mat": mat, "where": name})
            waypoints.append({"action": "MOVE", "x": x, "y": y, "z": z_travel, "gripper": "OPEN", "desc": "Clear piece", "where": name})

        def sym(sq):
            p = board.piece_at(sq)
            return p.symbol() if p else None

        from_sq, to_sq = move.from_square, move.to_square
        from_name, to_name = chess.square_name(from_sq), chess.square_name(to_sq)
        print(f"\n[ArmKinematics] Planning move: {from_name} -> {to_name}")

        # STEP 1: captured piece -> next free capture slot
        if board.is_capture(move):
            if board.is_en_passant(move):
                cap_sq = chess.square(chess.square_file(to_sq), chess.square_rank(from_sq))
            else:
                cap_sq = to_sq
            slot = 32 - len(board.piece_map())   # pieces already off the board
            pick(*self.square_to_steps(cap_sq), chess.square_name(cap_sq), sym(cap_sq), self.square_to_mat_mm(cap_sq))
            place(*self.capture_slot_to_steps(slot), f"capture slot {slot}", sym(cap_sq))

        # STEP 2 + 3: the moving piece
        pick(*self.square_to_steps(from_sq), from_name, sym(from_sq), self.square_to_mat_mm(from_sq))
        place(*self.square_to_steps(to_sq), to_name, sym(from_sq), self.square_to_mat_mm(to_sq))
        if move.promotion:
            waypoints[-1]["desc"] += f" (promotion: swap it for a {chess.piece_name(move.promotion)} by hand)"

        # STEP 4: castling also moves the rook
        if board.is_castling(move):
            rook_from, rook_to = {
                chess.G1: (chess.H1, chess.F1), chess.C1: (chess.A1, chess.D1),
                chess.G8: (chess.H8, chess.F8), chess.C8: (chess.A8, chess.D8),
            }[to_sq]
            pick(*self.square_to_steps(rook_from), chess.square_name(rook_from), sym(rook_from), self.square_to_mat_mm(rook_from))
            place(*self.square_to_steps(rook_to), chess.square_name(rook_to), sym(rook_from), self.square_to_mat_mm(rook_to))

        # STEP 5: park
        px, py = self.cal["park"]
        waypoints.append({"action": "MOVE", "x": px, "y": py, "z": z_travel, "gripper": "OPEN", "desc": "Return to park position"})
        return waypoints

    # ---------- execution ----------
    def execute_waypoints(self, waypoints, on_step=None):
        """
        Runs the waypoints on the gantry, one command at a time. Z moves on its own:
        lifting happens before the XY move, lowering after it, so the gripper never
        drags across the pieces. Raises gantry.GantryError if the robot is not homed,
        rejects a command, alarms, or is stopped part-way.
        """
        from gantry import GantryError

        g = self.gantry
        g.wait_idle(timeout=30)
        st = g.status
        if st is None or st["homed"] != 7:
            raise GantryError("robot is not homed - press Home all on the dashboard first")

        for pt in waypoints:
            if pt.get("check") == "grab" and pt["z"] <= 0:
                raise GantryError("no grabbing height: run the camera calibration (gripper model) "
                                  "or set Z pick in the board calibration")
        settle = float(getattr(config, "GRIP_SETTLE_S", 0.4))
        z_up = min(p["z"] for p in waypoints)        # the highest Z of the plan = travel height
        grip = None
        waypoints = [dict(p) for p in waypoints]
        for i, pt in enumerate(waypoints):
            if on_step:
                on_step(i, pt)
            print(f"  [{i + 1}/{len(waypoints)}] {pt['desc']} -> x {pt['x']} y {pt['y']} z {pt['z']} {pt['gripper']}")
            z_now = (g.status or {}).get("pos", [0, 0, 0])[2]
            lifting = pt["z"] <= z_now                # Z counts down: smaller = higher; go up before moving across
            if lifting:
                self._move(z=pt["z"])
            self._move(x=pt["x"], y=pt["y"])
            if not lifting:
                self._move(z=pt["z"])
            if pt.get("mat"):                         # camera check: hovering, and again once lowered
                ox, oy = pt["x"], pt["y"]
                nx, ny = self.vision_fix(ox, oy, pt["mat"], pt["z"], pt["desc"])
                for q in waypoints[i:]:              # the lower / lift above the same square follow the nudge
                    if (q["x"], q["y"]) != (ox, oy):
                        break
                    q["x"], q["y"] = nx, ny
            if pt.get("check") == "carry" and self.jaws_shut():
                raise GantryError(f"the piece fell out of the jaws on the way to {pt.get('where', 'its square')} - "
                                  f"put it on its square by hand and press Done")
            if pt["gripper"] != grip:
                g.grip("close" if pt["gripper"] == "GRIP" else "open")
                time.sleep(settle)   # let the jaws settle before checking / lifting
                grip = pt["gripper"]
                if pt.get("check") == "grab":
                    self._grab_or_retry(pt, z_up, settle)

    def jaws_shut(self):
        """True when the jaws have closed on nothing (the gripper's closed switch), False when
        they are held open by a piece or open, None when the firmware does not report it."""
        self.gantry.wait_idle(timeout=10)                   # also asks for a fresh status line
        sw = (self.gantry.status or {}).get("grip_sw")
        return None if sw is None else bool(sw & 2)

    def _grab_or_retry(self, pt, z_up, settle):
        """After closing at a grab point: if the jaws shut on nothing, open, rise, let the camera
        re-centre, and try again (config.GRIP_RETRIES times). Raises GantryError if every try
        missed, leaving the gripper open at the travel height."""
        from gantry import GantryError

        g, where = self.gantry, pt.get("where", "the square")
        tries = 1 + max(0, int(getattr(config, "GRIP_RETRIES", 1)))
        for n in range(1, tries + 1):
            if not self.jaws_shut():
                if n > 1:
                    print(f"  [grab] caught the piece at {where} on try {n}")
                return
            print(f"  [grab] the jaws closed on nothing at {where} (try {n}/{tries})")
            g.grip("open")
            time.sleep(settle)
            self._move(z=z_up)
            if n == tries:
                break
            if pt.get("mat"):
                pt["x"], pt["y"] = self.vision_fix(pt["x"], pt["y"], pt["mat"], z_up, f"retry grab at {where}")
                self._move(x=pt["x"], y=pt["y"])
            self._move(z=pt["z"])
            g.grip("close")
            time.sleep(settle)
        raise GantryError(f"no piece caught at {where}: the jaws closed on nothing {tries} times. "
                          f"Check the piece is centred on its square (or the grab height), then Resume")

    def vision_fix(self, x, y, target_mm, z, what=""):
        """With the gantry stopped at (x, y) steps over a square whose centre is target_mm on the
        mat: the camera measures where the jaws really are and the gantry is nudged by the
        difference (config.VISION_PASSES times at most). Returns the (x, y) steps it ends at.
        Nothing moves when the camera is off, the marker is hidden, the height is not taught
        at this Z (logged only), or the error is implausibly large."""
        vis = self.vision_fn() if self.vision_fn else None
        if vis is None or not getattr(config, "VISION_CORRECT", False):
            return x, y
        lo, hi = getattr(config, "VISION_MIN_MM", 0.5), getattr(config, "VISION_MAX_MM", 25.0)
        tx, ty = float(target_mm[0]), float(target_mm[1])
        for n in range(max(1, int(getattr(config, "VISION_PASSES", 4)))):
            time.sleep(getattr(config, "VISION_SETTLE_S", 0.3))
            try:
                r = vis.measure(z)
            except Exception as e:
                r = {"error": f"{type(e).__name__}: {e}"}
            entry = {"what": what, "pass": n + 1, "steps": [x, y], "target": [tx, ty], "t": time.time()}
            if "error" in r:
                entry["result"] = "skipped: " + r["error"]
                self._vlog(entry)
                break
            ex, ey = tx - r["mat"][0], ty - r["mat"][1]
            d = math.hypot(ex, ey)
            entry.update(seen=r["mat"], err_mm=[round(ex, 2), round(ey, 2)], dist_mm=round(d, 2))
            if not r["trusted"]:
                entry["result"] = "measured only: the camera's gripper model is not calibrated at this Z"
                self._vlog(entry)
                break
            if d < lo:
                entry["result"] = "on target"
                self._vlog(entry)
                break
            if d > hi:
                entry["result"] = f"not moved: {d:.1f} mm is more than VISION_MAX_MM ({hi})"
                self._vlog(entry)
                break
            nx, ny = self._mm_delta_to_steps(tx, ty, ex, ey)
            nx, ny = x + nx, y + ny
            entry["result"] = f"nudged to {nx}, {ny}"
            self._vlog(entry)
            self._move(x=nx, y=ny)
            x, y = nx, ny
        return x, y

    def _mm_delta_to_steps(self, tx, ty, ex, ey):
        """Steps that move the jaws by (ex, ey) mm on the mat near (tx, ty), from the calibration."""
        c, r = tx / CELL_MM - 0.5, ty / CELL_MM - 0.5
        f0, r0 = self._file_rank_of_cell(c, r)
        f1, r1 = self._file_rank_of_cell(c + ex / CELL_MM, r + ey / CELL_MM)
        fv, rv = self._vectors()
        df, dr = f1 - f0, r1 - r0
        return int(round(df * fv[0] + dr * rv[0])), int(round(df * fv[1] + dr * rv[1]))

    def _vlog(self, entry):
        print(f"  [camera] {entry.get('what', '')} pass {entry['pass']}: "
              + (f"error {entry['err_mm']} mm - " if "err_mm" in entry else "") + entry["result"])
        self.vision_log = (self.vision_log + [entry])[-20:]

    def _approach(self, x, y, pos):
        """The point to stop at first so X / Y arrive at (x, y) travelling towards larger
        step counts, or None when the move already does (see config.BACKLASH_APPROACH_MM).
        An axis that does not move keeps the side it last arrived from."""
        mm = getattr(config, "BACKLASH_APPROACH_MM", 0) or 0
        if mm <= 0 or pos is None:
            return None
        spm = (self.cal.get("spm") or [])[:2]
        spm = [float(v) if v else 50.0 for v in (list(spm) + [50.0, 50.0])[:2]]
        pre, need = [], False
        for w, p, k in ((x, pos[0], spm[0]), (y, pos[1], spm[1])):
            if w is None or w == p:
                pre.append(None)
                continue
            d = int(round(mm * k))
            if w > p and w - p >= d:          # already coming up from far enough below
                pre.append(None)
                continue
            pre.append(max(0, w - d))
            need = True
        return pre if need else None

    def _move(self, x=None, y=None, z=None):
        from gantry import GantryError

        want = [x, y, z]
        st = self.gantry.status
        if st and all(w is None or w == p for w, p in zip(want, st["pos"])):
            return
        if z is None and (x is not None or y is not None):
            pre = self._approach(x, y, st and st["pos"])
            if pre:
                self.gantry.move(x=pre[0], y=pre[1])
        self.gantry.move(x=x, y=y, z=z)
        pos = self.gantry.status["pos"]
        for axis, w, p in zip("XYZ", want, pos):
            if w is not None and w != p:
                raise GantryError(f"{axis} stopped at {p} instead of {w} (stopped, or outside max travel)")
