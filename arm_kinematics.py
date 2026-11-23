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
import os
import time

import chess

import config

CAL_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "gantry_calibration.json")

DEFAULT_CALIBRATION = {
    # X / Y run at 6.25 steps/mm (full steps, 16-tooth GT2 pulleys): placeholders until
    # gantry_calibrate.py measures the real ones.
    "a1": [313, 313],         # centre of a1 (x, y steps), ~50 mm from home
    "h8": [2500, 2500],       # centre of h8, 7 squares (350 mm) further
    "filesAlongY": False,     # True when files a..h run along the Y axis
    "zTravel": 0,             # Z that clears every piece while moving
    "zPick": 8000,            # Z to grab a piece
    "zPlace": None,           # Z to release a piece (None = same as zPick)
    "park": [80, 80],         # where the gripper waits between moves (~13 mm from home)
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


class ArmKinematics:
    def __init__(self, gantry=None):
        if gantry is None:
            from gantry import GantryLink
            gantry = GantryLink()
        self.gantry = gantry
        self.cal = load_calibration()
        self.rotation_fn = None     # () -> where a1 sits on the mat (grid_mask rotation); None = the saved one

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
        return (round(ox + f * fv[0] + r * rv[0]), round(oy + f * fv[1] + r * rv[1]))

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
        return (round(ox + file_idx * fv[0] + rank_idx * rv[0]),
                round(oy + file_idx * fv[1] + rank_idx * rv[1]))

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

    # ---------- planning ----------
    def generate_move_trajectory(self, board, move):
        """
        Plans the full pick-and-place sequence for `move` on `board` (the position
        BEFORE the move): captures go to the next free capture slot first, castling
        also moves the rook, then the gripper parks.

        Returns a list of waypoints:
            {"action": "MOVE", "x": steps, "y": steps, "z": steps, "gripper": "OPEN"|"GRIP", "desc": "..."}
        The gripper state applies once the gantry reaches the point.
        """
        self.cal = load_calibration()
        z_travel = self.cal["zTravel"]
        z_pick = self.cal["zPick"]
        z_place = self.cal["zPlace"] if self.cal["zPlace"] is not None else z_pick

        waypoints = []

        def pick(x, y, name):
            waypoints.append({"action": "MOVE", "x": x, "y": y, "z": z_travel, "gripper": "OPEN", "desc": f"Hover above {name}"})
            waypoints.append({"action": "MOVE", "x": x, "y": y, "z": z_pick, "gripper": "GRIP", "desc": f"Lower and GRIP piece at {name}"})
            waypoints.append({"action": "MOVE", "x": x, "y": y, "z": z_travel, "gripper": "GRIP", "desc": "Lift piece to safe travel height"})

        def place(x, y, name):
            waypoints.append({"action": "MOVE", "x": x, "y": y, "z": z_travel, "gripper": "GRIP", "desc": f"Transit above {name}"})
            waypoints.append({"action": "MOVE", "x": x, "y": y, "z": z_place, "gripper": "OPEN", "desc": f"Place and RELEASE piece at {name}"})
            waypoints.append({"action": "MOVE", "x": x, "y": y, "z": z_travel, "gripper": "OPEN", "desc": "Clear piece"})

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
            pick(*self.square_to_steps(cap_sq), chess.square_name(cap_sq))
            place(*self.capture_slot_to_steps(slot), f"capture slot {slot}")

        # STEP 2 + 3: the moving piece
        pick(*self.square_to_steps(from_sq), from_name)
        place(*self.square_to_steps(to_sq), to_name)
        if move.promotion:
            waypoints[-1]["desc"] += f" (promotion: swap it for a {chess.piece_name(move.promotion)} by hand)"

        # STEP 4: castling also moves the rook
        if board.is_castling(move):
            rook_from, rook_to = {
                chess.G1: (chess.H1, chess.F1), chess.C1: (chess.A1, chess.D1),
                chess.G8: (chess.H8, chess.F8), chess.C8: (chess.A8, chess.D8),
            }[to_sq]
            pick(*self.square_to_steps(rook_from), f"rook on {chess.square_name(rook_from)}")
            place(*self.square_to_steps(rook_to), chess.square_name(rook_to))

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

        z_travel = self.cal["zTravel"]
        grip = None
        for i, pt in enumerate(waypoints):
            if on_step:
                on_step(i, pt)
            print(f"  [{i + 1}/{len(waypoints)}] {pt['desc']} -> x {pt['x']} y {pt['y']} z {pt['z']} {pt['gripper']}")
            lifting = pt["z"] == z_travel
            if lifting:
                self._move(z=pt["z"])
            self._move(x=pt["x"], y=pt["y"])
            if not lifting:
                self._move(z=pt["z"])
            if pt["gripper"] != grip:
                g.grip("close" if pt["gripper"] == "GRIP" else "open")
                time.sleep(0.25)   # let the jaws settle before lifting
                grip = pt["gripper"]

    def _move(self, x=None, y=None, z=None):
        from gantry import GantryError

        want = [x, y, z]
        st = self.gantry.status
        if st and all(w is None or w == p for w, p in zip(want, st["pos"])):
            return
        self.gantry.move(x=x, y=y, z=z)
        pos = self.gantry.status["pos"]
        for axis, w, p in zip("XYZ", want, pos):
            if w is not None and w != p:
                raise GantryError(f"{axis} stopped at {p} instead of {w} (stopped, or outside max travel)")
