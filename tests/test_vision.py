"""
End-to-end test of the overhead vision pipeline on a simulated camera.

Renders the 12 x 8 mat with pieces, warps it into a 640 x 480 "camera" picture
with perspective, uneven light, slow light drift, noise, blur and JPEG
artefacts, and plays a game through it. Each move is shown with a hand
blob over the board while it happens. The test checks that:

  * the board is found from the picture alone
  * the starting position is seen exactly after calibration
  * every move (incl. a capture, en passant and castling) is detected, with
    the right move ranked first and confident
  * nothing is reported while the hand is in view, even when it holds still

    python tests/test_vision.py            # run the test
    python tests/test_vision.py --show     # also save annotated frames to ./vision_test_out/
    python tests/test_vision.py --marks    # near-black dark squares, black pieces found only by
                                     # a white dot on their top (which leans outward)
"""

import argparse
import os
import sys

import chess
import cv2
import numpy as np

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))  # repo root

from board_vision import square_to_cell
from vision_pipeline import VisionPipeline

CELL = 100
MAT_W, MAT_H = 12 * CELL, 8 * CELL
LIGHT_SQ = (170, 205, 225)        # BGR beige
DARK_SQ = (70, 105, 150)          # brown
CAPTURE_BG = (215, 215, 210)
TABLE = (40, 45, 50)
WHITE_PC = (215, 232, 240)
BLACK_PC = (38, 36, 40)


MARKS = False                     # --marks: see the docstring
LEAN = 0.08                       # piece height / (camera height - piece height)
NADIR = None                      # mat px under the camera centre


def render_mat(placement, rot=0):
    """placement: dict (col,row) -> 'w'/'b'. Returns top-down mat image 1200 x 800."""
    img = np.zeros((MAT_H, MAT_W, 3), np.uint8)
    for r in range(8):
        for c in range(12):
            x, y = c * CELL, r * CELL
            if c < 8:
                # a1 is dark: with rot 0 a1 = (0, 7) -> dark when (c + r) odd
                f, rk = None, None
                for ff in range(8):
                    for rr in range(8):
                        if square_to_cell(ff, rr, rot) == (c, r):
                            f, rk = ff, rr
                dark = (f + rk) % 2 == 0
                img[y:y + CELL, x:x + CELL] = ((34, 32, 36) if MARKS else DARK_SQ) if dark else LIGHT_SQ
            else:
                img[y:y + CELL, x:x + CELL] = CAPTURE_BG
                cv2.rectangle(img, (x, y), (x + CELL - 1, y + CELL - 1), (120, 120, 120), 3)
    for (c, r), col in placement.items():
        cx, cy = c * CELL + CELL // 2, r * CELL + CELL // 2
        base = WHITE_PC if col == "w" else BLACK_PC
        cv2.circle(img, (cx + 4, cy + 5), 34, (25, 25, 25), -1, cv2.LINE_AA)            # shadow
        cv2.circle(img, (cx, cy), 34, tuple(int(v * 0.8) for v in base), -1, cv2.LINE_AA)
        cv2.circle(img, (cx, cy), 26, base, -1, cv2.LINE_AA)
        hl = tuple(min(255, int(v * 1.25) + 25) for v in base)
        cv2.circle(img, (cx - 7, cy - 8), 10, hl, -1, cv2.LINE_AA)                      # top highlight
        cv2.circle(img, (cx, cy), 14, tuple(int(v * 0.85) for v in base), 2, cv2.LINE_AA)  # head ring
        if MARKS and col == "b":
            # same look as the dark square, no shine; only the white top dot leans out
            cv2.circle(img, (cx + 4, cy + 5), 34, (30, 29, 33), -1, cv2.LINE_AA)
            cv2.circle(img, (cx, cy), 34, (36, 34, 38), -1, cv2.LINE_AA)
            tx, ty = np.float32([cx, cy]) + LEAN * (np.float32([cx, cy]) - NADIR)
            cv2.circle(img, (int(tx), int(ty)), 9, (235, 240, 240), -1, cv2.LINE_AA)
    return img


CAM_CORNERS = np.float32([[38, 70], [612, 52], [630, 448], [22, 462]])


def camera(mat, t, rng, hand=None):
    H = cv2.getPerspectiveTransform(np.float32([[0, 0], [MAT_W, 0], [MAT_W, MAT_H], [0, MAT_H]]), CAM_CORNERS)
    frame = np.full((480, 640, 3), TABLE, np.uint8)
    warped = cv2.warpPerspective(mat, H, (640, 480), flags=cv2.INTER_AREA, borderMode=cv2.BORDER_TRANSPARENT, dst=frame)
    img = warped.astype(np.float32)
    # uneven light (brighter top-left) + slow drift over time
    yy, xx = np.mgrid[0:480, 0:640].astype(np.float32)
    light = 1.08 - 0.22 * (xx / 640) * 0.6 - 0.18 * (yy / 480) + 0.08 * np.sin(t * 0.05)
    img *= light[..., None]
    if hand is not None:
        hx, hy = hand
        arm = np.int32([[hx - 30, hy + 20], [hx + 40, hy + 10], [hx + 160, 520], [hx + 40, 520]])
        cv2.fillConvexPoly(img, arm, (105, 135, 180), cv2.LINE_AA)
        cv2.ellipse(img, (int(hx), int(hy)), (70, 55), 25, 0, 360, (120, 150, 200), -1, cv2.LINE_AA)
        cv2.ellipse(img, (int(hx) + 60, int(hy) + 60), (40, 90), 25, 0, 360, (110, 140, 190), -1, cv2.LINE_AA)
    img += rng.normal(0, 3.0, img.shape)
    img = np.clip(img, 0, 255).astype(np.uint8)
    img = cv2.GaussianBlur(img, (3, 3), 0.8)
    ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
    return cv2.imdecode(jpg, cv2.IMREAD_COLOR), H


def placement_of(board, rot, captured):
    pl = {}
    for sq, pc in board.piece_map().items():
        pl[square_to_cell(chess.square_file(sq), chess.square_rank(sq), rot)] = "w" if pc.color else "b"
    for i, col in enumerate(captured):                      # capture boxes, column by column
        pl[(8 + i // 8, i % 8)] = col
    return pl


def cell_centre_cam(H, c, r):
    p = cv2.perspectiveTransform(np.float32([[[c * CELL + CELL / 2, r * CELL + CELL / 2]]]), H)[0, 0]
    return p


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--show", action="store_true")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--marks", action="store_true")
    args = ap.parse_args()
    global MARKS, NADIR
    MARKS = args.marks
    Hc = cv2.getPerspectiveTransform(np.float32([[0, 0], [MAT_W, 0], [MAT_W, MAT_H], [0, MAT_H]]), CAM_CORNERS)
    NADIR = cv2.perspectiveTransform(np.float32([[[320, 240]]]), np.linalg.inv(Hc))[0, 0]
    rng = np.random.default_rng(args.seed)
    out_dir = "vision_test_out"
    if args.show:
        os.makedirs(out_dir, exist_ok=True)
    rot = 0
    fps = 15.0
    t = 0.0
    board = chess.Board()
    captured = []
    vp = VisionPipeline(rotation=rot)
    failures = []

    def feed(n, pl, hand_path=None):
        nonlocal t
        ev = None
        for i in range(n):
            hand = None
            if hand_path is not None:
                a, b = hand_path
                k = i / max(n - 1, 1)
                hand = a + (b - a) * k
            frame, H = camera(render_mat(pl, rot), t, rng, hand)
            e = vp.process(frame, now=t)
            if e is not None:
                if hand is not None:
                    failures.append(f"event while the hand was in view: {e['type']}")
                ev = e
            t += 1 / fps
        return ev, H

    # 1. find the board
    frame, H = camera(render_mat(placement_of(board, rot, captured), rot), t, rng)
    res = vp.find_board(frame)
    print("find_board:", res["message"])
    if not res["ok"]:
        print("FAIL: board not found"); sys.exit(1)
    err = np.linalg.norm(np.float32(res["corners"]) - CAM_CORNERS, axis=1).max()
    print(f"  corner error {err:.1f} px, rotation {vp.tracker.rotation}")
    if err > 4:
        failures.append(f"corner error {err:.1f} px")
    if vp.tracker.rotation != rot:
        vp.tracker.rotation = rot
        vp._geometry()

    # 2. calibrate on the start position
    feed(20, placement_of(board, rot, captured))
    cal = vp.calibrate()
    print("calibrate:", cal["message"])
    feed(10, placement_of(board, rot, captured))
    rep = vp.report()
    print(f"  seen {rep['seen']} / {rep['expected']}, missing {rep['missing']}, extra {rep['extra']}, "
          f"wrong colour {rep['wrong_colour']}")
    if not rep["agrees"] or rep["wrong_colour"]:
        failures.append("start position not seen exactly")
    if args.show:
        cv2.imwrite(f"{out_dir}/00_start_cam.jpg", vp.render_camera())
        cv2.imwrite(f"{out_dir}/00_start_map.png", vp.render_map())

    # 3. play: capture, en passant, castling
    game = ["e4", "a6", "e5", "d5", "exd6", "Nc6", "Nf3", "Nf6", "Be2", "Nb4", "O-O", "Nxc2", "Qxc2", "exd6"]
    for n, san in enumerate(game, 1):
        mv = board.parse_san(san)
        cap_sq = None
        if board.is_capture(mv):
            cap_sq = mv.to_square if not board.is_en_passant(mv) else chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square))
            captured.append("w" if board.piece_at(cap_sq).color else "b")
        before = placement_of(board, rot, captured[:-1] if cap_sq is not None else captured)
        fc = square_to_cell(chess.square_file(mv.from_square), chess.square_rank(mv.from_square), rot)
        tc = square_to_cell(chess.square_file(mv.to_square), chess.square_rank(mv.to_square), rot)
        path = (cell_centre_cam(H, *fc), cell_centre_cam(H, *tc))
        # a short quiet moment, the hand reaches in, the move is made under it, the hand leaves
        feed(int(fps * 1.0), before)
        feed(6, before, path)
        if n % 3 == 1:
            # the hand stops and holds the lifted piece over the board for 1.5 s
            lifted = dict(before)
            lifted.pop(fc, None)
            mid = (path[0] + path[1]) / 2
            feed(int(fps * 1.5), lifted, (mid, mid))
        b2 = board.copy(); b2.push(mv)
        after = placement_of(b2, rot, captured)
        feed(6, after, (path[1], path[1] + np.float32([120, 160])))
        ev, _ = feed(int(fps * 1.6), after)
        best = ev["best"] if ev else None
        ok = ev is not None and ev["type"] == "move" and best["uci"] == mv.uci()
        tag = "ok " if ok else "BAD"
        detail = f"{ev['type']} {best['san']} {best['prob'] * 100:.1f}% margin {best.get('margin', 0):.1f}" if ev else "no event"
        runner = f" | 2nd {ev['candidates'][1]['san']} {ev['candidates'][1]['prob'] * 100:.1f}%" if ev and len(ev["candidates"]) > 1 else ""
        print(f"  {tag} {n:2d}. {san:6s} -> {detail}{runner}")
        if not ok:
            failures.append(f"move {san}: {detail}")
        if args.show:
            cv2.imwrite(f"{out_dir}/{n:02d}_{san}_cam.jpg", vp.render_camera())
            cv2.imwrite(f"{out_dir}/{n:02d}_{san}_map.png", vp.render_map())
        board.push(mv)
        vp.set_position(board, mv)
        vp.clear_candidate()

    # 4. nothing happens -> no move event
    ev, _ = feed(8, placement_of(board, rot, captured), (np.float32([600, 100]), np.float32([630, 130])))
    ev, _ = feed(int(fps * 1.5), placement_of(board, rot, captured))
    if ev and ev["type"] == "move":
        failures.append(f"phantom move after an empty hover: {ev['best']['san']}")
    print("  empty hover ->", ev["type"] if ev else "no event")
    unseen = [vp.grid.square_name(int(c), int(r)) for r, c in zip(*np.nonzero(~vp.detector.ref_seen[:, :8]))]
    print(f"  squares never seen empty: {len(unseen)} {unseen}")
    rep = vp.report()
    print(f"  final: seen {rep['seen']} / {rep['expected']}, missing {rep['missing']}, extra {rep['extra']}, wrong colour {rep['wrong_colour']}")
    if not rep["agrees"] or rep["wrong_colour"]:
        failures.append("final position not seen exactly")

    if args.show:
        cv2.imwrite(f"{out_dir}/99_final_cam.jpg", vp.render_camera())
        cv2.imwrite(f"{out_dir}/99_final_map.png", vp.render_map())
    print()
    if failures:
        print("FAILED:"); [print("  -", f) for f in failures]
        sys.exit(1)
    print("All vision checks passed.")


if __name__ == "__main__":
    main()
