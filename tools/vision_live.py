"""
Live test of the overhead-camera vision, on its own (no game server, no robot).

Shows two windows:
  Chess vision - camera   the camera picture with the grid, pieces, moves, status
  Chess vision - board    a clean top-down map of what the camera sees

You play both sides by hand; the tool keeps its own game and follows it.

    python tools/vision_live.py                    # first camera
    python tools/vision_live.py --camera 1         # another camera
    python tools/vision_live.py --file game.avi    # replay a recording
    python tools/vision_live.py --record game.avi  # also save the raw camera video (for tuning offline)
    python tools/vision_live.py --auto             # play detected moves without pressing space

Steps
  1. Point the camera at the mat (whole mat in view), press  f  (find board).
     The a1 label must be on White's left corner; if not, press  x  (flip).
  2. Set up the starting position, keep hands away, press  c  (calibrate).
  3. Play a move and take your hand away. After ~1 s the move is shown
     as a dashed cyan arrow. Press  space  to accept it (or use --auto / a).

Keys
  f find board      x flip sides (a1 corner)     c calibrate on the current position
  space accept move a toggle auto-accept        u undo last move     r restart game
  s save snapshot   q / Esc quit
"""

import argparse
import os
import time

import chess
import cv2
import numpy as np

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))  # repo root

from vision_pipeline import VisionPipeline

WIN_CAM, WIN_MAP = "Chess vision - camera", "Chess vision - board"


def open_source(args):
    if args.file:
        cap = cv2.VideoCapture(args.file)
        still = cv2.imread(args.file) if not cap.isOpened() or cap.get(cv2.CAP_PROP_FRAME_COUNT) <= 1 else None
        return cap, still
    cap = cv2.VideoCapture(args.camera)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    if not cap.isOpened():
        raise SystemExit(f"Can't open camera {args.camera}. Try --camera 1, or check the camera permission "
                         "for your terminal (System Settings > Privacy & Security > Camera).")
    return cap, None


def describe(ev):
    best = ev["best"]
    lines = [f"[{ev['type']}] best {best['san']} {best['prob'] * 100:.1f}%"
             + (f" (margin {best['margin']:.1f})" if "margin" in best else "")]
    lines.append("    candidates: " + ", ".join(f"{c['san']} {c['prob'] * 100:.1f}%" for c in ev["candidates"][:5]))
    if best["unexplained"]:
        lines.append(f"    squares the move doesn't explain: {best['unexplained']}")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--file", help="video or picture instead of a camera")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--rotation", type=int, default=0, help="a1 corner: 0 bottom-left, 1 top-left, 2 top-right, 3 bottom-right")
    ap.add_argument("--auto", action="store_true", help="play confidently detected moves without pressing space")
    ap.add_argument("--record", help="save the raw camera video to this file (.avi)")
    ap.add_argument("--fps", type=float, default=15, help="frame rate of --file videos (their clock)")
    ap.add_argument("--fast", action="store_true", help="play --file videos as fast as possible")
    args = ap.parse_args()

    cap, still = open_source(args)
    vp = VisionPipeline(rotation=args.rotation)
    board = chess.Board()
    vp.set_position(board)
    auto = args.auto
    pending = None                      # last confident or uncertain move event, waiting for space
    writer = None
    snap_dir = "vision_snapshots"
    cv2.namedWindow(WIN_CAM, cv2.WINDOW_NORMAL)
    cv2.namedWindow(WIN_MAP, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WIN_CAM, 960, 720)
    print(__doc__.split("Keys")[0].split("Steps")[1].rstrip())
    print("Keys: f find  x flip  c calibrate  space accept  a auto  u undo  r restart  s snapshot  q quit\n")

    def play(move):
        nonlocal pending
        san = board.san(move)
        board.push(move)
        vp.set_position(board, move)
        vp.clear_candidate()
        pending = None
        print(f"  played {len(board.move_stack)}. {san}    FEN {board.fen()}")
        if board.is_game_over():
            print("  game over:", board.result())

    idx = 0
    while True:
        t0 = time.time()
        if still is not None:
            frame = still.copy()
        else:
            ok, frame = cap.read()
            if not ok:
                if args.file:
                    print("End of the video.")
                    cv2.waitKey(0)
                    break
                time.sleep(0.05)
                continue
        if args.record:
            if writer is None:
                writer = cv2.VideoWriter(args.record, cv2.VideoWriter_fourcc(*"MJPG"), 15,
                                         (frame.shape[1], frame.shape[0]))
            writer.write(frame)

        # videos run on their own clock, so timing (settling ~1 s) is right at any playback speed
        ev = vp.process(frame, now=idx / args.fps if args.file else None)
        idx += 1
        if ev is not None:
            print(describe(ev))
            if ev["type"] in ("move", "uncertain"):
                pending = ev
                if auto and ev["type"] == "move":
                    play(chess.Move.from_uci(ev["best"]["uci"]))
            elif ev["type"] == "mismatch":
                names = [vp.grid.square_name(c, r) for c, r in ev["best"]["unexplained"]]
                print(f"    the board doesn't match the game: check {names}")

        cam = vp.render_camera()
        if cam is not None:
            hint = f"{'AUTO' if auto else 'space = accept'}   moves {len(board.move_stack)}   {'White' if board.turn else 'Black'} to move"
            strip = np.full((44, cam.shape[1], 3), (28, 26, 24), np.uint8)       # own strip under the picture
            cv2.putText(strip, hint, (14, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (220, 220, 220), 1, cv2.LINE_AA)
            cam = np.vstack([cam, strip])
            cv2.imshow(WIN_CAM, cam)
        m = vp.render_map()
        if m is not None:
            cv2.imshow(WIN_MAP, m)

        wait = max(1, int(1000 / args.fps - (time.time() - t0) * 1000)) if args.file and not args.fast else 1
        key = cv2.waitKey(wait) & 0xFF
        if key in (ord("q"), 27):
            break
        elif key == ord("f"):
            res = vp.find_board()
            print("find board:", res["message"], f"(a1 corner {vp.tracker.rotation})" if res["ok"] else "")
        elif key == ord("x"):
            vp.flip()
            print("flipped: a1 corner is now", {0: "bottom-left", 1: "top-left", 2: "top-right", 3: "bottom-right"}[vp.tracker.rotation],
                  "- press c to calibrate again")
        elif key == ord("c"):
            try:
                vp.set_position(board)
                res = vp.calibrate()
                print("calibrate:", res["message"])
                r = vp.report()
                print(f"    seen {r['seen']} / {r['expected']}, missing {r['missing']}, extra {r['extra']}")
                os.makedirs(snap_dir, exist_ok=True)              # keep the picture for tuning
                path = f"{snap_dir}/{time.strftime('%Y%m%d-%H%M%S')}_calib_raw.jpg"
                cv2.imwrite(path, frame)
                print("    saved", path)
            except (RuntimeError, ValueError) as e:
                print("calibrate failed:", e)
        elif key == ord(" "):
            if pending and pending["best"]["uci"]:
                play(chess.Move.from_uci(pending["best"]["uci"]))
            else:
                print("  no detected move to accept")
        elif key == ord("a"):
            auto = not auto
            print("auto-accept", "on" if auto else "off")
        elif key == ord("u"):
            if board.move_stack:
                mv = board.pop()
                vp.set_position(board)
                vp.last_move = None
                print("  undid", mv.uci())
        elif key == ord("r"):
            board.reset()
            vp.set_position(board)
            vp.last_move = None
            pending = None
            print("  new game: set up the start position (press c if the light changed)")
        elif key == ord("s"):
            os.makedirs(snap_dir, exist_ok=True)
            stamp = time.strftime("%Y%m%d-%H%M%S")
            cv2.imwrite(f"{snap_dir}/{stamp}_raw.jpg", frame)
            if cam is not None:
                cv2.imwrite(f"{snap_dir}/{stamp}_camera.jpg", cam)
            if m is not None:
                cv2.imwrite(f"{snap_dir}/{stamp}_board.png", m)
            print(f"  saved {snap_dir}/{stamp}_*")

    if writer is not None:
        writer.release()
        print("recording saved:", args.record)
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
