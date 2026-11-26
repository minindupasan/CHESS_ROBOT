"""
Configuration settings for Chessboard Computer Vision & Gantry Robot Controller
Designed for Raspberry Pi 4 Model B (Headless Server)
"""

import os
import shutil

# ==================== CAMERA CONFIGURATION ====================
CAMERA_INDEX = 0             # 0 for default USB camera, or path to test image/video
CAMERA_WIDTH = 1280
CAMERA_HEIGHT = 720
WARPED_BOARD_SIZE = 800      # Rectified board size in pixels (each square is 100x100)

# ==================== GANTRY (Arduino Uno + CNC Shield V3) ====================
# The robot is a 3-axis Cartesian gantry running firmware/chess_robot/chess_robot.ino.
# Board geometry (a1 / h8 / park / Z heights, in motor steps) is NOT set here:
# calibrate it from the dashboard's Board calibration card, which saves
# gantry_calibration.json (see arm_kinematics.py for the defaults).

# Serial port for the Arduino Uno (auto-detected if None):
#   Raspberry Pi: /dev/ttyACM0 or /dev/ttyUSB0    macOS: /dev/cu.usbserial-* or /dev/cu.usbmodem*
# With no board found, game_server.py runs a built-in simulator instead.
SERIAL_PORT = None
SERIAL_BAUDRATE = 115200     # must match the firmware

# ==================== STOCKFISH ENGINE CONFIG ====================
def _find_stockfish():
    # PATH first, then the usual install spots (a server started from an IDE often has no /opt/homebrew/bin on PATH)
    for p in (shutil.which("stockfish"), "/opt/homebrew/bin/stockfish", "/usr/local/bin/stockfish",
              "/usr/games/stockfish", "/usr/bin/stockfish"):
        if p and __import__("os").path.exists(p):
            return p
    return "/usr/games/stockfish"


STOCKFISH_PATH = _find_stockfish()   # apt / brew install stockfish
ENGINE_SKILL_LEVEL = 10      # 0 (easy) to 20 (grandmaster)
ENGINE_THINK_TIME = 1.0      # Seconds to think per move

# ==================== WEB DASHBOARD CONFIG ====================
WEB_PORT = 5000


# ==================== GAME FLOW ====================
# True: nobody touches the pieces - the player taps a move on screen and the robot
# picks and places it, then plays its own reply. False: the player moves on the mat
# and the camera works out which move it was.
ROBOT_MOVES_PLAYER = True

# Backlash: every X / Y stop finishes with the gantry travelling towards larger step
# counts, coming in from this far below the target (mm). The belts' slack then sits
# the same way on every square, so a1 / h8 from the touch-off hold everywhere.
# 0 = go straight there. Keep it larger than the measured backlash (X ~1.9, Y ~1.0 mm).
BACKLASH_APPROACH_MM = 3.0

# Camera closed loop (arm_kinematics.vision_fix): the steps only get the gripper close (belts
# skip and stretch, the lead screw slips). At every stop over a square or capture slot - hovering,
# and again once lowered to grab / release - the camera finds the gripper markers, works out
# where the jaws really are and nudges the gantry until they are on the target. The slip it
# finds is carried to the next stop as its first guess (cleared when the gantry homes). The mat's
# pose is measured again from the grid by itself when the camera has been knocked. With the
# markers hidden it falls back to the steps and says so in the camera log.
VISION_CORRECT = True
VISION_PASSES = 6            # measure-and-nudge rounds at most
VISION_MIN_MM = 0.5          # closer than this counts as on target
VISION_MAX_MM = 40.0         # a bigger error is not trusted (marker misread): no nudge
VISION_SETTLE_S = 0.3        # wait after stopping before the camera looks
VISION_Z = True              # lowered: also set the height the markers measure (lead screw slip)
VISION_Z_MIN_MM = 1.0        # height errors smaller than this are left alone
VISION_Z_MAX_MM = 8.0        # bigger ones are not trusted (logged only)

# Picking pieces (arm_kinematics.py). A Z pick taught by hand (admin page, board calibration:
# lower onto the smallest piece, "= here") is used for every piece. Without one, heights are
# mm above the mat and become Z steps through the camera's gripper model (gripper_track.json).
# PIECE_GRIP_MM: height of the OPEN jaw tips when they close on a piece of that type. Closing
# swings the tips ~20 mm lower (closed_extra_mm), so a grab is never set lower than
# GRIP_FLOOR_MM for the closed tips: jaws closing on nothing then still clear the mat.
PIECE_GRIP_MM = {"p": 22.0, "n": 22.0, "b": 22.0, "r": 22.0, "q": 22.0, "k": 22.0}
GRIP_FLOOR_MM = 2.0          # closed tips never below this (same as the firmware's zclosed guard)
PLACE_RAISE_MM = 0.0         # release this much higher than the grab (0: put down at the same Z it was picked at)
# Travel height: None = the calibration's zTravel (0 = all the way up, slow but always clear).
# Set it to the tallest piece's height (mm) to travel just high enough: the held piece's
# base then clears it by TRAVEL_MARGIN_MM.
TALLEST_PIECE_MM = None
TRAVEL_MARGIN_MM = 10.0
# The jaw offset (where the jaws really centre vs the board calibration) is part of the board
# calibration now: "jawOffset" in gantry_calibration.json, set on the admin page.
# Finding the piece before a grab (piece_locator.py): base diameter of each piece type (mm).
# Measure your set; the locator's along-the-smear position is off by half any error here.
PIECE_BASE_MM = {"p": 28.0, "n": 30.0, "b": 30.0, "r": 30.0, "q": 33.0, "k": 33.0}
PIECE_LOCATE = True          # aim the jaws at the piece the camera sees, not the square's centre
GRIP_CLOSE_DEG = 30        # servo angle that holds a piece (open is 180); None = the Uno's "close"
GRIP_SETTLE_S = 0.4          # after closing / opening, before checking the jaw switches or lifting
GRIP_RETRIES = 1             # extra tries when the jaws close on nothing
# 3D view (twin.py): on the real robot the model's gripper follows the camera (ArUco markers:
# x, y and the jaw height), the steps only carry it between camera looks. False = steps only.
TWIN_CAMERA_SYNC = True
# Live pieces (game_server.py): on the real robot the camera scans the whole mat ~1.5 times a
# second; the 3D view draws only the pieces it sees, typed and checked against the game's FEN.
LIVE_PIECES = False          # off: the 3D view draws the game's FEN (the camera still finds each piece before a grab)
FUSE_MATCH_MM = 35.0         # a seen piece this close to a game piece's square is that piece (types come from the game)
LIVE_HITS = 2                # a piece shows after this many looks in a row ...
LIVE_MISSES = 3              # ... and goes after this many misses in a row (no flicker)
LIVE_SMOOTH = 0.4            # position smoothing per look (1 = no smoothing)
LIVE_MIN_COVER = None        # share of a square's base area that must differ (None = piece_locator's 0.12)
Z_SETTLE_S = 0.25            # lowered: Z is read back twice this far apart; both must be on target
GRAB_CONFIRM = 2             # the camera must see the jaws on target this many times in a row before closing
