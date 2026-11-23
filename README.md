# ♟️ Autonomous Chess Robot (CHESS_ROBOT)

[![Python 3.10+](https://img.shields.io/badge/Python-3.10%2B-blue.svg)](https://www.python.org/)
[![OpenCV](https://img.shields.io/badge/OpenCV-4.6%2B-green.svg)](https://opencv.org/)
[![Stockfish](https://img.shields.io/badge/Stockfish-16%2B-orange.svg)](https://stockfishchess.org/)
[![Platform](https://img.shields.io/badge/Platform-Raspberry%20Pi%204%20%7C%20Arduino%20Uno-red.svg)](https://www.raspberrypi.com/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)

An end-to-end autonomous robotic chess system combining **Computer Vision**, **Stockfish AI**, and a **3-axis Cartesian gantry** (3 × NEMA17 steppers + servo gripper). An overhead USB camera watches an extended chess mat and detects human moves with per-square image differencing. `python-chess` validates the moves and Stockfish picks the counter-move. The gantry then picks and places the pieces, captures included.

The camera is optional: with `--no-camera` you type the moves you play into the dashboard.

---

## 📸 System Overview

```
                          ┌──────────────────────────┐
                          │ Overhead USB Camera (opt)│
                          └─────────────┬────────────┘
                                        │ (Video Stream /dev/video0)
                                        ▼
┌───────────────────────────────────────────────────────────────────────────┐
│                  Raspberry Pi 4 – game_server.py (port 8080)              │
│                                                                           │
│   ┌────────────────────┐   ┌─────────────────────┐   ┌────────────────┐   │
│   │ Perspective Warp   │──▶│ Piece Tracker       │──▶│ python-chess   │   │
│   │ (12x8 Mat Rectify) │   │ (Gaussian Diff)     │   │ Move Validator │   │
│   └────────────────────┘   └─────────────────────┘   └───────┬────────┘   │
│                                                              ▼            │
│   ┌────────────────────┐   ┌─────────────────────┐   ┌────────────────┐   │
│   │ Dashboard          │◀─▶│ Gantry move planner │◀──│ Stockfish AI   │   │
│   │ dashboard/index    │   │ arm_kinematics.py   │   └────────────────┘   │
│   └─────────┬──────────┘   └──────────┬──────────┘                        │
│             │  /api/serial/*          │                                   │
│             └────────────▶ gantry.py (owns the serial port) ◀────────────┘
└───────────────────────────────────────┼───────────────────────────────────┘
                                        │ USB Serial, 115200 baud, @-protocol
                                        ▼
                          ┌──────────────────────────┐
                          │ Arduino Uno + CNC Shield │
                          │ firmware/chess_robot.ino │
                          │ X/Y/Z steppers + gripper │
                          └──────────────────────────┘
```

The server is the only program that talks to the Arduino. The dashboard (manual
jog, tests, calibration and the game itself) reaches the robot through the
server, so you can watch and drive the robot from any phone or laptop on the
Wi-Fi.

---

## 📐 Physical Board Dimensions & Layout

The system is calibrated for a **$61\text{ cm} \times 40\text{ cm}$ ($610\text{ mm} \times 400\text{ mm}$)** mat consisting of a **$12 \times 8$ grid**:

* **Playable Chessboard ($8 \times 8$):** Columns $0 \dots 7$ ($40\text{ cm} \times 40\text{ cm}$), each square is exactly **$50\text{ mm} \times 50\text{ mm}$**.
* **Capture slots ($4 \times 8 = 32$ boxes):** Columns $8 \dots 11$ ($21\text{ cm} \times 40\text{ cm}$) hold the captured pieces. The robot fills them in order: slot $k$ = 32 − pieces still on the board.
* **Orientation:**
  * **White (Human):** Starts on the **LEFT** (columns 0 & 1 $\rightarrow$ Ranks 1 & 2).
  * **Black (Robot):** Starts on the **RIGHT** (columns 6 & 7 $\rightarrow$ Ranks 7 & 8).
  * **Files $a \dots h$:** Run vertically from top (File $a$) to bottom (File $h$).

```
            Row 0 (File a) ────▶ [ a1 ][ a2 ][ a3 ][ a4 ][ a5 ][ a6 ][ a7 ][ a8 ]  [ 0 ][ 8 ][16][24]
            Row 1 (File b) ────▶ [ b1 ][ b2 ][ b3 ][ b4 ][ b5 ][ b6 ][ b7 ][ b8 ]  [ 1 ][ 9 ][17][25]
            Row 2 (File c) ────▶ [ c1 ][ c2 ][ c3 ][ c4 ][ c5 ][ c6 ][ c7 ][ c8 ]  [ 2 ][10 ][18][26]
            Row 3 (File d) ────▶ [ d1 ][ d2 ][ d3 ][ d4 ][ d5 ][ d6 ][ d7 ][ d8 ]  [ 3 ][11 ][19][27]
            Row 4 (File e) ────▶ [ e1 ][ e2 ][ e3 ][ e4 ][ e5 ][ e6 ][ e7 ][ e8 ]  [ 4 ][12 ][20][28]
            Row 5 (File f) ────▶ [ f1 ][ f2 ][ f3 ][ f4 ][ f5 ][ f6 ][ f7 ][ f8 ]  [ 5 ][13 ][21][29]
            Row 6 (File g) ────▶ [ g1 ][ g2 ][ g3 ][ g4 ][ g5 ][ g6 ][ g7 ][ g8 ]  [ 6 ][14 ][22][30]
            Row 7 (File h) ────▶ [ h1 ][ h2 ][ h3 ][ h4 ][ h5 ][ h6 ][ h7 ][ h8 ]  [ 7 ][15 ][23][31]
                                 ▲                        ▲                         ▲
                                 │                        │                         │
                               Rank 1                   Rank 8                   32 capture
                            (White Side)             (Black Side)                  slots
```

The gantry does not need to know these millimetres: it works in motor steps from
the calibration you capture on the dashboard (see [Board calibration](#-board-calibration)).

---

## 🧰 Hardware Requirements

1. **Raspberry Pi 4 Model B** (2GB / 4GB / 8GB) running Ubuntu 24.04 or Raspberry Pi OS.
2. **Arduino Uno R3 + CNC Shield V3** with 4 × A4988 drivers, connected to the Pi by USB.
3. **3-axis Cartesian gantry:** 4 × NEMA17 steppers (two on X, one on Y, Z lead screw), limit switches at both ends of X and Y, and at the home end of Z.
4. **Servo gripper** (SG90 / MG996R / MG995) on the shield's CoolEn pin, with optional open and closed switches. Power the servo from its own 5–6 V supply (≥ 2 A for an MG995), with its GND joined to the shield's GND.
5. **12–24 V supply** for the steppers, and a separate **5–6 V supply** for the servo (do not power it from the Uno's 5 V pin).
6. **Standard USB UVC Webcam** (640x480 / 1280x720) mounted directly above the mat – optional.
7. **$61 \times 40\text{ cm}$ Chess Mat** & standard chess pieces.

### Wiring (CNC Shield V3)

| Function | Shield header | Uno pin |
|---|---|---|
| X axis, motor 1 | **X** socket | STEP D2, DIR D5 |
| X axis, motor 2 (mirrored) | **Y** socket | STEP D3, DIR D6 |
| Y axis | **Z** socket | STEP D4, DIR D7 |
| Z axis | **A** socket (jumpers A.STP → D12, A.DIR → D13) | STEP D12, DIR D13 |
| Driver enable (LOW = on) | EN | D8 |
| X limit switch, motor 1 side | X- | D9 |
| X limit switch, motor 2 side | Y- | D10 |
| X far-end switch, motor 1 side | X+ | D9 (shared with X-) |
| X far-end switch, motor 2 side | Y+ | D10 (shared with Y-) |
| Y limit switch, home (−) end | Z- | D11 |
| Y far-end (+) switch | Z+ | D11 (shared with Z-) |
| Z limit switch, home (−) end | Abort | A0 |
| Z far-end (+) switch (optional) | Hold | A1 |
| Gripper servo signal | **CoolEn** | **A3** |
| Gripper open switch (optional) | Resume | A2 |
| Gripper closed switch (optional) | SDA | A4 |

* **Limit switches:** wire between the signal pin and GND. They read as normally-open by default. Normally-closed switches are safer (a broken wire reads as "pressed"); tick *Normally-closed* in Motor settings for those.
* **Servo:** join the servo supply's GND to the Uno GND. To use another pin, change `SERVO_PIN` in the sketch.
* **Two X switches per end:** at either end of X, in homing and in normal moves alike, each X motor stops on its own switch and the other keeps going until its switch closes too, which squares the gantry. If one switch is still open after the other motor has run 1600 steps alone (`X_SQUARE_MAX`), X stops (homing fails, or ALARM) instead of twisting the frame. Outside homing, once both switches at an end are pressed every axis stops (ALARM). The X card shows `LIMIT 1` / `LIMIT 2` for the pressed switch.
* **Gripper switches:** normally-open, COM to GND. When the servo is opening and the open switch closes, or closing and the closed switch closes, the firmware stops the servo at that angle so it doesn't stall against the jaws. Moving away from a pressed switch is always allowed. The status line reports them as a 16th field (open = 1, closed = 2).
* **Far-end switches:** the Z switches are on two separate pins (Abort = − end, Hold = + end), so the firmware always knows which one is pressed. For X and Y, the shield wires each + header to the same pin as its − header, so the X+, Y+ and Z+ header switches need no extra pins. The firmware works out which end a switch is at from the direction the axis was moving when it closed, then only blocks motion *into* that switch, so you can always jog away. Because those switches share a pin they must be normally-open (wired in parallel). The axis card shows `LIMIT −`, `LIMIT +`, or (X and Y) `LIMIT ?` when a switch is pressed while the axis is standing still and not homed (the end can't be known then).
* **Dual X motors:** both get the same step pulse in one port write, so they never drift apart. The Y-socket motor turns the opposite way (`X2_MIRRORED` in the sketch) because the two motors face each other. If they fight each other, set it to `false` or flip that motor's connector.
* **Microstepping jumpers:** with all three fitted, the drivers run at 1/16 step. Set the A4988 current with the trim pot before running fast.

---

## 🚀 Quick Start & Installation

### 1. Clone the Repository
```bash
git clone https://github.com/blackprince2002/CHESS_ROBOT.git
cd CHESS_ROBOT
```

### 2. Raspberry Pi Setup (Headless or Desktop)

Run these commands on the Raspberry Pi:

```bash
# Update system
sudo apt update && sudo apt upgrade -y

# Install required system packages and Stockfish
sudo apt install -y python3-pip python3-opencv python3-numpy stockfish v4l-utils git

# Install Python libraries
pip3 install python-chess pyserial --break-system-packages

# Webcam and serial-port permissions (log out and back in afterwards)
sudo usermod -a -G video,dialout $USER
```

On a Mac: `brew install stockfish` and `pip3 install -r requirements.txt`.
Without Stockfish the robot still plays, but it just picks the first legal move.

### 3. Flash the Arduino Firmware

With Arduino IDE: open `firmware/chess_robot/chess_robot.ino`, install the **Servo** library from the Library Manager if it's missing, choose Board "Arduino Uno", then Upload.

With arduino-cli:

```bash
arduino-cli lib install Servo
arduino-cli compile --fqbn arduino:avr:uno firmware/chess_robot
arduino-cli upload -p /dev/ttyUSB0 --fqbn arduino:avr:uno firmware/chess_robot
```

(The port is `/dev/ttyUSB0` or `/dev/ttyACM0` on the Pi, `/dev/cu.usbserial-*` or `/dev/cu.usbmodem*` on a Mac.)

Close the Arduino Serial Monitor afterwards: only one program can hold the port, and the game server needs it.

---

## 🎮 Running the Game Server

On the Raspberry Pi, launch the game server:

```bash
cd CHESS_ROBOT
python3 game_server.py
```

| Option | Meaning |
|---|---|
| `--port 8080` | Web port (default 8080) |
| `--serial /dev/ttyUSB0` | Arduino serial port (default: auto-detect) |
| `--sim` | No Arduino: use the built-in robot simulator |
| `--camera N` | Camera index (default: the first one that works) |
| `--no-camera` | No camera: you type the moves you play |
| `--camera-file F` | Replay a picture or video instead of a camera (testing) |

Try everything without any hardware:

```bash
python3 game_server.py --sim --no-camera
```

Or run in background with persistent logging:
```bash
nohup python3 -u game_server.py > server.log 2>&1 &
```

Now open any web browser on your PC, tablet, or phone on the same Wi-Fi:

👉 **`http://<RASPBERRY_PI_IP>:8080`**  *(e.g., `http://192.168.8.189:8080`)*

The dashboard connects to the robot through the server by itself. (You can also
open `dashboard/index.html` straight from disk in Chrome or Edge to drive the
Arduino over Web Serial, with no server and no game; this is handy for
bench-testing the mechanics.)

---

## 🖥️ Dashboard

| Panel | What it does |
|---|---|
| Axis cards | Live position (mm or steps), target, speed, limit LED, homed badge, homing drift. Hold-to-jog, single steps, go-to, home, zero. |
| Limit switches | Top view of the frame with all 7 switches where they sit. A pressed switch lights amber, the one that caused a limit alarm pulses red. The list gives each switch's header and pin, ticks it off once seen pressed (handy for checking wiring by hand), and logs the last few presses. |
| Workspace | Top view of the board with the live pieces (from the game's FEN), capture slots, last move, trail, target and gripper. Click a square to move there. The Z gauge sits beside it. |
| **Game** | Phase, whose turn, status, robot progress bar. Capture baseline (or Start game) / I moved / Resume robot / Done by hand / New game. Detected candidate moves, a box to type a move, move list, the robot's step-by-step plan, FEN, and the camera view with grid-corner adjustment. |
| Gripper | Slider, Open/Close, Release. Calibrate the open and close angles and the speed. |
| Chess | Go to a square, park, and board calibration (saved on the server). |
| Tests | Lost-step check, max-speed finder, ping-pong burn-in, square tour, gripper cycle, slow single-step "coil" check. |
| Charts | Position and speed of X/Y/Z over the last 20 s. |
| Console | Raw serial with history (status lines hidden by default). |
| Motor settings | Speed, accel, homing, travel, direction invert, switch type. Write, then **Save to EEPROM**. |

Keyboard (hold a key to jog, release to stop):

| Keys | Action |
|---|---|
| `A` / `D` (or ← / →) | Jog X − / + |
| `S` / `W` (or ↓ / ↑) | Jog Y − / + |
| `Q` / `E` (or PgDn / PgUp) | Jog Z − / + |
| Hold `Shift` while jogging | Full speed |
| `1` … `9`, `0` | Jog speed 10 % … 90 %, 100 % |
| `G` | Toggle the gripper (`O` open, `C` close) |
| Space | Stop |
| **Esc** | **E-stop** |

Keys are ignored while you type in a text box, and Cmd/Ctrl shortcuts (copy, reload) pass through untouched.

While the robot is playing a move, manual controls are locked and the banner
shows the step it is on. **Stop** and **E-stop** always work.

---

## 🔧 First-time Setup (do it in this order)

1. **Steps/mm** (Motor settings, dashboard only): use `200 × 16 ÷ mm-per-rev`. A GT2 belt with a 20T pulley gives **80**. A T8 lead screw (8 mm/rev) gives **400**. These are the defaults (X/Y 80, Z 400), so change them if your mechanics differ.
2. **Direction:** jog each axis with `+`. If it moves the wrong way, tick *Invert*, then **Write**.
3. **Switch side:** set "Limit switch is at" to the low (−) or high (+) end for each axis. Press a switch by hand and check the LIMIT LED lights.
4. **Home all.** Z homes first so the gripper clears the pieces, then X and Y together.
5. **Travel:** jog each axis to its far end, press **= current pos** in the *Max travel* row, then **Write**. This turns on soft limits.
6. **Speed:** run **Max speed finder** on each axis, then set *Max speed* to about 70 % of the result.
7. **Save to EEPROM.**
8. **Board calibration** (next section).
9. Test with **Square tour**, then start a game.

### 📏 Board calibration

In the **Chess** card, jog the gripper and press **= here** for each point:

| Point | Where |
|---|---|
| a1 / h8 | Centre of the a1 and h8 squares |
| Z travel | A height that clears every piece |
| Z pick | Height at which the gripper grabs a piece |
| Z place | Height at which it releases one (empty = same as Z pick) |
| Park | Where the gripper waits between moves, off the board |
| Capture slot 0 | Centre of the first capture box (empty = the column just past rank 8) |

Tick *Files (a–h) run along Y* when files a…h run along the Y axis. On this mat the files run
top to bottom, so it depends on how your gantry is mounted. The calibration is saved
on the server in `gantry_calibration.json`, and the robot uses it for every move.

### 🎯 Camera: board detection and piece tracking

Start the server with your USB camera (on a Mac, `--camera 0` or `--camera 1`; the other one is
usually the built-in FaceTime camera). Mount it straight above the mat so the whole 12 × 8 grid is
in the picture, then open **Camera, board & pieces** in the Game card:

1. **Find board** finds the board's dark squares, fits the grid through them (pieces on the board
   are fine), finds the capture area by the plain paper beside the board, and lines the green grid
   overlay up with the mat. It says so when part of the mat is out of view.
2. **a1** goes on a dark corner automatically. If White sits on the other side, press **Flip sides**.
3. **Piece tracking** learns what empty squares look like when you press **Capture baseline**
   (or **Calibrate pieces**) with the pieces where the game expects them. From then on the piece map
   shows every square with a piece on it, and marks in red a piece that is missing or one the game
   doesn't expect. The same marks are drawn on the camera overlay.

If the overlay is still a little off, nudge each corner with the arrows (1, 2, 5 or 20 px steps).
The corners and the a1 corner are saved to `grid_corners.json`. Re-run **Find board** whenever the
camera moves. `python3 board_vision.py picture.jpg` runs the board finder on a saved picture, and
`--camera-file picture.jpg` makes the server replay a picture instead of a camera.

### 🏷️ ArUco markers (gripper tracking)

`aruco_tracker.py` finds ArUco markers and reports their ID, centre, rotation and size. With
`--board` it also tells you which square or capture slot each marker is over, and where it is in
millimetres from the mat's corner. That uses the corners saved by **Find board**, or `--find-board`
finds the board itself.

```bash
python3 tools/aruco_tracker.py --board                  # live window, camera 0, DICT_4X4_50
python3 tools/aruco_tracker.py --camera 1 --ids 0 1     # only markers 0 and 1
python3 tools/aruco_tracker.py --file frame.jpg --any-dict   # which dictionary is this marker from?
python3 tools/aruco_tracker.py --no-window --json       # headless (e.g. on the Pi over SSH), one JSON line per frame
```

In the window: **q** quits, **s** saves a snapshot, **b** finds the board again.

- **Size:** the USB camera only gives 640 × 480, so a 4×4 marker needs a black square of about
  50 mm (one chess square) to be read reliably. `--scale 2` helps a little with smaller ones.
- **White margin:** leave a white border at least one pattern cell wide around the black square.
  A marker stuck straight onto dark plastic isn't found.
- **Placement:** stick the marker flat on top of the gripper, facing the camera.
- **Parallax:** the square shown for a marker assumes it lies flat on the mat. A marker on top of
  the gripper sits higher, so its square can be slightly off near the edges of the picture.

---

## 🕹️ Gameplay Flow

The robot must be homed (**Home all**) before the first move.

**With a camera**

1. **Setup:** Place all pieces in their starting positions.
2. **Capture baseline:** Press **`📸 Capture baseline`**.
3. **Make your move:** Physically move a White piece, then press **`✅ I moved`**. The vision pipeline:
   * Performs Gaussian differencing against the baseline.
   * Ranks all legal candidate moves with confidence scores.
4. **Confirm:** Click the matching candidate (or type a UCI move such as `e2e4`).
5. **Robot's turn:** Stockfish picks Black's reply and the gantry plays it:
   * a captured piece goes to the next free capture slot first;
   * castling also moves the rook, en passant removes the right pawn;
   * every lift and lower happens at Z travel, so it never drags across the pieces;
   * then the gripper parks.
6. **Next move:** Press **`📸 Re-baseline`** to capture the new position, and continue.

**Without a camera** (`--no-camera`): press **▶ Start game**, then type each move you
play into the move box (e.g. `e2e4`) and press Enter.

**If the robot stops part-way** (Stop pressed, limit hit, not homed) the game goes to
*Robot error*. Fix the cause, then press **Resume robot** to continue from the step it
stopped on, or finish the move by hand and press **Done by hand**.

Pawn promotion: the robot moves the pawn and asks you to swap it for the new piece by hand.

---

## 📁 Repository Structure

```
CHESS_ROBOT/
├── firmware/chess_robot/
│   └── chess_robot.ino     # Arduino Uno + CNC Shield V3 firmware (steppers, homing, gripper)
├── dashboard/
│   └── index.html          # Control, test, calibration, game & 3D twin dashboard (single file)
├── sim/                    # Simulated robot: world model, Blender renderer, CAD parts, gripper rig
│
├── game_server.py          # Game state machine, camera streams, API, serves the dashboard
├── gantry.py               # Serial link to the firmware (+ simulator), owns the port
├── gantry_calibrate.py     # Camera-guided gantry calibration (real robot or --sim)
├── arm_kinematics.py       # Chess move -> gantry waypoints in steps, runs them
├── twin.py                 # Digital twin: drives the 3D view from the sim or the real robot
├── chess_engine.py         # python-chess & Stockfish wrapper
├── config.py               # Camera, serial and engine settings
├── board_vision.py         # Finds the mat from its corner markers, square <-> mat cell
├── grid_mask.py            # 12x8 perspective warp & cell polygon projection
├── aruco_pose.py           # Marker pose and camera-model helpers
├── piece_tracker.py        # Move detection & change heatmap generator
├── vision_pipeline.py      # Board + piece vision pipeline (board_tracker, piece_detector,
├── board_tracker.py        #   move_detector, vision_overlay)
├── piece_detector.py
├── move_detector.py
├── vision_overlay.py
│
├── tools/                  # One-off scripts, run from the repo root (python3 tools/<name>.py):
│                           #   aruco_tracker, aruco_preview, camera_calibrate, steps_per_mm,
│                           #   x_home_plus, limit_check, marker_planes, vision_live,
│                           #   cam_stream, cam_stream_mask, scan_network, icmp_sweep
├── tests/                  # test_arm_decision (no hardware), test_vision, test_env, test_hardware
├── legacy/                 # The old main_server pipeline (board_detector, occupancy_tracker)
│
├── grid_corners.json, aruco_intrinsics.json, camera_calib.npz/.yml,
│   gantry_motor_calibration.json, steps_per_mm.json   # calibration data
├── calib_frames/, vision_snapshots/                    # camera pictures (not in git)
├── sim_out/                # Simulator output, rebuilt from sim/ (not in git)
├── requirements.txt
└── README.md
```

`gantry_calibration.json` is created the first time you save the board calibration.

---

## 🌐 API & Video Stream Endpoints

| Endpoint | Type | Description |
| :--- | :---: | :--- |
| `/` | Web | The dashboard |
| `/mask.mjpg` | Stream | Live camera feed with $12 \times 8$ grid overlay and square labels |
| `/warp.mjpg` | Stream | Top-down $1200 \times 800$ rectified perspective feed |
| `/heatmap.mjpg`| Stream | Square-by-square visual difference heatmap |
| `/raw.mjpg` | Stream | Unprocessed camera video feed |
| `/api/state` | GET JSON | Game phase, FEN, move log, candidates, robot plan & progress, gantry status |
| `/api/capture_baseline` | GET | Captures the reference board state / starts the game |
| `/api/human_moved` | GET | Signals the human has finished their physical move |
| `/api/confirm_move?uci=e2e4` | GET | Confirms the human move and triggers Stockfish |
| `/api/arm_resume` | GET | After a robot error: continue from the step it stopped on |
| `/api/arm_skip` | GET | After a robot error: the move was finished by hand |
| `/api/new_game` | GET | Resets the board and starts a new match |
| `/api/calibration` | GET / POST JSON | Read or update the board calibration (steps) |
| `/api/serial/events` | SSE | Every line from the Arduino (replays `@BOOT` and `@C` on connect) |
| `/api/serial/send` | POST text | Send raw commands to the Arduino. `409` while the robot is playing, except `stop`, `!`, `estop`, `?`, `status`, `cfg`, `help` |
| `/move?i=0&dx=1&dy=0` | GET | Nudges camera grid corner `i` |

All endpoints are on `http://<PI_IP>:8080`.

---

## 🦾 Serial Protocol (115200 baud, newline-terminated)

The positions are absolute motor steps from the limit switches.

| Command | Meaning |
|---|---|
| `move x 1000 y 2000 z 0` | Absolute move in steps. Any subset of axes. |
| `rel x -50` | Relative move |
| `jog x 1 [speed]` / `jog x -1` / `jog x 0` | Continuous jog. Repeat it at least every 400 ms or the axis stops. |
| `stop` | Decelerate every axis and cancel homing |
| `!` (single char, no newline) / `estop` | Instant stop and ALARM |
| `unlock` | Clear ALARM |
| `home` / `home x` | Home all (Z first) or one axis |
| `zero [x y z]`, `setpos x 1000` | Set the position (clears homed) |
| `en 1` / `en 0` | Enable or disable the drivers |
| `grip 45` / `grip open` / `grip close` / `grip off` | Servo |
| `set x speed 2000` | Keys: `speed accel hspeed travel backoff hdir inv nc home` |
| `set g open 90` | Keys: `open close speed` |
| `cfg` / `save` / `load` / `defaults` | Show, store in EEPROM, reload, or reset the config |
| `?` / `status` / `help` | |

The board replies with:

```
@OK <cmd>                     command accepted
@ERR <message>                rejected
@S <state> x y z tx ty tz vx vy vz lim homed grip gripOn en
                              status line: every 50 ms while moving, every 250 ms idle.
                              state = IDLE|RUN|HOME|ALARM; lim/homed are bit masks, X=1 Y=2 Z=4
@C X speed accel hspeed travel backoff hdir inv nc home
@C G open close speed
@HOME X ok <drift|->  /  @HOME X fail <reason>  /  @HOME ALL ok
@ALARM limit X-  /  @ALARM limit X+  /  @ALARM estop
```

A robot move is one command at a time: send it, wait for `@OK`, then wait for an
`@S IDLE` line before sending the next (`gantry.GantryLink.move` does this). The
Uno's receive buffer is only 64 bytes, so never send a long burst at once.

### How position tracking works

The firmware counts every step it sends. Homing sets the counter from the switch:
fast approach, back off, slow approach (the precise trigger point), back off again,
then set the position to 0 (or to *travel* when the switch is at the + end).

When you re-home, the firmware reports the **drift**: how far the switch was from
where the step count said it should be. A few steps means nothing was lost. A large
drift means the motor skipped steps: lower the speed or acceleration, or raise the
driver current. The *Lost-step check* test automates this.

If a limit switch is hit outside homing, every axis stops immediately, the hit axis is
marked *not homed*, and the machine goes to **ALARM**. Press **Unlock**, then jog away or home.

---

## 🛠️ Troubleshooting

* **Camera not detected:** Run `v4l2-ctl --list-devices` on the Pi and check the user is in the `video` group. Or run with `--no-camera`.
* **Stockfish binary missing:** Install with `sudo apt install stockfish` (Pi) or `brew install stockfish` (Mac).
* **Serial port permission denied:** `sudo usermod -a -G dialout $USER`, then log out and back in.
* **"Robot error: not homed":** press **Home all**, then **Resume robot**.
* **"robot busy" in the console:** the robot is playing a move. Wait, or press Stop.
* **Port already in use (serial):** close the Arduino Serial Monitor or any other program holding the port.
* **Port 8080 already in use:** Kill any background instances with `pkill -9 -f game_server`.

---

## 📜 License
This project is open-source under the [MIT License](LICENSE).
Contributions, issues, and pull requests are welcome!
