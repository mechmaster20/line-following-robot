# Autonomous Line-Following & Maze-Solving Robot Firmware

Firmware for an ESP32-based autonomous line follower and **Meshmerize** line-maze solver, organized into versioned branches (`v1` for the original basic PID line follower, `v2` for the full maze-solving firmware).

## Branches
- **`v2` (and `main`)**: Single-file ESP32 Meshmerize line follower & topological maze solver ([`meshmerize_maze_solver.ino`](meshmerize_maze_solver.ino)).
- **`v1`**: Original basic PID line-following firmware ([`line_following_robot.ino`](https://github.com/mechmaster20/line-following-robot/blob/v1/line_following_robot.ino)) with 3-sensor analog mapping and slider-switch calibration.

---

## v2 Architecture & Features (`meshmerize_maze_solver.ino`)

### Tech Stack & Hardware
- **Microcontroller:** ESP32 (Arduino IDE / ESP32 Core 3.x, `ledcAttach` 12-bit PWM at `1000 Hz`, Wi-Fi & Bluetooth disabled for deterministic ADC reads)
- **IR Sensor Array:** 8-channel IR sensor bar (`S1` far left → `S8` far right) on ADC GPIOs `32, 35, 34, 36, 39, 14, 33, 13` with IR emitter control on GPIO `4` (`QTR_IR_PIN`), configured for a **white line on a dark surface**
- **Motor Driver:** TA6586 dual motor driver — Left (`25`, `18`), Right (`27`, `26`)
- **UI & Power Sensing:**
  - Pushbutton on GPIO `22` (`INPUT_PULLUP`)
  - Status LEDs: Blue on GPIO `2`, Red on GPIO `19`
  - Battery voltage divider (`6.0x` ratio) on GPIO `15` (scales motor speeds relative to `11.9 V` target, clamped to `0.80x–1.25x`)

### Core Logic
- **Forced Startup Auto-Calibration (No NVS Persistence):** Every boot runs a 3-second serial sensor diagnostic window (skippable via button press) followed by an automatic 3-pass sweep calibration (`executeAutoCalibration()`). Calibration values stay in RAM only so sensor thresholds always match current track and lighting conditions.
- **PD Line Following:** Computes weighted line centroid (`SETPOINT = 3500`, `Kp = 0.550`, `Kd = 0.016`) with straightaway speed boost (`abs(error) < 350`) and proportional corner slowdown.
- **Dry Run & Topological Maze Mapping:**
  - Explores intersections using active electronic braking, node peeking, and a Left → Straight → Right priority over unexplored exits.
  - Builds a topological graph (`MAX_GRAPH_NODES = 48`) using elapsed segment times for dead-reckoned `(x, y)` coordinates and loop closure (`LOOP_CLOSURE_TOLERANCE_MS = 800`).
  - Verifies the white end-box via `executeEndBoxPeek()` and `verifyStationaryEndpoint()`.
- **Dijkstra Shortest-Path Solver & Final-Run NVS Storage:**
  - Computes the fastest path weighted by segment travel time (`edgeTimeMs`) and encodes turns (`L`, `R`, `S`, `B`).
  - Persists **only** the final-run path (`valid`, `length`, `path`, `time`) in ESP32 NVS (`"maze"` namespace).
- **Final Run:** Replays the saved shortest path at higher speed (`finalBaseSpeed = 1450`, `finalStraightBoostSpeed = 2200`).

### Controls
- **Pushbutton (GPIO `22`)**:
  - **Short press (`< 2.5 s`)**: Starts Dry Run (or Final Run if a solved path is stored in NVS).
  - **Hold `2.5 s – 5.0 s`**: Aborts an active run and returns to `STATE_IDLE`.
  - **Hold `≥ 5.0 s`**: Clears the saved NVS maze path and resets to `STATE_IDLE`.
- **Serial Monitor (`115200` baud)**:
  - `d` — Start Dry Run
  - `f` — Start Final Run (when a solved path is saved)
  - `c` — Run Auto-Calibration
  - `x` — Clear saved NVS path
  - `s` — Stop motors and return to `STATE_IDLE`

---

## Repository Structure (`v2` / `main`)
- `meshmerize_maze_solver.ino` — Complete single-file ESP32 Meshmerize line follower & maze solver sketch.
- `README.md` — Project documentation and branch guide.
