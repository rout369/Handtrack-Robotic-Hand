
# HandTrack → Robotic Hand

<p align="center">
  <img src="fixed.png" alt="Hand tracking input" width="45%">
  &nbsp;&nbsp;
  <img src="pose3.png" alt="3D robotic hand output" width="45%">
</p>
<p align="center">
  <sub>Live hand tracking input</sub> &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;
  <sub>3D robotic hand output</sub>
</p>

Point a webcam at your hand, and a 3D robotic hand copies your fingers and wrist in real time — no gloves, no controller, just a camera and code.

```
camera.py (Python + MediaPipe)          stream_analyzer (C++)           server.py + viewer (Browser)
──────────────────────────────          ──────────────────────          ───────────────────────────
Webcam → 21 hand landmarks (3D,     →   One Euro filter + outlier   →   HTTP + WebSocket → Three.js
ns timestamps) → JSON Lines             rejection + 17 joint angles        3D hand driven by named bones
```

**Measured on a standard laptop:** ~28 FPS end-to-end · C++ stage **0.27 ms/frame** (p95 < 0.51 ms) · MediaPipe inference ~29 ms (100× the C++ work).

---

## What It Does

- **3D Hand Reading**: Uses MediaPipe's real-world 3D landmarks (in metres), so it works regardless of camera distance, aspect ratio, or hand orientation.
- **One Euro Filtering**: Speed-adaptive low-pass filter (Casiez et al., 2012) — heavy smoothing when your hand is still (kills jitter), light smoothing when moving fast (low lag).
- **Whole-Frame Outlier Rejection**: If any landmark jumps faster than `max_speed` (default 2.0 m/s), the entire frame is held as a candidate. Sustained changes win after `max_rejects` (default 8) frames; short tracker glitches are ignored without warping the skeleton.
- **Multi-Hand Tracking**: Stable hand identity across MediaPipe's Left/Right label glitches (majority voting over 9 frames), wrist-distance matching, dropout coasting, and clean re-acquisition.
- **Per-Finger Hysteresis**: Schmitt-trigger band prevents single noisy frames from flickering finger states; rotation-invariant and hand-size-independent (thumb measured as palm-normalized ratio).
- **Personal Calibration**: A ~10 s guided procedure (open hand, then fist) learns your own angle ranges and neutral wrist frame.
- **17 Robot Joint Angles**: Clamped to physical limits (`robotLimits()`), emitted as one pose JSON line per frame with nanosecond timestamps, ready for servo control.

---

## Quick Start

### Prerequisites

- **Python 3.10+**: `pip install opencv-python mediapipe websockets`
- **CMake + C++17 compiler** (MinGW / MSVC / g++ / clang++)
- **Webcam** (for live mode; replay mode works without one)

### 1. Build the C++ Analyzer

**Linux / macOS / WSL:**
```bash
cd cpp
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
cd ..
```

**Windows (MinGW / cmd):**
```bat
cd cpp
build_windows.bat
cd ..
```

This produces `cpp/build/stream_analyzer` (or `cpp/build-win/stream_analyzer.exe`).

### 2. Get the MediaPipe Model

Download `hand_landmarker.task` (~7.8 MB) and place it at `models/hand_landmarker.task`:

```bash
curl -L -o models/hand_landmarker.task https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task
```

### 3. Run the Pipeline (Windows — use `cmd.exe`, not PowerShell)

```bat
python python\camera.py --stdout | cpp\build-win\stream_analyzer.exe --joints --calib calib.json | python robot\server.py
```

Open **http://localhost:8000/viewer/index.html** and hold one hand fully in front of the camera.

### 3. Run the Pipeline (Linux / macOS / WSL)

```bash
python3 python/camera.py --stdout | ./cpp/build/stream_analyzer --joints --calib calib.json | python3 robot/server.py
```

> **First time (no calibration file):** replace `--calib calib.json` with `--calibrate calib.json`. Hold your open hand (palm to camera, fingers up, wrist straight) for ~5 s, then make a fist for ~5 s. It saves `calib.json`. After that, always use `--calib calib.json`.

---

## Running Without a Camera (Replay Mode)

Replay a recorded clip through the exact same C++ + server + viewer pipeline:

```bash
python python/replay_source.py data/sample_open_palm.jsonl --loop 10 \
  | ./cpp/build/stream_analyzer --joints --calib calib.json \
  | python robot/server.py
```

Record your own clip:

```bash
python python/camera.py --record data/my_clip.jsonl
# Press 'r' to start/stop recording, 'q' to quit
```

---

## Running the Tests

```bash
bash tests/run_all.sh
```

---

## Command-Line Reference

### `stream_analyzer`

| Flag | Description |
|---|---|
| `--joints` | Print one pose JSON line per frame to stdout (logs go to stderr) |
| `--calib FILE` | Load a saved calibration file |
| `--calibrate FILE` | Run 10 s guided calibration and save to FILE |
| `--hand any\|Left\|Right` | Which hand drives the robot (default: any) |
| `--mode none\|ema\|oneeuro` | Filter mode (default: oneeuro) |
| `--min-cutoff HZ` `--beta B` | One Euro tuning (defaults: 1.5 / 20) |
| `--max-speed MS` `--max-rejects N` | Outlier rejection thresholds (defaults: 2.0 m/s / 8) |
| `--no-reject` | Disable outlier rejection |
| `--dip-coupling C` | DIP follows PIP by factor C (default: 0.7) |
| `--flip-flex` `--flip-dev` | Reverse wrist directions if robot bends wrong way |
| `--same-clock` | Trust cross-program timestamps (same OS only) |

### `server.py`

| Flag | Description |
|---|---|
| `--http-port 8000` | HTTP port for viewer page (default: 8000) |
| `--ws-port 8765` | WebSocket port for pose stream (default: 8765) |
| `--host 127.0.0.1` | Bind address (default: local only) |
| `--no-stdin` | Viewer-only mode (sliders + demo animation) |
| `--exit-on-eof` | Stop when input ends (default: keep serving) |

### `camera.py`

| Flag | Description |
|---|---|
| `--stdout` | Stream JSON Lines to stdout (logs to stderr) |
| `--record FILE` | Record frames to a `.jsonl` file (press `r` to toggle) |
| `--no-window` | Headless mode (stop with Ctrl+C) |
| `--hands 1\|2` | Max hands to track (1 may be faster) |
| `--cam 0` | Camera index (default: 0) |

---

## How the 3D Model Is Rigged

`robot/hand.glb` is an unrigged mesh (83 loose parts, no skeleton). `tools/build_rig.py` infers the kinematic skeleton from the geometry:

- **Hinge axes** from PCA of each cylinder's vertices — the principal direction that is "the odd one out" (smallest for a flat disc, largest for a pin).
- **Pivots** from cylinder centers.
- **Sign convention** enforced by `closing_axis()`: positive angle always **closes** the finger; wrist flex positive toward palm, wrist dev positive toward thumb.
- **Forearm cut**: parts straddling the wrist plane are split — hand half moves with wrist, forearm half stays put.

Forward kinematics on the inferred rig is verified by `tests/test_rig.py`, which also asserts `hand_rig.json` limits exactly equal `robotLimits()` in `cpp/include/robot_mapper.hpp`.

---

## Project Structure

```
HandTrack/
├── python/              camera.py, protocol.py, replay_source.py, broadcast.py
├── cpp/                 include/, src/, tests/, CMakeLists.txt, build_windows.bat
├── robot/               server.py, hand.glb, hand_rig.json, viewer/
├── tools/               build_rig.py, inspect_glb.py
├── tests/               test suites + run_all.sh
├── data/                sample recordings (.jsonl)
├── models/              hand_landmarker.task
├── calib.json           sample calibration
├── LICENSE
└── README.md
```

---

## Known Limitations & Next Steps

- **Some finger transitions are still slightly glitchy** — thumb especially. This is tuning, not architecture.
- **Tested against a 3D viewer, not physical servos yet.** Output is 17 clamped joint angles with timestamps; wiring to real actuators is the next step.
- **Calibration is per person.** Run `--calibrate` for a new user.
- **Windows users must use `cmd.exe`**, not PowerShell, for the piped command.

---

## Credits & Licenses

### 3D Model
- **`robot/hand.glb`**: "Robotic Hand" by **SeanNicolas** on Sketchfab, licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
  Source: https://sketchfab.com/3d-models/robotic-hand-3e284b06bbb84d858f85f7a246cd65df
  *Modified*: rigged with an inferred kinematic skeleton (`robot/hand_rig.json`) by `tools/build_rig.py`.
  *Note*: Original model carries a "NoAI" tag — this project does not use it in AI training datasets.

### MediaPipe Hand Landmarker
- **`models/hand_landmarker.task`**: Google MediaPipe Hand Landmarker, licensed under Apache 2.0.

---

## License

MIT License — see [LICENSE](LICENSE) for details.
```

### Why it broke before
- The previous message had `# Complete README.md...` and an outer ```` ```markdown ```` fence. GitHub saw the opening fence and rendered **everything inside as a code block**, so the `#` headings, `---` rules, and tables never rendered.
- This version starts directly with `# HandTrack → Robotic Hand` and has no outer fence, so GitHub renders the headings, tables, and the ASCII diagram (inside its own small code block) correctly.
