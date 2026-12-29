> Historical development instructions. Use [the submission guide](README.md) for Precision.

# The Amazing Race – Autonomous RC Car (APEX Framework)

An end-to-end real-time autonomous driving framework for a Wi-Fi FPV miniature RC car, developed for **Assignment 4 (Ex4: The Amazing Race)** – Introduction to Software Engineering, Ariel University.

## Assignment Deliverables & Documentation Index

| Ex4 To-Do Item | Deliverable Document / Module |
|---|---|
| **1. Problem Definition, Scope & KISS Setup** | This `README.md` |
| **2. Software Requirements Specification (SRS)** | [docs/SRS.md](docs/SRS.md) |
| **3 & 4. Technical Simulation Review & Optimal Sim-to-Real Simulator** | [docs/SIMULATION_REVIEW.md](docs/SIMULATION_REVIEW.md) & `src/simulation/board.py` |
| **5 & 6. Closed-Loop Control & Real-Time Yellow Lane / Wheel / Speed Overlay** | `src/pipeline.py`, `src/vision/lane_tracker.py`, `src/control/steering.py`, `src/vision/visualizer.py` |
| **7. Training / Calibration Mechanism & Sim + Real-Video Benchmarks** | [docs/FINAL_RESULTS.md](docs/FINAL_RESULTS.md), `src/benchmark/tuner.py`, `src/benchmark/sim_runner.py` |
| **8. Testing Strategy (80 Automated Tests & 4-Tier Verification)** | [docs/TESTING_STRATEGY.md](docs/TESTING_STRATEGY.md) & `tests/` |
| **9. Synchronized Race Recording (`original.mp4`, `overlay.mp4`, `commands.csv`)** | `src/recording/session_logger.py` & `src/hardware/drive_v2.py` |
| **11. Framework Results & Engineering Conclusions** | [docs/FINAL_RESULTS.md](docs/FINAL_RESULTS.md) & [docs/REQUIREMENTS_TRACEABILITY.md](docs/REQUIREMENTS_TRACEABILITY.md) |
| **Smartphone Web Application (KISS)** | `src/web/__main__.py` (`python -m src.web`) & [android/APEX-RC.apk](android/APEX-RC.apk) |

---

## Quick Start (KISS – Physical Car, Video Overlay, Simulator & Phone App)

### 1. Drive the Physical RC Car (APEX v2 – 60-second run)

Connect your computer to the RC car's Wi-Fi (`172.16.11.1`), place the car on the track straightaway (clockwise), and run:

- **Windows (1-click)**: Double-click **`Start APEX v2 Car.cmd`**
- **macOS / Windows Terminal**:
  ```bash
  # Optional safe stationary camera check first (sends ZERO motor commands):
  .venv/bin/python -m src.hardware.drive_v2 --config configs/apex_v2_real_car.json --dry-run --preview

  # Full 60 second autonomous recorded race (saves original.mp4, overlay.mp4, commands.csv):
  .venv/bin/python -m src.hardware.drive_v2 --config configs/apex_v2_real_car.json --seconds 60 --preview --record output/real-v2
  ```
  Type `YES` to confirm the track is clear. Press **`Q`** or **`Esc`** at any time for an immediate 10-packet neutral emergency stop (`byte 128`).

### 2. Run Real-Time Overlay & CSV Generation on Any Recorded FPV Video

Marks the detected centerline in **yellow** and displays live `wheel` (`50%` = straight, `>50%` = right, `<50%` = left) and forward `speed` (`0–100%`, no reverse) while exporting `original.mp4`, `overlay.mp4`, and frame-aligned `commands.csv` at the source video's exact frame rate:

```bash
.venv/bin/python -m src.benchmark.sim_runner --config configs/apex_v2_real_car.json --videos path/to/fpv_video.mp4 --record output/video-run
```

### 3. Run Closed-Loop FPV Simulations & Automated Parameter Tuning

```bash
# Built-in lightweight OpenCV perspective FPV simulator:
.venv/bin/python -m src.benchmark.sim_runner --config configs/apex_v2.json --local practice compact --duration 60 --record output/sim-local

# Multi-turn poster-board FPV simulator with calibrated byte physics, RTSP YUV420p chroma & window glare:
.venv/bin/python -m src.benchmark.sim_runner --config configs/apex_v2_real_car.json --boards pink_70x100 white_70x100 white_45x130 --rtsp-fidelity --window-glare --duration 90

# Automated coordinate + random search parameter tuner:
.venv/bin/python -m src.benchmark.tuner --base configs/apex_v2_real_car.json --out output/tuned_config.json
```

---

## Live simulator

Extract the project and double-click **Start Live Simulator.cmd** on Windows with Python 3.14. First launch needs internet for setup. The simulated car starts driving when the dashboard opens. Blue and green show the detected edges, yellow marks the center and pink shows the steering path. The preview runs without recording while the tab stays visible. Stop to choose a different track, enable driving and click Start simulation.

## Experimental visual steering

[Visual steering and stationary preflight](docs/VISUAL_STEERING.md)
describes the optional physical-only image-space controller. Confirm the
steering response with the neutral-throttle check before a moving trial.
The existing pursuit controller remains the default.

## Physical corner replay and emergency stop

See [physical corner replay and safety checks](docs/REAL_TURN_REPLAY.md)
for the recorded corner failure, the offline replay command, and the next
supervised hardware acceptance tests. Emergency stop latches until reset;
a UDP stop request is not acknowledgement from the physical motor.

## Drive the RC car on Windows

[Download the continuous-drive ZIP](https://github.com/tamargord/cartask4/archive/refs/heads/continuous-drive.zip) and extract all files. Use Python 3.14 and save the car's Wi-Fi profile (WL_FPV_CAR_98889910) in Windows first. Stay online for the first launch so setup can install camera packages.

### Web dashboard

Double-click **Start APEX Car.cmd**, or on macOS run `python -m src.web --car --open-browser` inside the project environment after joining the car's Wi-Fi. Place the car centered over the marked course middle on a clear straight. Wait for **Ready to drive**, verify that blue/green trace the outer edges and yellow traces the center marking, enable autonomous driving, and select the default **1 sec** test. Confirm only when the track and physical stop switch are accessible. Keep the tab visible. Use **Emergency stop** if necessary. Progress to longer timed runs only after supervised straight and bend checks. **Save raw camera image** is available without driving when recognition fails. See [physical preflight and calibration](docs/PHYSICAL_PREFLIGHT.md). Use only one controller at a time.

### Terminal preview

Double-click **Race continuous.cmd**. Place the car on a clear, marked closed track, then press **Y** to start. Stay with the car. Press **Q** or **Esc** in the preview to stop. The driver continues across laps while tracking is reliable. Camera or tracking faults can end the run. This controller is designed for the project's RC track.

Run `"Race continuous.cmd" --check` to test setup without connecting to the car.

## Project Overview

An end-to-end autonomous driving framework for a miniature FPV RC car, developed as part of Assignment 4 – Introduction to Software Engineering, Ariel University.

## Problem Statement

The system receives a real-time video stream from the RC car's onboard camera and autonomously computes steering and speed commands to navigate a racing track without leaving the lane.

## Project Goals

- Complete at least one full lap in under 60 seconds.
- Maximize the number of successful laps within one minute.
- Maintain stable lane-centered driving.
- Handle sharp curves and changing track layouts.
- Operate autonomously without human driving intervention.
- Provide a simple smartphone-friendly web interface.

## Project Scope

The planned framework includes:

- Real-time FPV video acquisition.
- Lane detection and centerline estimation.
- Autonomous steering and adaptive speed control.
- Physical RC car communication over WiFi.
- Closed-loop FPV driving simulation.
- Safety and communication monitoring.
- Training, calibration and benchmarking.
- Original and annotated video recording.
- Frame-aligned CSV command logging.
- Automated and physical testing.
- Smartphone-friendly web application.

## Technical Approach

The system will use a modular architecture that shares the same perception and driving controller between the simulator and the physical RC car.

The initial technology stack includes Python, OpenCV, NumPy and Pytest.

## Project Structure

| Directory | Responsibility |
|---|---|
| src/vision | Lane detection and image processing |
| src/control | Steering and speed control |
| src/hardware | Physical car communication |
| src/simulation | FPV driving simulation |
| src/safety | Safety monitoring and fail-safe logic |
| src/recording | Video overlays and CSV logging |
| src/benchmark | Training and performance evaluation |
| src/web | Smartphone-friendly interface |
| tests | Automated tests |
| docs | Project documentation |
| configs | System configuration and calibration |
| data | Input datasets and videos |
| results | Experimental results and recordings |

## Installation

Python 3.14 is the initial development environment.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

## Computer dashboard

Double-click **Start APEX Desktop.cmd** on Windows to run the simulator in
your default browser on this computer only. No phone or Tailscale is required.
Keep the terminal open. If the tab closes, reopen the **Computer dashboard**
link printed there. Press Ctrl+C in the terminal to shut down the server.

Choose one launcher per session. **Start APEX.cmd** opens the same dashboard
with nearby phone access. **Start APEX Remote.cmd** opens it with Tailscale
access. Either device can stop a race. Keep the tab that started it visible.
For the command line, add `--open-browser` to the server command.

## Phone dashboard

**Android 8 or newer** — Download [APEX RC](android/APEX-RC.apk) on the
phone using GitHub's Download raw file button. Install the signed APK.
Start the laptop server below before opening the app.
The app displays the dashboard in Android System WebView. Keep it updated.
The laptop still runs the simulator, camera and controller. Press Stop before
leaving the app. Use Back to pair again after restarting the server.

From the repository root, run the following command on the laptop after installing
the dependencies. On Windows you can replace `python` with `.venv\Scripts\python.exe`.

```sh
python -m src.web --host 0.0.0.0
```

1. Connect the phone and laptop to the same trusted private Wi-Fi. The command
   above listens on all laptop interfaces. The network must allow devices to
   reach each other on TCP port 8080. Discovery uses UDP port 38080 with
   mDNS as a fallback. On Windows, double-click **Start APEX.cmd** to
   launch the simulator with phone access after installing dependencies.
2. Open APEX RC 1.3. Match the dashboard name shown on both screens,
   enter the six-digit code printed by the server and tap **Connect**.
   If discovery fails, check the server and try **Search again**.
   Networks with client isolation may require switching to another private Wi-Fi.
   For a browser, open the printed URL including the random key after #.
   HTTP is unencrypted. Keep the link and code private and avoid public networks.
3. Choose a duration and tap **Start race**. Watch the simulated camera,
   steering, speed command, elapsed time and lap count. Tap **Stop** to end early.
   Steering at 50% is straight. Speed is a controller request, not measured velocity.
4. Press Ctrl+C on the laptop to shut down. Each launch creates a fresh key.
   For a laptop-only simulation use `python -m src.web`.

### Different Wi-Fi networks or mobile data

1. Install [Tailscale](https://tailscale.com/download) on Windows and Android.
   Sign in to the same private Tailscale network and connect both devices.
   Both need internet access. The phone must be able to reach the laptop on
   TCP port 8080 through Tailscale. No public port forwarding is needed.
2. Double-click **Start APEX Remote.cmd** on Windows (or run
   `python -m src.web --remote`). This starts the simulator and listens
   only on the laptop's Tailscale IPv4 address.
3. In APEX RC, tap **Use mobile data / different Wi-Fi**. Enter the
   seven-digit device number and six-digit pairing code shown by the laptop.
   Tap **Connect**. The phone remembers the device number after pairing.
   The number identifies the laptop. Keep the pairing code private.
4. After a server restart, press Back and use the fresh pairing code.
   Use **Switch to nearby Wi-Fi** to return to local discovery.

Video uses mobile data. A slow connection can trigger the existing stop
timeout. Keep the laptop online even when connected to the car's Wi-Fi.
For physical trials, use `python -m src.web --remote --car` only while
standing near the car with a way to shut off power. Test in simulation first.

### Physical car

Only after checking the simulation, connect the laptop to the car's network
and make sure the phone can reach the laptop. Run
`python -m src.web --host 0.0.0.0 --car` and pair with the new code.
Do not run another drive controller at the same time. If the camera fails to
connect, check Wi-Fi and restart the server. Confirm the camera view before
using **Start car**. Begin with the one-second setting and wheels raised.
Physical mode shows time remaining. It cannot detect physical lap crossings.

Keep a physical power switch within reach. Hiding the page requests a stop.
The drive loop also checks for a missing controlling phone heartbeat after
one second and attempts neutral commands when it exits. A network failure
can prevent their delivery. Verify stopping on the actual hardware before
placing it on a clear track. The browser is not a hardware emergency switch.

Run the offline checks with `python -m unittest discover -s tests -v`.

## Reference Material

Starter RC car communication framework:

https://github.com/naomital/my-car-control

## Validation Status & Measured Results

The framework has been validated across automated unit tests, closed-loop multi-turn simulations, offline FPV video benchmarks, and physical autonomous driving runs (see [docs/FINAL_RESULTS.md](docs/FINAL_RESULTS.md)):

- **Historical simulation results before the latency update**: On the calibrated `70 x 100 cm` 6-turn C-hairpin course (`pink_70x100`) with byte-quantized throttle/steering physics, `0.13 s` actuation latency, RTSP `YUV420p` chroma subsampling, and window glare, the car completes full laps in **`35.9–37.3` seconds** (`0` off-track exits across 90-second runs and `5/5` randomized seeds, `0` lost frames). On `white_45x130`, laps complete in **`27.9` seconds** (`0` exits), and on `LocalSimBackend` (`practice` / `compact`), laps complete in **`15.7 s` / `11.8 s`** (`0` exits).
- **Real Physical Car FPV Footage & Live Tracking**: Continuous `90.04 s` physical track recording (`2,133` frames at `23.7 FPS`) achieves **`99.7%` real-time lane tracking (`0` lost frames)** with calibrated throttle scheduling (`bytes 146–147`) targeting `~36–42 s` physical lap times.
- **Automated Test Suite**: All `85` automated unit, safety-watchdog, protocol, and web-dashboard tests pass (`.venv/bin/python -m pytest -q`).

## Authors

- Avigail Keinan
- Tamar

## Running the prototype

The project goal is to steer a mini RC car from its first-person video feed in real time. To pass the assignment, the car must finish one full lap in under 60 seconds without leaving its lane. The race goal is to maximize the number of laps in one minute.

## First milestone

The overlay follows the black dashed centerline on the white practice track. It draws the detected path in yellow and computes steering and speed from the lane position and direction. Wheel 50% is straight, lower values steer left, and higher values steer right. Speed is a forward command. If the detector cannot find a path, the overlay shows “Lane lost” and requests zero speed.

The baseline assumes a forward-facing camera and dark center dashes on a light track. Occlusions, camera tilt, other dark markings, and different track colors can cause misses or incorrect detections. The command values are heuristic and still need calibration in a simulator and on the car.

## Run on Windows

```powershell
py -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe overlay.py output/practice-fpv.mp4 --preview
```

The demo uses [course clip 7](https://drive.google.com/file/d/1nLGUVN9DxxVrC6ZrM-OFJNbcCj3yrsXI/view). If the clip is missing from your checkout, download it and save it as `output/practice-fpv.mp4`, or pass the path to any compatible FPV clip. Press Q or Escape to stop the preview. Omit `--preview` to process as fast as possible without opening a window.

The program saves an overlay MP4 and a command CSV in `output/` by default. It writes one row per frame with `time` in seconds, a zero-based `frame` number, and `wheel` and `speed` percentages. The CSV uses source timestamps when available. The exported overlay video uses the source's reported average frame rate.

## Preview the physical car camera

Power on the car and join its Wi-Fi network from the laptop. Start the overlay with the camera address documented in the [course starter project](https://github.com/naomital/my-car-control/tree/master).

```powershell
.\.venv\Scripts\python.exe overlay.py --live
```

Pass an RTSP address after `--live` if your car uses a different one. Press Q or Escape to quit, or add `--seconds 10` for a timed check. The live preview displays steering and speed suggestions while leaving the car stationary. A trace can appear on objects outside the track. Check that the yellow line follows the actual center dashes on a straight and a turn before using these values for driving.

## Follow the drawn road with the physical car

Lay the track flat on a clear floor. Center the car between the two continuous black lines and point it along the lane. Start with a short trial. The physical controller follows the midpoint between those lines on a light surface. Center dashes are optional.

```powershell
.\.venv\Scripts\python.exe drive.py --seconds 1 --preview
```

The car waits for a centered lane before sending forward commands. It needs both road edges to steer. On lane loss the program sends neutral commands immediately and ends the run if the view does not recover within a quarter second. Press Q or Escape to stop. A stalled camera or the time limit ends the run.

## Simulator review

| Option | Fit for this project |
| --- | --- |
| [Donkey Simulator](https://docs.donkeycar.com/guide/simulator/) | Provides an onboard camera and steering and throttle controls. Recreating the course markings would require a matching simulator scene. |
| [Webots](https://cyberbotics.com/doc/guide/sensors) | Offers configurable cameras and [vehicle steering APIs](https://cyberbotics.com/doc/automobile/car-and-driver-libraries). It would require a separate installation and a custom world and car model. |
| [F1TENTH Gym](https://f1tenth-gym.readthedocs.io/en/stable/) | Offers detailed racing dynamics. Its [standard observation](https://f1tenth-gym.readthedocs.io/en/v1.0.0/api/obv.html) uses LiDAR scans, so an FPV renderer would still be needed. |

The repository uses a small OpenCV simulator so the track markings, camera placement, and command mapping can be adjusted with the existing Python dependencies. It recreates the light practice surface, dark center dashes and lane edges, and low camera viewpoint. It uses a pinhole camera and a kinematic bicycle model with bounded acceleration and steering rate. The simulated dimensions and response are estimates. The model omits camera latency, motion blur, tire slip, and classroom obstacles.

## Run a simulated race

```powershell
.\.venv\Scripts\python.exe simulator.py --preview
.\.venv\Scripts\python.exe simulator.py --track compact --reverse --out output/simulation-compact
```

Each race runs for 60 simulated seconds or until the car leaves the lane. Omit `--preview` for an unattended run. The preview plays at 25 fps and closes when the run finishes. Press Q or Escape to stop early.

The same `Controller` used for recorded footage receives only the simulated FPV image. Its wheel and speed commands update the car before the next camera frame is rendered. The simulator separately uses the pose to count full laps and to check the car's bounding circle against the lane edges at 100 Hz. A lap qualifies when the car completes the whole circuit in under 60 seconds with no earlier lane exit.

Each run writes the raw FPV recording, overlay recording, frame-by-frame commands, and benchmark results to its output folder. The default folder is `output/simulation`. The JSON reports cumulative lap crossings, the minimum conservative clearance between the car and a lane edge, and the number of frames where the controller reported lane loss.

## Recorded benchmark

| Course | First lap | Laps in 60 seconds | Minimum clearance |
| --- | ---: | ---: | ---: |
| Practice, forward | 15.72 s | 3 | 14.69 cm |
| Compact, reverse direction | 12.16 s | 5 | 11.39 cm |

Both simulation runs stayed in the lane for the full minute. Each run recorded 1,500 frames and issued one command per frame. Replaying the original practice footage after the detector adjustment produced a path on 853 of 899 frames. That count measures detector output. It does not measure the accuracy of each trace.
