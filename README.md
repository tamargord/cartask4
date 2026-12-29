# APEX · The Amazing Race

**Introduction to Software Engineering · Ariel University · Exercise 4**
Avigail Keinan and Tamar

**[? Watch the full APEX track run (1:03, MP4)](https://github.com/tamargord/cartask4/raw/refs/heads/main/apex-demo.mp4)**

[![APEX driving around the pink track](apex-preview.gif)](https://github.com/tamargord/cartask4/raw/refs/heads/main/apex-demo.mp4)

APEX drives a miniature Wi-Fi RC car using the front camera. The goal is to complete at least one autonomous lap in under 60 seconds inside the lane, then maximize legal laps in a minute. The controller receives images and timestamps. It cannot see the simulator's position or lap counter.

**Submission profile** — [APEX v2 Precision](configs/apex_v2_precision.json). The same perception, steering and safety code runs on the physical car, recorded frames and the pink board simulator. The operator starts or stops a session. Steering and throttle are automatic. Reverse driving and automatic physical lap counting are outside the scope.

## Start with the simulator

Install Python 3.14. From the project folder, open a terminal and create an environment once.

| Platform | Create | Activate |
|---|---|---|
| macOS / Linux | `python3 -m venv .venv` | `source .venv/bin/activate` |
| Windows Command Prompt | `py -3.14 -m venv .venv` | `.venv\Scripts\activate.bat` |

```sh
python -m pip install -r requirements.txt
python -m src.hardware.drive_v2 --simulate --preview --record output/demo
```

No car is needed. Watch the yellow centerline and the wheel and speed percentages. A wheel reading of 50% means straight. The run lasts up to 60 seconds. Press **Q** or **Esc** in the preview to stop.

## Use the phone web app

Connect the laptop and phone to the same trusted local network. The phone needs a browser. No APK is required.

```sh
python -m src.hardware.drive_v2 --simulate --phone --preview
```

1. On the phone, open the printed LAN link including the part after `#`. Use the laptop's Wi-Fi address, not `127.0.0.1`. Keep the session link private.
2. Press Enter on the laptop to start the simulation. The Hebrew dashboard shows the camera, elapsed time, detected dashes, steering and throttle.
3. Tap **עצירת הריצה** to request a stop. Check the laptop for confirmation. A disconnected browser does not stop the car. The dashboard closes with the session.

The server listens on port 8080 only with `--phone`. If peer connections are blocked, use the laptop preview. The phone cannot start motors or steer. Use the same flag for the physical run only on a trusted network.

## Physical demonstration

Connect to the car Wi-Fi. Place the car centered on the straight, clockwise. Clear the track, keep the power switch within reach and use the stationary preview first.

```sh
python -m src.hardware.drive_v2 --dry-run --preview
```

Check that the yellow path follows the dashes. Exit the preview, then start a recorded run. Windows users can also launch **Start APEX v2 Car.cmd**.

```sh
python -m src.hardware.drive_v2 --seconds 60 --preview --record output/real-v2 --phone
```

Confirm with **YES** on the laptop. Stop with **Q** or **Esc** if the car departs from the lane. Switch off the car if it fails to stop. After the run, wait for the export message. Use the **synced** subfolder for playback. It contains both videos and the matching CSV. The parent folder retains the camera-rate files, configuration and session metadata.

## Evaluate and reproduce

Run the closed-loop benchmark and tests after activating the environment.

```sh
python -m src.benchmark.sim_runner --config configs/apex_v2_precision.json --boards pink_70x100 --duration 60 --rtsp-fidelity --window-glare --record output/benchmark
python -m pytest -q
```

To process another FPV video, replace `clip.mp4` with the video path.

```sh
python -m src.benchmark.sim_runner --config configs/apex_v2_precision.json --videos clip.mp4 --record output/replay
```

## Submission guide

| Assignment item | Where to look |
|---|---|
| 1–2 · Problem, scope and requirements | This page and [SRS](docs/SRS.md) |
| 3–5 · Simulator selection and control | [Technical review](docs/SIMULATION_REVIEW.md), [board simulator](src/simulation/board.py), [driving loop](src/pipeline.py) |
| 6 · FPV overlay | [Visualizer](src/vision/visualizer.py) and the race videos in the submission archive |
| 7–8 · Calibration, benchmarks and tests | [Results](docs/FINAL_RESULTS.md), [testing strategy](docs/TESTING_STRATEGY.md) |
| 9–11 · Recordings, demonstration and conclusions | [Evidence and demo checklist](docs/REQUIREMENTS_TRACEABILITY.md) |
| Smartphone web application | [Dashboard](src/web/precision.html) and [session server](src/web/precision.py) |

The ZIP includes the race files under `races/`. Raw footage is excluded from Git. [Earlier launchers, the Android client and experimental controllers](LEGACY.md) are retained for development. They use different profiles.

### Sources and development assistance

The course provided the assignment and [starter car project](https://github.com/naomital/my-car-control). We consulted the [Autonomous-RC project](https://github.com/MevPlatzky/Autonomous-RC), including its v6 configuration, perception and control code, when adapting ground-plane dash pursuit, preview settings and single-thread video decoding. Codex assisted with implementation, tuning, analysis, testing and documentation.
