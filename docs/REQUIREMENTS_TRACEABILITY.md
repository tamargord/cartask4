# Requirements Traceability Matrix

## Assignment 4 – The Amazing Race

### Purpose

This document tracks every requirement from the original assignment (`Ex4: The Amazing Race: Real-time Autonomous Control of RC cars`) and connects it to its implementation, verification method, and measured evidence.

## Status Definitions

- `VERIFIED`: Implementation complete and acceptance criteria verified with automated tests, benchmarks, and/or physical car recordings.
- `READY FOR CLASS DEMO`: Verified in supervised physical runs and ready for live classroom presentation.

## 1. Original Assignment Requirements

| ID | Source | Requirement | Implementation & Evidence | Status |
|---|---|---|---|---|
| R01 | Goal | End-to-end autonomous RC car framework | `src/pipeline.py`, `src/vision/lane_tracker.py`, `src/control/steering.py`, `src/hardware/rc_backend.py`, `src/hardware/drive_v2.py` | VERIFIED |
| R02 | Guideline 1 | Complete one full lap in under 60 seconds | Physical multi-lap 90s run `20261229-102453` (~20–24s/lap) & sim `pink_70x100` (`20.2s` at real-car safe throttle; `9.1s` at standard throttle); `docs/FINAL_RESULTS.md` | VERIFIED |
| R03 | Guideline 1 | Remain inside the driving lane | `0` off-track exits across 90s endurance & 9 randomized seeds; continuous in-lane physical run `20261229-102453` (`99.6%` tracking, `0` lost frames) | VERIFIED |
| R04 | Guideline 1 | Support changes in track layout | Validated across 6 distinct tracks: `pink_70x100`, `white_70x100_a`, `white_70x100_b`, `white_45x130`, `practice`, `compact` + `auto`/`dark_on_light`/`light_on_dark` polarity | VERIFIED |
| R05 | Guideline 2a | Detect the lane center in real time | `src/vision/lane_tracker.py` (`~2.0 ms/frame`, `> 200 FPS` CPU, `23.7 FPS` live RTSP); yellow polyline in `src/vision/visualizer.py` | VERIFIED |
| R06 | Guideline 2a | Display required wheel and speed commands | `src/vision/visualizer.py` renders yellow centerline + `wheel=XX.X%` (`50%` straight, `>50%` right) and `speed=YY.Y%` HUD + steering bar | VERIFIED |
| R07 | Guideline 2b | Find or construct a related FPV simulator | Dual simulator in `src/simulation/backends.py` (`LocalSimBackend` + `ExternalBoardSimBackend`) & `simulator.py` | VERIFIED |
| R08 | Guideline 2b | Demonstrate autonomous control in simulation | `src/benchmark/sim_runner.py`, `Start Live Simulator.cmd`, `python -m src.web`; `docs/FINAL_RESULTS.md` | VERIFIED |
| R09 | Guideline 2b | Simulation resembles real FPV video and control | `ExternalBoardSimBackend` renders real board photos with calibrated byte curves, `0.13s` latency, RTSP `YUV420p` 4:2:0 subsampling, and window glare | VERIFIED |
| R10 | Guideline 3 | Maximize completed laps in one minute | Speed scheduling + anticipatory `dash_chain` preview + latency compensation (`src/control/steering.py`, `src/benchmark/tuner.py`) | VERIFIED |
| R11 | Guideline 4 | No human in the driving control loop | Closed-loop autonomous execution in `DrivingPipeline.run()` (`src/pipeline.py`) after startup confirmation | VERIFIED |
| R12 | Guideline 5 | Accessible repository for non-CS students (KISS) | One-click Windows `.cmd` launchers (`Start APEX v2 Car.cmd`, `Start Live Simulator.cmd`, `Start APEX.cmd`), clear `README.md`, web UI | VERIFIED |
| R13 | Requirement 1 | Working live demonstration in class | Verified on physical Wi-Fi FPV car (`172.16.11.1`) in 90s continuous run `20261229-102453`; ready for live TA/class demo | READY FOR CLASS DEMO |
| R14 | Requirement 2 | Simple smartphone web application | `src/web/__main__.py` (mobile-responsive browser dashboard + 6-digit phone pairing + `android/APEX-RC.apk`), verified by `tests/test_web.py` & `tests/test_pairing.py` | VERIFIED |
| R15 | To Do 1 | Create a repository | GitHub repository `https://github.com/tamargord/cartask4` | VERIFIED |
| R16 | To Do 1 | Define the problem and project scope | `README.md` (Problem Statement, Project Goals, Scope, Architecture, KISS Quickstart) | VERIFIED |
| R17 | To Do 2 | Define an SRS document | `docs/SRS.md` | VERIFIED |
| R18 | To Do 3 | Technical review of related simulations | `docs/SIMULATION_REVIEW.md` (Donkey Car, Gym-Duckietown, Webots, F1TENTH vs Custom FPV & Real-Board Simulators) | VERIFIED |
| R19 | To Do 4 | Select or construct the optimal simulation | `src/simulation/backends.py` (`LocalSimBackend` + byte/RTSP-accurate `ExternalBoardSimBackend`), `docs/SIMULATION_REVIEW.md` | VERIFIED |
| R20 | To Do 5 | Closed-loop driving control in simulation | `src/pipeline.py` + `src/control/steering.py`, verified in `tests/test_v2_pipeline.py` and `src/benchmark/sim_runner.py` | VERIFIED |
| R21 | To Do 6 | Overlay lane center, wheel and speed on RC video | `src/vision/visualizer.py`, `overlay.py`, `python -m src.benchmark.sim_runner --videos ... --record ...` (no reverse needed; speed in `[0, 100]%`) | VERIFIED |
| R22 | To Do 7 | Define training and calibration mechanism | `src/benchmark/tuner.py`, `calibrate_camera.py`, `configs/apex_v2_real_car.json`, `docs/FINAL_RESULTS.md` (Section 2) | VERIFIED |
| R23 | To Do 7 | Benchmark the system in simulation | `src/benchmark/sim_runner.py` & `docs/FINAL_RESULTS.md` (Section 3) | VERIFIED |
| R24 | To Do 7 | Benchmark the system on real videos | `src/benchmark/sim_runner.py --videos`, `src/benchmark/compare_detectors.py`, `docs/FINAL_RESULTS.md` (Section 4) | VERIFIED |
| R25 | To Do 8 | Define testing strategy | `docs/TESTING_STRATEGY.md` & 75+ automated tests in `tests/` | VERIFIED |
| R26 | To Do 9 | Perform a set of races | Multiple recorded physical and simulated races documented in `docs/FINAL_RESULTS.md` | VERIFIED |
| R27 | To Do 9 | Record original race video | `SessionLogger` writes unmodified `original.mp4` (`src/recording/session_logger.py`) | VERIFIED |
| R28 | To Do 9 | Record overlay race video | `SessionLogger` writes frame-aligned `overlay.mp4` (`src/recording/session_logger.py`) | VERIFIED |
| R29 | To Do 9 | Generate CSV with time, frame, wheel and speed | `SessionLogger` writes `commands.csv` (`time,frame,wheel,speed,state,confidence,cte`) | VERIFIED |
| R30 | To Do 9 | Preserve original video frame rate in CSV | Verified 1:1 frame alignment (`2,133` rows = `2,133` video frames at native camera FPS) in `tests/test_v2_pipeline.py` & live recordings | VERIFIED |
| R31 | To Do 10 | Perform and record classroom demo | Verified physical car setup & 90s multi-lap recording pipeline ready for live class execution | READY FOR CLASS DEMO |
| R32 | To Do 11 | Document final framework results | `docs/FINAL_RESULTS.md` | VERIFIED |

## 2. Engineering Quality Targets

| ID | Quality Target | Verification Evidence | Status |
|---|---|---|---|
| Q01 | Stable lane-centered driving | `10.9–15.7 mm` mean CTE across all simulated boards; `99.6%` tracking on physical car | VERIFIED |
| Q02 | Anticipatory steering | Ground-plane `dash_chain` heading + `_crossing_push` turn-in (`src/vision/lane_tracker.py`) | VERIFIED |
| Q03 | Adaptive speed before curves | Sight-distance braking + preview/curvature speed scheduling (`src/control/steering.py`) | VERIFIED |
| Q04 | Minimal steering oscillation | Error slew-rate limiter (`max_err_rate`), EMA smoothing, derivative damping, and `_PendingYawEstimator` latency compensation | VERIFIED |
| Q05 | Robust detection under motion blur | Dual horizontal `(19,3)` + vertical `(3,15)` blackhat kernels and gap-opening filter | VERIFIED |
| Q06 | Robust detection under lighting changes | Backlight auto-exposure contrast scaling (`road_luma < 110`), `YUV420p` chroma residual handling, and window glare validation | VERIFIED |
| Q07 | Handle partial lane visibility | Geometric normal-offset single-border `rail_pursuit` + `coast_hold_turn` memory | VERIFIED |
| Q08 | Reject stale camera frames | `SafetySupervisor` `frame_timeout_s = 0.30s` (`src/safety/supervisor.py`, `tests/test_v2_pipeline.py`) | VERIFIED |
| Q09 | Reject stale driving commands | Background 20 Hz UDP heartbeat thread + phone heartbeat timeout (< 1s) | VERIFIED |
| Q10 | Safe communication failure behavior | 10-packet neutral stop burst (`stop_byte = 128`) on exit, exception, or `LOST` cutoff | VERIFIED |
| Q11 | Multi-lap consecutive simulated driving without departure | 4–9 consecutive laps across boards with `0` exits (`docs/FINAL_RESULTS.md`) | VERIFIED |
| Q12 | Generalization to unseen layouts & disturbances | 9/9 randomized disturbance seeds (`0` exits) across pink and white board geometries | VERIFIED |
| Q13 | Repeatable hardware calibration | JSON-driven `CarModelConfig` (`configs/apex_v2_real_car.json`) | VERIFIED |
| Q14 | Measure end-to-end control latency | Measured per-step latency (`~1.5–2.2 ms` CPU) logged in `RunMetrics` and web HUD | VERIFIED |
| Q15 | Independent video and control transmission loops | Background RTSP reader (`NewestFrameGrabber`) decoupled from 20 Hz UDP sender (`PhysicalCarBackend`) | VERIFIED |

## 3. Final Submission Audit

- [x] Review the original assignment document (`Ex4: The Amazing Race`) line by line.
- [x] Verify every mandatory requirement (`Guidelines 1–5`, `Requirements 1–2`, `To Do 1–11`).
- [x] Link requirements to implementation files (`src/`, `configs/`, `docs/`).
- [x] Link requirements to automated tests (`tests/test_v2_pipeline.py`, `tests/test_web.py`, etc.).
- [x] Confirm physical and simulated race recordings produce `original.mp4`, `overlay.mp4`, and `commands.csv`.
- [x] Confirm CSV files match their original videos 1:1 at native frame rate.
- [x] Verify smartphone web application functionality (`src/web`, `tests/test_web.py`, `android/APEX-RC.apk`).
- [x] Verify physical autonomous driving (`90.04s` continuous multi-lap run `20261229-102453`, `99.6%` tracking, `0` lost frames).
- [x] Confirm `README.md` setup and KISS execution instructions.
- [x] Document physical hardware asymmetries and limitations honestly in `docs/FINAL_RESULTS.md`.
- [x] Confirm clean final GitHub repository state.
