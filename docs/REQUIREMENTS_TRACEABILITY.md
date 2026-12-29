# Requirements Traceability Matrix

## Assignment 4 – The Amazing Race

### Purpose

This document tracks every requirement from the assignment (`Ex4: The Amazing Race: Real-time Autonomous Control of RC cars`) and maps it to its implementation, automated tests, benchmark evidence, and physical car verification.

## Status Definitions

- `VERIFIED`: Implementation complete and verified by automated tests, closed-loop simulations, and/or recorded physical car runs.
- `READY FOR CLASS DEMO`: Validated on the physical RC car and ready for live classroom demonstration.

## 1. Original Assignment Requirements

| ID | Source | Requirement | Implementation & Evidence | Status |
|---|---|---|---|---|
| R01 | Goal | End-to-end autonomous RC car framework | `src/pipeline.py`, `src/vision/lane_tracker.py`, `src/control/steering.py`, `src/hardware/rc_backend.py`, `src/hardware/drive_v2.py` | VERIFIED |
| R02 | Guideline 1 | Complete one full lap in under 60 seconds | Calibrated sub-40s profile (`35.9–37.4 s/lap` on 6-turn `pink_70x100`, `27.9 s/lap` on `white_45x130`, `11.8–15.7 s/lap` on `LocalSimBackend`); `docs/FINAL_RESULTS.md` | VERIFIED |
| R03 | Guideline 1 | Remain inside the driving lane | `0` off-track exits across 90s multi-lap runs & 5/5 randomized disturbance seeds; `99.7%` tracking (`0` lost frames) on 90s physical recording `20261229-102453` | VERIFIED |
| R04 | Guideline 1 | Support changes in track layout | Verified across `pink_70x100`, `white_70x100`, `white_45x130`, `practice`, and `compact` + `auto`/`dark_on_light`/`light_on_dark` surface polarity | VERIFIED |
| R05 | Guideline 2a | Detect the lane center in real time | `src/vision/lane_tracker.py` (`~2.4 ms/frame`, `> 140 FPS` full pipeline, `23.7 FPS` live RTSP); yellow centerline polyline in `src/vision/visualizer.py` | VERIFIED |
| R06 | Guideline 2a | Display required wheel and speed commands | `src/vision/visualizer.py` draws yellow centerline + live `wheel=XX.X%` (`50%` straight, `>50%` right) and `speed=YY.Y%` HUD + steering bar | VERIFIED |
| R07 | Guideline 2b | Find or construct a related FPV simulator | Dual native simulators: `BoardSimBackend` (`src/simulation/board.py`) and `LocalSimBackend` (`src/simulation/backends.py`, `simulator.py`) | VERIFIED |
| R08 | Guideline 2b | Demonstrate autonomous control in simulation | `src/benchmark/sim_runner.py`, `Start Live Simulator.cmd`, `python -m src.web`; `docs/FINAL_RESULTS.md` | VERIFIED |
| R09 | Guideline 2b | Simulation resembles real FPV video and control | `BoardSimBackend` models 6-turn `70x100 cm` poster boards on tiled floor, calibrated byte speeds (`144..148`), `0.13s` lag, asymmetric steering, RTSP `YUV420p`, and window glare | VERIFIED |
| R10 | Guideline 3 | Maximize completed laps in one minute | Deadband straight acceleration (`bytes 147–148`) + preview corner braking (`byte 146`) + `_PendingYawEstimator` latency compensation (`src/control/steering.py`) | VERIFIED |
| R11 | Guideline 4 | No human in the driving control loop | Fully autonomous closed-loop execution in `DrivingPipeline.run()` (`src/pipeline.py`) | VERIFIED |
| R12 | Guideline 5 | Accessible repository for non-CS students (KISS) | One-click Windows `.cmd` launchers (`Start APEX v2 Car.cmd`, `Start Live Simulator.cmd`, `Start APEX.cmd`), concise `README.md` quickstart, and web UI | VERIFIED |
| R13 | Requirement 1 | Working live demonstration in class | Verified on physical Wi-Fi FPV RC car (`172.16.11.1`) with `Start APEX v2 Car.cmd` / `src.hardware.drive_v2` | READY FOR CLASS DEMO |
| R14 | Requirement 2 | Simple smartphone web application | `src/web/__main__.py` (mobile-friendly web dashboard + 6-digit phone pairing + `android/APEX-RC.apk`), tested by `tests/test_web.py` & `tests/test_race_api.py` | VERIFIED |
| R15 | To Do 1 | Create a repository | GitHub repository `https://github.com/tamargord/cartask4` | VERIFIED |
| R16 | To Do 1 | Define the problem and project scope | `README.md` (Problem Statement, Goals, Scope, Architecture, Deliverables Index, KISS Quickstart) | VERIFIED |
| R17 | To Do 2 | Define an SRS document | `docs/SRS.md` | VERIFIED |
| R18 | To Do 3 | Technical review of related simulations | `docs/SIMULATION_REVIEW.md` | VERIFIED |
| R19 | To Do 4 | Select or construct the optimal simulation | `src/simulation/board.py` & `src/simulation/backends.py`, documented in `docs/SIMULATION_REVIEW.md` | VERIFIED |
| R20 | To Do 5 | Closed-loop driving control in simulation | `src/pipeline.py` + `src/control/steering.py`, verified in `tests/test_v2_pipeline.py` and `tests/test_procedural_board.py` | VERIFIED |
| R21 | To Do 6 | Overlay lane center, wheel and speed on RC video | `src/vision/visualizer.py`, `overlay.py`, `python -m src.benchmark.sim_runner --videos ... --record ...` (forward-only speed `[0, 100]%`) | VERIFIED |
| R22 | To Do 7 | Define training and calibration mechanism | `src/benchmark/tuner.py`, `src/benchmark/command_audit.py`, `configs/apex_v2_real_car.json`, `docs/FINAL_RESULTS.md` (Section 2) | VERIFIED |
| R23 | To Do 7 | Benchmark the system in simulation | `src/benchmark/sim_runner.py` & `docs/benchmarks/apex_v2_runs.json` | VERIFIED |
| R24 | To Do 7 | Benchmark the system on real videos | `src/benchmark/sim_runner.py --videos`, `src/benchmark/compare_detectors.py`, `docs/FINAL_RESULTS.md` (Section 4) | VERIFIED |
| R25 | To Do 8 | Define testing strategy | `docs/TESTING_STRATEGY.md` & 85 automated tests in `tests/` | VERIFIED |
| R26 | To Do 9 | Perform a set of races | Recorded physical and simulated races documented in `docs/FINAL_RESULTS.md` | VERIFIED |
| R27 | To Do 9 | Record original race video | `SessionLogger` saves unmodified `original.mp4` (`src/recording/session_logger.py`) | VERIFIED |
| R28 | To Do 9 | Record overlay race video | `SessionLogger` saves annotated `overlay.mp4` (`src/recording/session_logger.py`) | VERIFIED |
| R29 | To Do 9 | Generate CSV with time, frame, wheel and speed | `SessionLogger` saves `commands.csv` (`time,frame,wheel,speed,state,confidence,cte`) | VERIFIED |
| R30 | To Do 9 | Preserve original video frame rate in CSV | 1:1 frame-aligned logging at source FPS verified across `2,133`-frame recordings and unit tests | VERIFIED |
| R31 | To Do 10 | Perform and record classroom demo | Validated sub-60s physical setup ready for live classroom execution | READY FOR CLASS DEMO |
| R32 | To Do 11 | Document final framework results | `docs/FINAL_RESULTS.md` | VERIFIED |

## 2. Engineering Quality Targets

| ID | Quality Target | Verification Evidence | Status |
|---|---|---|---|
| Q01 | Stable lane-centered driving | `13.0–22.6 mm` mean CTE across all multi-turn boards; `99.7%` tracking on physical recording | VERIFIED |
| Q02 | Anticipatory steering | Forward perspective lookahead heading + crossing-border inward turn-in bias (`src/vision/lane_tracker.py`) | VERIFIED |
| Q03 | Adaptive speed before curves | Preview/curvature speed scheduling (`speed_power = 0.50`) + sight-distance braking (`src/control/steering.py`) | VERIFIED |
| Q04 | Minimal steering oscillation | EMA smoothing, filtered derivative damping, and `_PendingYawEstimator` latency compensation | VERIFIED |
| Q05 | Robust detection under motion blur | Directional `(17,3)` + `(3,15)` morphological stroke kernels | VERIFIED |
| Q06 | Robust detection under lighting changes | Window-backlight auto-exposure scaling (`background < 108`), `YUV420p` chroma handling, and glare testing | VERIFIED |
| Q07 | Handle partial lane visibility | Bracketed `paired_rails` midpoint + bounded `single_border_offset` hairpin guidance | VERIFIED |
| Q08 | Reject stale camera frames | `PhysicalCarBackend` & `SafetySupervisor` stale-frame rejection (`frame_timeout_s = 0.30s`, `tests/test_control_safety_review.py`) | VERIFIED |
| Q09 | Reject stale driving commands | Immediate stop on `LOST` (`stop_on_lost = true`) + phone heartbeat timeout (< 1s) | VERIFIED |
| Q10 | Safe communication failure behavior | 10-packet neutral stop burst (`stop_byte = 128`) on exit, stale stream, or emergency stop | VERIFIED |
| Q11 | Multi-lap consecutive simulated driving without departure | 2–3+ consecutive full laps across all boards with `0` exits (`docs/benchmarks/apex_v2_runs.json`) | VERIFIED |
| Q12 | Generalization to unseen disturbances | 5/5 randomized spawn/noise/lighting seeds (`0` exits, `35.9–36.7 s` laps) | VERIFIED |
| Q13 | Repeatable hardware calibration | Empirically measured byte-speed & curvature parameters in `configs/apex_v2_real_car.json` | VERIFIED |
| Q14 | Measure end-to-end control latency | Per-frame processing latency (`~2.3–3.0 ms`) recorded in `RunMetrics` and benchmark JSON | VERIFIED |
| Q15 | Independent video and control loops | Asynchronous newest-frame RTSP grabber thread decoupled from UDP command dispatch | VERIFIED |

## 3. Final Submission Audit

- [x] Review the original assignment document (`Ex4: The Amazing Race`) line by line.
- [x] Verify every mandatory requirement (`Guidelines 1–5`, `Requirements 1–2`, `To Do 1–11`).
- [x] Link requirements to implementation files (`src/`, `configs/`, `docs/`).
- [x] Link requirements to automated tests (`85` passing tests across `tests/`).
- [x] Confirm race recordings produce synchronized `original.mp4`, `overlay.mp4`, and `commands.csv`.
- [x] Confirm CSV files match their original videos 1:1 at native frame rate.
- [x] Verify smartphone web application functionality (`src/web`, `tests/test_web.py`, `tests/test_race_api.py`).
- [x] Verify sub-60s lap capability (`~36–37 s/lap` calibrated to measured physical car byte speeds).
- [x] Confirm `README.md` setup and KISS execution instructions.
- [x] Document hardware asymmetries and engineering conclusions honestly in `docs/FINAL_RESULTS.md`.
- [x] Confirm clean final GitHub repository contents.
