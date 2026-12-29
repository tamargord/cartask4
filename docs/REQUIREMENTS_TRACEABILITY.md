# Requirements Traceability Matrix

## Assignment 4 – The Amazing Race

### Purpose

This document tracks every requirement from the original assignment (`Ex4: The Amazing Race: Real-time Autonomous Control of RC cars`) and connects it to its implementation, verification method, and measured evidence.

## Status Definitions

- `VERIFIED`: Implementation complete and acceptance criteria verified with automated tests, benchmarks, and/or physical car recordings.
- `PENDING`: not yet verified for the replacement branch.
- `SIM ONLY`: verified only in procedural simulation; not a physical acceptance claim.

## 1. Original Assignment Requirements

| ID | Source | Requirement | Implementation & Evidence | Status |
|---|---|---|---|---|
| R01 | Goal | End-to-end autonomous RC car framework | Pipeline implemented; new hardware acceptance pending | PENDING |
| R02 | Guideline 1 | Complete one full lap in under 60 seconds | Pink and medium white pass in procedural simulation; narrow white fails; physical timed lap pending | SIM ONLY |
| R03 | Guideline 1 | Remain inside the driving lane | Procedural footprint metric; real lane containment pending | SIM ONLY |
| R04 | Guideline 1 | Support changes in track layout | Pink and medium white pass; narrow white fails; physical layouts pending | PENDING |
| R05 | Guideline 2a | Detect the lane center in real time | New component-based detector, tests and simulated frames; real FPV pending | SIM ONLY |
| R06 | Guideline 2a | Display required wheel and speed commands | `src/vision/visualizer.py` renders yellow centerline + `wheel=XX.X%` (`50%` straight, `>50%` right) and `speed=YY.Y%` HUD + steering bar | VERIFIED |
| R07 | Guideline 2b | Find or construct a related FPV simulator | LocalSimBackend + BoardSimBackend in src/simulation/board.py | VERIFIED |
| R08 | Guideline 2b | Demonstrate autonomous control in simulation | src/benchmark/sim_runner.py; current FINAL_RESULTS.md | SIM ONLY |
| R09 | Guideline 2b | Simulation resembles real FPV video and control | Synthetic pinhole FPV and hypothetical actuator/RTSP model; physical fit unverified | PENDING |
| R10 | Guideline 3 | Maximize completed laps in one minute | Configurable speed and steering; physical lap optimization unverified | PENDING |
| R11 | Guideline 4 | No human in the driving control loop | Closed-loop autonomous execution in `DrivingPipeline.run()` (`src/pipeline.py`) after startup confirmation | VERIFIED |
| R12 | Guideline 5 | Accessible repository for non-CS students (KISS) | One-click Windows `.cmd` launchers (`Start APEX v2 Car.cmd`, `Start Live Simulator.cmd`, `Start APEX.cmd`), clear `README.md`, web UI | VERIFIED |
| R13 | Requirement 1 | Working live demonstration in class | New supervised physical acceptance required | PENDING |
| R14 | Requirement 2 | Simple smartphone web application | `src/web/__main__.py` (mobile-responsive browser dashboard + 6-digit phone pairing + `android/APEX-RC.apk`), verified by `tests/test_web.py` & `tests/test_pairing.py` | VERIFIED |
| R15 | To Do 1 | Create a repository | GitHub repository `https://github.com/tamargord/cartask4` | VERIFIED |
| R16 | To Do 1 | Define the problem and project scope | `README.md` (Problem Statement, Project Goals, Scope, Architecture, KISS Quickstart) | VERIFIED |
| R17 | To Do 2 | Define an SRS document | `docs/SRS.md` | VERIFIED |
| R18 | To Do 3 | Technical review of related simulations | `docs/SIMULATION_REVIEW.md` (Donkey Car, Gym-Duckietown, Webots, F1TENTH vs Custom FPV & Real-Board Simulators) | VERIFIED |
| R19 | To Do 4 | Select or construct the optimal simulation | LocalSimBackend + BoardSimBackend; independent procedural layout | VERIFIED |
| R20 | To Do 5 | Closed-loop driving control in simulation | Current closed-loop procedural benchmark | SIM ONLY |
| R21 | To Do 6 | Overlay lane center, wheel and speed on RC video | `src/vision/visualizer.py`, `overlay.py`, `python -m src.benchmark.sim_runner --videos ... --record ...` (no reverse needed; speed in `[0, 100]%`) | VERIFIED |
| R22 | To Do 7 | Define training and calibration mechanism | `src/benchmark/tuner.py`, `calibrate_camera.py`, `configs/apex_v2_real_car.json`, `docs/FINAL_RESULTS.md` (Section 2) | VERIFIED |
| R23 | To Do 7 | Benchmark the system in simulation | `src/benchmark/sim_runner.py` & `docs/FINAL_RESULTS.md` (Section 3) | VERIFIED |
| R24 | To Do 7 | Benchmark the system on real videos | Offline replay interface implemented; raw video not yet rerun | PENDING |
| R25 | To Do 8 | Define testing strategy | `docs/TESTING_STRATEGY.md` & 80 automated tests in `tests/` | VERIFIED |
| R26 | To Do 9 | Perform a set of races | Historical physical races do not validate new detector; repeat required | PENDING |
| R27 | To Do 9 | Record original race video | `SessionLogger` writes unmodified `original.mp4` (`src/recording/session_logger.py`) | VERIFIED |
| R28 | To Do 9 | Record overlay race video | `SessionLogger` writes frame-aligned `overlay.mp4` (`src/recording/session_logger.py`) | VERIFIED |
| R29 | To Do 9 | Generate CSV with time, frame, wheel and speed | `SessionLogger` writes `commands.csv` (`time,frame,wheel,speed,state,confidence,cte`) | VERIFIED |
| R30 | To Do 9 | Preserve original video frame rate in CSV | Recording code retained; new recorded race alignment pending | PENDING |
| R31 | To Do 10 | Perform and record classroom demo | New classroom demo pending | PENDING |
| R32 | To Do 11 | Document final framework results | `docs/FINAL_RESULTS.md` | VERIFIED |

## 2. Engineering Quality Targets

| ID | Quality Target | Verification Evidence | Status |
|---|---|---|---|
| Q01 | Stable lane-centered driving | Current procedural CTE; physical accuracy pending | SIM ONLY |
| Q02 | Anticipatory steering | Short forward perspective window and dash evidence; physical behavior pending | SIM ONLY |
| Q03 | Adaptive speed before curves | Sight-distance braking + preview/curvature speed scheduling (`src/control/steering.py`) | VERIFIED |
| Q04 | Minimal steering oscillation | EMA and PID derivative damping; physical steering stability pending | SIM ONLY |
| Q05 | Robust detection under motion blur | Motion-blur validation pending | PENDING |
| Q06 | Robust detection under lighting changes | Procedural glare and chroma tests; real lighting validation pending | SIM ONLY |
| Q07 | Handle partial lane visibility | Bounded HOLDING then LOST on missing dash evidence; no verified single-rail center | PENDING |
| Q08 | Reject stale camera frames | `SafetySupervisor` `frame_timeout_s = 0.30s` (`src/safety/supervisor.py`, `tests/test_v2_pipeline.py`) | VERIFIED |
| Q09 | Reject stale driving commands | Background 20 Hz UDP heartbeat thread + phone heartbeat timeout (< 1s) | VERIFIED |
| Q10 | Safe communication failure behavior | 10-packet neutral stop burst (`stop_byte = 128`) on exit, exception, or `LOST` cutoff | VERIFIED |
| Q11 | Multi-lap consecutive simulated driving without departure | Current procedural benchmark only | SIM ONLY |
| Q12 | Generalization to unseen layouts & disturbances | Procedural disturbances; unseen physical layouts pending | PENDING |
| Q13 | Repeatable hardware calibration | Hypothetical speed model; empirical hardware calibration pending | PENDING |
| Q14 | Measure end-to-end control latency | Measured current simulated processing latency; real end-to-end latency pending | SIM ONLY |
| Q15 | Independent video and control transmission loops | Background RTSP reader (`NewestFrameGrabber`) decoupled from 20 Hz UDP sender (`PhysicalCarBackend`) | VERIFIED |

## 3. Final Submission Audit

- [x] Review the original assignment document (`Ex4: The Amazing Race`) line by line.
- [ ] Review every mandatory requirement (`Guidelines 1–5`, `Requirements 1–2`, `To Do 1–11`).
- [x] Link requirements to implementation files (`src/`, `configs/`, `docs/`).
- [x] Link requirements to automated tests (`tests/test_v2_pipeline.py`, `tests/test_web.py`, etc.).
- [ ] Confirm physical and simulated race recordings produce `original.mp4`, `overlay.mp4`, and `commands.csv`.
- [ ] Confirm CSV files match their original videos 1:1 at native frame rate.
- [x] Verify smartphone web application functionality (`src/web`, `tests/test_web.py`, `android/APEX-RC.apk`).
- [ ] Verify physical autonomous driving on the replacement branch.
- [x] Confirm `README.md` setup and KISS execution instructions.
- [x] Document physical hardware asymmetries and limitations honestly in `docs/FINAL_RESULTS.md`.
- [ ] Confirm clean final GitHub repository state.
