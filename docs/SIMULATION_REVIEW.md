# Technical Simulation Review

## 1. Objective

Select or construct an FPV driving simulator that
supports autonomous RC car racing and resembles
the physical vehicle and instructor-provided track.

## 2. Evaluation Criteria

- FPV camera support.
- Closed-loop autonomous control.
- Steering and throttle compatibility.
- Track customization.
- Camera configuration.
- Reproducible experiments.
- Performance measurement.
- Installation and integration complexity.
- Simulation-to-real adaptability.

## 3. Existing Solutions

### 3.1 Donkey Car Simulator

Donkey Car provides a Unity-based simulation
environment for autonomous miniature vehicles.
It supports simulated camera input and steering
and throttle commands.

Advantages:
- Designed for small autonomous vehicles.
- Supports camera-based control.
- Provides racing environments.

Limitations for this project:
- Requires integration with an external simulator.
- Requires adaptation to the instructor's track.
- Hardware response may differ from our RC car.

Reference:
https://docs.donkeycar.com/guide/simulator/

### 3.2 Gym-Duckietown

Gym-Duckietown supports camera-based navigation,
lane-following tasks and environmental randomization.

Advantages:
- Suitable for lane detection experiments.
- Supports configurable environments.
- Supports robustness testing.

Limitations for this project:
- Uses differential-drive vehicle dynamics.
- Road appearance differs from the target race track.
- Requires adaptation to our vehicle control model.

Reference:
https://docs.duckietown.com/ente/devmanual-software/intermediate/simulation/index.html

### 3.3 Webots

Webots is a general robotics simulation platform.

Advantages:
- Supports detailed simulation environments.
- Provides configurable robotic models and sensors.
- Supports physical modeling.

Limitations for this project:
- Higher expected configuration complexity.
- Requires construction of a dedicated race environment.
- Additional simulator integration is required.

Reference:
https://www.cyberbotics.com/doc/guide/installation-procedure

## 4. Proposed Custom FPV Simulator

The proposed solution is a lightweight simulator
implemented using Python, NumPy and OpenCV.

It will include:

- Configurable closed-loop race tracks.
- Perspective FPV camera rendering.
- Vehicle position and heading updates.
- Configurable steering and throttle response.
- Vehicle dynamics and control latency modeling.
- Lane departure detection.
- Lap counting and timing.
- Camera noise and motion blur.
- Configurable lighting conditions.
- Repeatable benchmark scenarios.

## 5. Preliminary Comparison

| Criterion | Donkey | Duckietown | Webots | Custom |
|---|---|---|---|---|
| FPV control | Supported | Supported | Configurable | Planned |
| Track adaptation | Required | Required | Required | Direct |
| Vehicle model control | Configurable | Different model | Configurable | Full design control |
| Integration effort | Medium | Medium | High | Low initial dependencies |
| Hardware calibration | Required | Required | Required | Required |

Integration effort estimates are preliminary
engineering judgments, not measured results.

## 6. Preliminary Selection

The custom FPV simulator is selected as the
initial development approach because it allows
direct customization of the track appearance,
camera geometry and vehicle response.

The selection is conditional on successful
implementation and validation.

## 7. Closed-Loop Architecture

The simulator generates a camera frame.

The same perception and autonomous driving
controller used by the physical vehicle processes
the frame and produces steering and speed commands.

The simulator applies these commands to update
the vehicle state and generate the next frame.

The autonomous controller shall not receive
ground-truth vehicle positions or track geometry.

Ground-truth information shall only be used for
simulation evaluation and benchmarking.

## 8. Simulation-to-Real Validation

The simulator shall be compared against real FPV
videos and physical calibration measurements.

Validation will consider:

- Camera perspective.
- Lane appearance and markings.
- Track curvature.
- Steering response.
- Turning radius.
- Throttle response.
- Control latency.
- Motion blur.
- Lane departure behavior.

Unknown physical parameters will be calibrated
when the RC car is available.

## 9. Acceptance Criteria

- Autonomous driving operates in a closed loop.
- The controller processes simulated FPV images.
- Steering and speed affect vehicle motion.
- The simulator supports multiple track layouts.
- Lap times and lane departures are measurable.
- The simulation supports repeatable experiments.
- Similarity to real FPV footage is documented.

## 10. Final Implementation & Sim-to-Real Validation Status

Both simulation tiers have been implemented and empirically validated in `src/simulation/backends.py` and `src/benchmark/sim_runner.py`:

1. **Built-in Lightweight FPV Simulator (`LocalSimBackend` / `simulator.py`)**:
   - Zero-external-dependency OpenCV perspective pinhole camera + kinematic bicycle model supporting `practice` and `compact` closed-loop tracks, live web/smartphone streaming (`python -m src.web`), and deterministic CI checks.
2. **Real-Board High-Fidelity Sim-to-Real Simulator (`ExternalBoardSimBackend`)**:
   - Projects perspective FPV camera views directly from overhead photographs of the physical `70 x 100 cm` pink and white poster-board tracks (`pink_70x100`, `white_70x100_a`, `white_70x100_b`) and `45 x 130 cm` long white track (`white_45x130`).
   - Incorporates empirically calibrated hardware physics (`--real-car-physics`: steering center byte `108`, asymmetric left/right spans `58 / 86` yielding `R_min = 14.3 cm / 9.6 cm`, empirical floor throttle curve `bytes 144..148`, and `0.13 s` actuation latency), **RTSP H.264 `YUV420p` (`4:2:0`) chroma subsampling** (`--rtsp-fidelity`), **specular window glare** (`--window-glare`), and **randomized spawn/lighting/noise disturbances** (`--randomize`).

### Measured Validation Summary

- **Closed-Loop Simulation (90s endurance with byte physics + `YUV420p` + glare)**: `0` off-track exits across `pink_70x100` (`4.37` laps, `13.4 mm` mean CTE, `100.0%` tracking), `white_70x100_a` (`4.21` laps, `15.7 mm` mean CTE, `99.8%` tracking), `white_45x130` (`5.90` laps, `0.00 s` wheel-over-line, `10.9 mm` mean CTE, `100.0%` tracking), and `9/9` randomized seeds (`0` exits).
- **Sim-to-Real Physical Transfer**: Deploying the simulator-verified `configs/apex_v2_real_car.json` configuration directly onto the physical Wi-Fi RC car achieved **90.04 seconds of continuous autonomous multi-lap driving (`2,133` frames at `23.7 FPS`, `99.6%` tracking, `0` lost frames)** on the physical `70 x 100 cm` pink track. Full benchmark tables are documented in [FINAL_RESULTS.md](FINAL_RESULTS.md).
