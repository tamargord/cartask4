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

## 10. Final Implementation & Sim-to-Real Validation

Both closed-loop FPV simulation environments are implemented natively inside this repository:

- **`LocalSimBackend` (`src/simulation/backends.py` & `simulator.py`)**: Lightweight OpenCV perspective pinhole camera and kinematic bicycle model supporting `practice` and `compact` oval circuits as well as live smartphone/web dashboard streaming (`python -m src.web`).
- **`BoardSimBackend` (`src/simulation/board.py`)**: Analytical $C^1$-continuous poster-board simulator generating physical-scale `70 x 100 cm` 6-turn C-hairpin circuits (`pink_70x100`, `white_70x100` — including two tight `R = 10 cm` 180-degree hairpins and two `90`-degree left inner turns) and a narrow `45 x 130 cm` course (`white_45x130`) over a tiled room floor. It models byte-quantized throttle response (`bytes 144..148`), steering scrub drag, asymmetric turning curvature (`7.0 m^-1` left vs `10.4 m^-1` right), `0.13 s` actuation lag, RTSP H.264 `YUV420p` (`4:2:0`) chroma subsampling, window glare, and seeded random disturbances.
- **Strict Blindfold Contract**: Ground-truth vehicle pose and spline coordinates are restricted exclusively to lap timing and lane-containment scoring; the `DrivingPipeline` receives only raw BGR camera images.

See [FINAL_RESULTS.md](FINAL_RESULTS.md) for complete benchmark tables and real-car telemetry comparisons.
