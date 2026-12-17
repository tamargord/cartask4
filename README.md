# The Amazing Race – Autonomous RC Car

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

## Reference Material

Starter RC car communication framework:

https://github.com/naomital/my-car-control

## Development Status

The project is currently under development.

Physical driving performance and simulation results have not yet been validated.

## Authors

- Avigail Keinan
- Tamar
