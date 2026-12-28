# Software Requirements Specification (SRS)

## The Amazing Race – Autonomous RC Car

**Course:** Introduction to Software Engineering  
**Institution:** Ariel University  
**Assignment:** 4  
**Version:** 1.1
**Status:** Simulation evaluated. Physical acceptance pending.

### Autonomous race acceptance

The shared race runner shall use only camera frames, timestamps and calibration for control. Simulator position and track coordinates shall be restricted to rendering and scoring. Adaptive Pure Pursuit is primary. PD is the baseline. Both shall use fitted boundaries, bounded single-edge recovery, confidence gating and rate-limited steering and speed.

Every interactive race shall archive synchronized source video, annotated video, command CSV, configuration and result summary. Physical lap counts require a validated camera-visible gate. Missing physical measurements shall remain unknown. A pass requires a complete unassisted physical lap under 60 seconds, independent review of full-body containment and no restarts. Compare additional clean laps only after passing this criterion.

The watchdog shall expire forward commands on stale input, controller failure, timeout or cancellation and attempt neutral transmission. Bench tests must verify receiver behaviour on complete radio loss. UDP transmission alone cannot establish delivery. The dashboard shall support emergency stop, owner heartbeat, settings and authenticated downloads.

See the [calibration and test procedure](AUTONOMY.md) and [benchmark records](benchmarks/benchmark.json).

---

## 1. Introduction

### 1.1 Purpose

This document defines the functional and non-functional
requirements of an autonomous driving framework for a
miniature FPV RC car.

### 1.2 Project Objective

The system shall autonomously navigate a racing track
using real-time camera input and complete as many
successful laps as possible within 60 seconds without
leaving the lane.

The minimum acceptance criterion is one complete lap
in less than 60 seconds without leaving the lane.

### 1.3 Scope

The framework includes computer vision, autonomous
driving, physical car communication, FPV simulation,
performance evaluation, recording, testing and a
smartphone-friendly web application.

---

## 2. System Overview

The system receives frames from a physical FPV camera,
recorded video or simulated camera.

A perception component estimates the lane center and
road geometry. A driving controller computes steering
and speed commands. A safety component validates
the commands before execution.

The simulator and physical car shall share the same
core perception and control components.

---

## 3. Functional Requirements

### FR-01: Video Acquisition

The system shall receive and process real-time video
from the physical RC car camera.

### FR-02: Recorded Video Processing

The system shall support processing recorded FPV videos
for development, calibration and benchmarking.

### FR-03: Lane Detection

The system shall detect the current driving lane and
estimate its centerline in real time.

### FR-04: Curve Detection

The system shall estimate upcoming road curvature
to support anticipatory steering and speed control.

### FR-05: Steering Control

The system shall automatically compute steering commands
based on lane geometry, vehicle position and heading.

### FR-06: Adaptive Speed Control

The system shall automatically adjust forward speed
according to road curvature, lane deviation and
perception confidence.

Reverse driving is not required.

### FR-07: Autonomous Operation

The system shall control the vehicle without human
steering or throttle intervention during a race.

### FR-08: Physical Car Communication

The system shall communicate with the RC car using
its supported WiFi control protocol.

The starter implementation uses UDP control packets
and an RTSP video stream.

Hardware-specific parameters shall be configurable.

### FR-09: FPV Simulation

The system shall provide or integrate a closed-loop
driving simulator resembling the real car's FPV camera,
steering, throttle and track behavior.

The simulated vehicle shall respond to the autonomous
controller's commands and generate updated camera input.

### FR-10: Video Overlay

The system shall display:

- Estimated lane centerline.
- Required Wheel command.
- Required Speed command.

Additional diagnostic information may include detection
confidence, processing latency and safety state.

### FR-11: Original Video Recording

The system shall record the original video during
race experiments.

### FR-12: Annotated Video Recording

The system shall record an overlay video corresponding
to the original recorded video.

### FR-13: CSV Command Logging

The system shall generate a CSV file containing:

- time
- frame
- wheel
- speed

The CSV shall contain one aligned record for each
original recorded video frame, preserving the source
video timing.

Frame-aligned logging shall remain independent of the
hardware command transmission frequency.

### FR-14: Training and Calibration

The system shall provide a repeatable mechanism for
calibrating and optimizing perception and control
parameters using simulation and real FPV videos.

Calibration and evaluation datasets shall be separated.

### FR-15: Benchmarking

The system shall provide repeatable performance
benchmarks for simulation and real video processing.

### FR-16: Smartphone Web Application

The system shall provide a simple web-based application
accessible from a smartphone.

The interface shall support:

- Connection and system status.
- Live camera visualization.
- Autonomous race start and stop.
- Steering and speed visualization.
- Safety alerts.
- Race progress and performance information.

### FR-17: Safety Supervisor

The system shall request a safe stop when:

- Video input becomes unavailable or stale.
- Lane detection becomes unreliable.
- Control commands become stale.
- A critical processing error occurs.
- The user requests an emergency stop.

Communication loss behavior shall be verified on
the physical car.

### FR-18: Race Execution

The system shall support autonomous timed race sessions
of 60 seconds and record the corresponding results.

### FR-19: Race Performance

The physical car shall complete at least one full lap
in less than 60 seconds without leaving the lane.

The optimization objective is to maximize successful
laps within one minute.

### FR-20: Track Generalization

The system shall support changes in track geometry
without relying exclusively on a memorized route.

---

## 4. Non-Functional Requirements

### NFR-01: Real-Time Performance

Video processing and control shall operate with
sufficient responsiveness for stable autonomous driving.

Processing latency and effective frame rate shall
be measured during experiments.

### NFR-02: Reliability

The system shall handle invalid frames, temporary
video interruptions and unexpected runtime errors.

### NFR-03: Usability

The system shall follow the KISS principle and be
accessible to students without a computer science
background.

### NFR-04: Maintainability

The software shall use modular, object-oriented
components with clearly defined responsibilities.

### NFR-05: Configurability

Camera, network, steering, throttle and controller
parameters shall be configurable without changing
the core application logic.

### NFR-06: Reproducibility

Dependencies, setup instructions, configurations
and benchmark procedures shall be documented.

### NFR-07: Testability

Core software components shall support independent
automated testing without requiring the physical car.

### NFR-08: Stability

The controller should minimize unnecessary steering
oscillations and abrupt changes in speed.

---

## 5. Performance Metrics

The evaluation framework shall measure relevant
metrics, including:

- Successful laps per minute.
- Lap completion time.
- Number of lane departures.
- Lane-center estimation error on annotated frames.
- Lateral deviation where measurable.
- Steering oscillation.
- Processing frame rate.
- Frame-to-command latency.
- Safety stop events.
- Recording and CSV alignment completeness.

Metrics requiring physical measurements shall not
be reported as verified until measured.

---

## 6. Internal Engineering Targets

These are additional project quality targets,
not mandatory numerical thresholds from the assignment.

- Complete ten consecutive simulated laps without
  leaving the lane.
- Evaluate the system on unseen FPV videos.
- Test sharp left and right curves and S-curves.
- Test partial lane visibility and motion blur.
- Test communication interruptions.
- Reduce steering oscillations.
- Optimize speed only after stable driving is achieved.

Numerical latency and controller targets shall be
refined after hardware calibration.

---

## 7. Acceptance Criteria

The assignment shall be considered ready for submission
only after the following have been verified:

- The physical car completes the required autonomous lap.
- The closed-loop FPV simulator demonstrates autonomous
  driving.
- Real-time lane center and control overlays work.
- The smartphone web application is functional.
- Training and benchmark mechanisms are documented.
- The testing strategy is documented and executed.
- Multiple race experiments are recorded.
- Original videos, overlay videos and frame-aligned
  CSV files are available.
- The system is demonstrated and recorded in class.
- The final framework results are documented.

---

## 8. Constraints and Open Issues

- The physical car is currently available to one
  team member.
- Camera latency and physical steering response
  have not yet been measured.
- Hardware steering and throttle ranges require
  empirical calibration.
- Firmware behavior during connection loss must
  be verified.
- Final simulator selection is pending a technical
  comparison.
- Race performance has not yet been validated.

---

## 9. Verification Strategy

Requirements shall be verified through:

- Unit tests.
- Integration tests.
- Recorded video evaluation.
- Closed-loop simulation experiments.
- Physical hardware calibration.
- Physical race experiments.
- Manual usability testing.
- Requirements traceability review.

The detailed testing strategy and traceability matrix
shall be maintained in separate project documents.

---

## 10. References

- Assignment 4: The Amazing Race – Real-time Autonomous
  Control of RC cars.
- Instructor-provided FPV video datasets.
- Starter hardware control repository:
  https://github.com/naomital/my-car-control
# Software Requirements Specification (SRS)

## The Amazing Race – Autonomous RC Car

**Course:** Introduction to Software Engineering  
**Institution:** Ariel University  
**Assignment:** 4  
**Version:** 1.0  
**Status:** Initial specification

---

## 1. Introduction

### 1.1 Purpose

This document defines the functional and non-functional
requirements of an autonomous driving framework for a
miniature FPV RC car.

### 1.2 Project Objective

The system shall autonomously navigate a racing track
using real-time camera input and complete as many
successful laps as possible within 60 seconds without
leaving the lane.

The minimum acceptance criterion is one complete lap
in less than 60 seconds without leaving the lane.

### 1.3 Scope

The framework includes computer vision, autonomous
driving, physical car communication, FPV simulation,
performance evaluation, recording, testing and a
smartphone-friendly web application.

---

## 2. System Overview

The system receives frames from a physical FPV camera,
recorded video or simulated camera.

A perception component estimates the lane center and
road geometry. A driving controller computes steering
and speed commands. A safety component validates
the commands before execution.

The simulator and physical car shall share the same
core perception and control components.

---

## 3. Functional Requirements

### FR-01: Video Acquisition

The system shall receive and process real-time video
from the physical RC car camera.

### FR-02: Recorded Video Processing

The system shall support processing recorded FPV videos
for development, calibration and benchmarking.

### FR-03: Lane Detection

The system shall detect the current driving lane and
estimate its centerline in real time.

### FR-04: Curve Detection

The system shall estimate upcoming road curvature
to support anticipatory steering and speed control.

### FR-05: Steering Control

The system shall automatically compute steering commands
based on lane geometry, vehicle position and heading.

### FR-06: Adaptive Speed Control

The system shall automatically adjust forward speed
according to road curvature, lane deviation and
perception confidence.

Reverse driving is not required.

### FR-07: Autonomous Operation

The system shall control the vehicle without human
steering or throttle intervention during a race.

### FR-08: Physical Car Communication

The system shall communicate with the RC car using
its supported WiFi control protocol.

The starter implementation uses UDP control packets
and an RTSP video stream.

Hardware-specific parameters shall be configurable.

### FR-09: FPV Simulation

The system shall provide or integrate a closed-loop
driving simulator resembling the real car's FPV camera,
steering, throttle and track behavior.

The simulated vehicle shall respond to the autonomous
controller's commands and generate updated camera input.

### FR-10: Video Overlay

The system shall display:

- Estimated lane centerline.
- Required Wheel command.
- Required Speed command.

Additional diagnostic information may include detection
confidence, processing latency and safety state.

### FR-11: Original Video Recording

The system shall record the original video during
race experiments.

### FR-12: Annotated Video Recording

The system shall record an overlay video corresponding
to the original recorded video.

### FR-13: CSV Command Logging

The system shall generate a CSV file containing:

- time
- frame
- wheel
- speed

The CSV shall contain one aligned record for each
original recorded video frame, preserving the source
video timing.

Frame-aligned logging shall remain independent of the
hardware command transmission frequency.

### FR-14: Training and Calibration

The system shall provide a repeatable mechanism for
calibrating and optimizing perception and control
parameters using simulation and real FPV videos.

Calibration and evaluation datasets shall be separated.

### FR-15: Benchmarking

The system shall provide repeatable performance
benchmarks for simulation and real video processing.

### FR-16: Smartphone Web Application

The system shall provide a simple web-based application
accessible from a smartphone.

The interface shall support:

- Connection and system status.
- Live camera visualization.
- Autonomous race start and stop.
- Steering and speed visualization.
- Safety alerts.
- Race progress and performance information.

### FR-17: Safety Supervisor

The system shall request a safe stop when:

- Video input becomes unavailable or stale.
- Lane detection becomes unreliable.
- Control commands become stale.
- A critical processing error occurs.
- The user requests an emergency stop.

Communication loss behavior shall be verified on
the physical car.

### FR-18: Race Execution

The system shall support autonomous timed race sessions
of 60 seconds and record the corresponding results.

### FR-19: Race Performance

The physical car shall complete at least one full lap
in less than 60 seconds without leaving the lane.

The optimization objective is to maximize successful
laps within one minute.

### FR-20: Track Generalization

The system shall support changes in track geometry
without relying exclusively on a memorized route.

---

## 4. Non-Functional Requirements

### NFR-01: Real-Time Performance

Video processing and control shall operate with
sufficient responsiveness for stable autonomous driving.

Processing latency and effective frame rate shall
be measured during experiments.

### NFR-02: Reliability

The system shall handle invalid frames, temporary
video interruptions and unexpected runtime errors.

### NFR-03: Usability

The system shall follow the KISS principle and be
accessible to students without a computer science
background.

### NFR-04: Maintainability

The software shall use modular, object-oriented
components with clearly defined responsibilities.

### NFR-05: Configurability

Camera, network, steering, throttle and controller
parameters shall be configurable without changing
the core application logic.

### NFR-06: Reproducibility

Dependencies, setup instructions, configurations
and benchmark procedures shall be documented.

### NFR-07: Testability

Core software components shall support independent
automated testing without requiring the physical car.

### NFR-08: Stability

The controller should minimize unnecessary steering
oscillations and abrupt changes in speed.

---

## 5. Performance Metrics

The evaluation framework shall measure relevant
metrics, including:

- Successful laps per minute.
- Lap completion time.
- Number of lane departures.
- Lane-center estimation error on annotated frames.
- Lateral deviation where measurable.
- Steering oscillation.
- Processing frame rate.
- Frame-to-command latency.
- Safety stop events.
- Recording and CSV alignment completeness.

Metrics requiring physical measurements shall not
be reported as verified until measured.

---

## 6. Internal Engineering Targets

These are additional project quality targets,
not mandatory numerical thresholds from the assignment.

- Complete ten consecutive simulated laps without
  leaving the lane.
- Evaluate the system on unseen FPV videos.
- Test sharp left and right curves and S-curves.
- Test partial lane visibility and motion blur.
- Test communication interruptions.
- Reduce steering oscillations.
- Optimize speed only after stable driving is achieved.

Numerical latency and controller targets shall be
refined after hardware calibration.

---

## 7. Acceptance Criteria

The assignment shall be considered ready for submission
only after the following have been verified:

- The physical car completes the required autonomous lap.
- The closed-loop FPV simulator demonstrates autonomous
  driving.
- Real-time lane center and control overlays work.
- The smartphone web application is functional.
- Training and benchmark mechanisms are documented.
- The testing strategy is documented and executed.
- Multiple race experiments are recorded.
- Original videos, overlay videos and frame-aligned
  CSV files are available.
- The system is demonstrated and recorded in class.
- The final framework results are documented.

---

## 8. Constraints and Open Issues

- The physical car is currently available to one
  team member.
- Camera latency and physical steering response
  have not yet been measured.
- Hardware steering and throttle ranges require
  empirical calibration.
- Firmware behavior during connection loss must
  be verified.
- Final simulator selection is pending a technical
  comparison.
- Race performance has not yet been validated.

---

## 9. Verification Strategy

Requirements shall be verified through:

- Unit tests.
- Integration tests.
- Recorded video evaluation.
- Closed-loop simulation experiments.
- Physical hardware calibration.
- Physical race experiments.
- Manual usability testing.
- Requirements traceability review.

The detailed testing strategy and traceability matrix
shall be maintained in separate project documents.

---

## 10. References

- Assignment 4: The Amazing Race – Real-time Autonomous
  Control of RC cars.
- Instructor-provided FPV video datasets.
- Starter hardware control repository:
  https://github.com/naomital/my-car-control
