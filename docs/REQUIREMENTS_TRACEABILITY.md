# Requirements Traceability Matrix

## Assignment 4 – The Amazing Race

### Purpose

This document tracks every requirement from the original
assignment and connects it to its implementation,
verification method and supporting evidence.

A requirement must not be marked VERIFIED until its
acceptance criteria have been tested and evidence exists.

## Status Definitions

- PENDING: Work has not started.
- IN PROGRESS: Implementation or documentation is ongoing.
- IMPLEMENTED: Implementation exists but is not fully verified.
- VERIFIED: Acceptance criteria have been tested successfully.

## 1. Original Assignment Requirements

| ID | Source | Requirement | Planned Evidence | Status |
|---|---|---|---|---|
| R01 | Goal | End-to-end autonomous RC car framework | Integrated system and live demo | PENDING |
| R02 | Guideline 1 | Complete one full lap in under 60 seconds | Physical race recording | PENDING |
| R03 | Guideline 1 | Remain inside the driving lane | Race video and lane departure evaluation | PENDING |
| R04 | Guideline 1 | Support changes in track layout | Generalization tests | PENDING |
| R05 | Guideline 2a | Detect the lane center in real time | FPV overlay video | PENDING |
| R06 | Guideline 2a | Display required wheel and speed commands | Annotated video | PENDING |
| R07 | Guideline 2b | Find or construct a related FPV simulator | Simulator implementation and review | PENDING |
| R08 | Guideline 2b | Demonstrate autonomous control in simulation | Recorded simulation experiment | PENDING |
| R09 | Guideline 2b | Simulation resembles real FPV video and control | Simulation-to-real comparison | PENDING |
| R10 | Guideline 3 | Maximize completed laps in one minute | Race benchmark results | PENDING |
| R11 | Guideline 4 | No human in the driving control loop | Autonomous race demonstration | PENDING |
| R12 | Guideline 5 | Accessible repository for non-CS students | README and usability evaluation | IN PROGRESS |
| R13 | Requirement 1 | Working live demonstration in class | Recorded class demonstration | PENDING |
| R14 | Requirement 2 | Simple smartphone web application | src/web, tests/test_web.py, physical phone test pending | IMPLEMENTED |
| R15 | To Do 1 | Create a repository | GitHub repository | VERIFIED |
| R16 | To Do 1 | Define the problem and project scope | README.md | IMPLEMENTED |
| R17 | To Do 2 | Define an SRS document | docs/SRS.md | IMPLEMENTED |
| R18 | To Do 3 | Technical review of related simulations | docs/SIMULATION_REVIEW.md | PENDING |
| R19 | To Do 4 | Select or construct the optimal simulation | Comparison and implementation | PENDING |
| R20 | To Do 5 | Closed-loop driving control in simulation | Simulation integration tests | PENDING |
| R21 | To Do 6 | Overlay lane center, wheel and speed on RC video | Recorded overlay video | PENDING |
| R22 | To Do 7 | Define training and calibration mechanism | Training documentation and implementation | PENDING |
| R23 | To Do 7 | Benchmark the system in simulation | Simulation benchmark report | PENDING |
| R24 | To Do 7 | Benchmark the system on real videos | Real-video benchmark report | PENDING |
| R25 | To Do 8 | Define testing strategy | docs/TESTING_STRATEGY.md | PENDING |
| R26 | To Do 9 | Perform a set of races | Race experiment records | PENDING |
| R27 | To Do 9 | Record original race video | Original video files | PENDING |
| R28 | To Do 9 | Record overlay race video | Annotated video files | PENDING |
| R29 | To Do 9 | Generate CSV with time, frame, wheel and speed | Race CSV files | PENDING |
| R30 | To Do 9 | Preserve original video frame rate in CSV | Frame alignment verification | PENDING |
| R31 | To Do 10 | Perform and record classroom demo | Classroom demo recording | PENDING |
| R32 | To Do 11 | Document final framework results | docs/FINAL_RESULTS.md | PENDING |

## 2. Additional Engineering Quality Targets

These targets are internal project goals and are not
additional mandatory requirements from the instructor.

| ID | Quality Target | Verification | Status |
|---|---|---|---|
| Q01 | Stable lane-centered driving | Lateral deviation measurements | PENDING |
| Q02 | Anticipatory steering | Sharp curve tests | PENDING |
| Q03 | Adaptive speed before curves | Speed and curvature analysis | PENDING |
| Q04 | Minimal steering oscillation | Steering command analysis | PENDING |
| Q05 | Robust detection under motion blur | Recorded video tests | PENDING |
| Q06 | Robust detection under lighting changes | Recorded video tests | PENDING |
| Q07 | Handle partial lane visibility | Perception robustness tests | PENDING |
| Q08 | Reject stale camera frames | Timeout tests | PENDING |
| Q09 | Reject stale driving commands | Watchdog tests | PENDING |
| Q10 | Safe communication failure behavior | Physical hardware tests | PENDING |
| Q11 | Ten consecutive simulated laps without departure | Simulation benchmark | PENDING |
| Q12 | Generalization to unseen videos | Held-out dataset evaluation | PENDING |
| Q13 | Repeatable hardware calibration | Calibration experiments | PENDING |
| Q14 | Measure end-to-end control latency | Performance benchmark | PENDING |
| Q15 | Independent video and control transmission loops | Integration tests | PENDING |

## 3. Verification Rules

1. Documentation alone does not prove implementation.
2. Implementation alone does not prove successful operation.
3. Simulation success does not prove physical car success.
4. Recorded video processing does not prove closed-loop driving.
5. Physical race results must be supported by actual recordings.
6. Benchmark results must reflect measured performance.
7. Required submission artifacts must remain accessible.
8. Every original assignment requirement must be reviewed
   before submission.

## 4. Final Submission Audit

Before submission:

- [ ] Review the original assignment document again.
- [ ] Verify every mandatory requirement.
- [ ] Link requirements to implementation files.
- [ ] Link requirements to relevant tests.
- [ ] Confirm all required recordings are available.
- [ ] Confirm CSV files match their original videos.
- [ ] Verify smartphone application functionality.
- [ ] Verify physical autonomous driving.
- [ ] Confirm README setup and execution instructions.
- [ ] Document limitations honestly.
- [ ] Confirm final GitHub repository contents.

## 5. References

Original assignment:
Ex4 – The Amazing Race: Real-time Autonomous Control
of RC cars.

Software Requirements Specification:
docs/SRS.md
