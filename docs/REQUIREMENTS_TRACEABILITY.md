# Exercise 4 · Evidence and demonstration

The numbered rows correspond to the assignment's To Do list. See the [race evidence](../races/) for recordings and command logs.

| Item | Evidence | Status |
|---|---|---|
| 1. Repository, scope and problem | [README](../README.md) | Prepared. Confirm grader access if sharing the private repository. |
| 2. Requirements | [SRS](SRS.md) | Prepared |
| 3. Technical comparison | [Simulation review](SIMULATION_REVIEW.md) | Prepared |
| 4. FPV simulator | [Board geometry, camera and motion](../src/simulation/board.py) | Executed |
| 5. Autonomous driving in simulation | [Shared control loop](../src/pipeline.py), races/board_pink_70x100_cw | Recorded |
| 6. Real camera overlay | races/20261229-223702/overlay.mp4 | Centerline, steering and speed displayed |
| 7. Training and benchmarking | [Calibration and results](FINAL_RESULTS.md) | Simulation and physical video measured |
| 8. Testing strategy | [Test plan](TESTING_STRATEGY.md) | Automated checks passed |
| 9. Race recordings | races/20261229-222846, races/20261229-223702 and simulation folder | Saved video and CSV samples aligned. Capture gaps disclosed in results. |
| 10. In-class demonstration | External view and onboard recording | Pending live demonstration |
| 11. Conclusions | [Results and limitations](FINAL_RESULTS.md) | Prepared for the recorded trials |
| Smartphone requirement | [Precision web app](../src/web/precision.html) | Live simulation video and changing telemetry confirmed on an iPhone via personal hotspot. Stop API tested on loopback. Physical phone-stop test pending. |

## Class checklist

- [ ] Install dependencies before connecting to the car. Open the simulation and phone link on the demonstration network.
- [ ] Place the vehicle on the starting straight, check battery and camera, and clear the lane. Show the stationary preview.
- [ ] Frame the entire course with a second camera. Mark the start line in view. Start the external recording before the autonomous run.
- [ ] Run the 60-second command in the README. Keep manual steering out of the loop. Stop if the car leaves the lane.
- [ ] Record the time between crossings, any boundary violations and the number of legal laps. Save the external video, configuration, CSV and both onboard videos.
- [ ] Add the class result and check that the submitted files open from a separate account.

## Playback order

Start with 20261229-223702/overlay.mp4 to see the controls. Compare the same timestamps in original.mp4 and commands.csv. Use the simulation folder to show a measured lap and the older physical recording to compare approaches.
