# Physical RC preflight / Dec 27 — whole-course centerline
## Verified before the new patch
- Physical manual steering and throttle were reported working; camera connected.
- One physical autonomous attempt failed to align: 201 frames produced no lane, no motion; no race frames were recorded.
- A separate stationary comparison subsequently returned 200/200 positive-speed commands, which did **not** establish correct lane geometry.
- In four supplied raw frames, the existing fit accepted the dashed interior marking as the left border and the right solid stripe as the right border. The true left stripe lies outside the near search grid. On frame 1 the incorrect fit was approximately 81% confident, with a computed offset of -2.2 cm. These are model outputs, not physical measurements.

## Design choice and changes
The assignment example overlays the middle of the full marked course. This implementation follows that center marking when verified inside the outer road corridor. The assignment does not explicitly require keeping left or right of the dashed marking; this document does not claim that either half-lane is forbidden.
- If the physical projection is provisional, initialize a bounded lateral normalization once from a straight, directly observed three-mark reference. Require multiple paired near cross-sections; never normalize from a guide plus one edge, never increase scale substantially, and do not change the scale through bends. This uses the configured nominal width (0.64 m unless measured and set otherwise) and leaves the existing forward projection provisional. It is not a full camera calibration or a measured clearance.
- When paired borders are verified, consistent interior markings refine the course center. If a dashed guide is visible but the road corridor is not verified, the dashboard shows a labeled guide-only overlay and keeps the start button disabled. No motor command is generated from a guide-only observation.
- Reject a false edge pair if multiple consistent cross-sections in the wider view support an outside stripe and show that the proposed border is an interior marking. Do not seed or renew detector history from such a pair. Preserve existing safety checks and do not infer a new lane from the rejected fit.
- The stationary dashboard uses the same Pilot and single-frame alignment predicate as the physical runner. The preview and runner independently require 0.5 seconds of alignment and checks fresh images, watchdog and cancellation. The dashboard does not transmit preview commands.
- Default physical duration is 1 second. Start is disabled in the web UI unless the stationary preview meets the predicates. Use Save raw camera image to capture an unannotated frame without driving. Failed alignment retains a separate raw image in the race folder and includes it in a normal race download.
- Camera calibration remains provisional unless independently measured. No changes were made to steering or throttle parameters. The effective projection is stored separately with each physical run.

## Next stationary check
1. Charge the car, clear obstacles, and place the car centered over a dashed guide on a straight section.
2. Connect to its Wi-Fi, run `python -m src.web --car --open-browser`.
3. Confirm blue/green trace the two *solid* boundaries, yellow traces the middle, and the preview says Ready to drive. If anything is incorrect or the road is not detected, use Save raw camera image and stop; do not start the motor.
4. A still image and preview are not evidence of completed alignment or a successful race. Only after inspecting the correct geometry and emergency stop, conduct a supervised one-second test with the shortest duration, followed by progressive straight and bend trials.

## Camera calibration candidate (only if needed)
Measure the width between the solid border centerlines. With the car stationary and centered, mark two cross-sections on a straight part using identifiable corners; measure their forward distance from the rear axle in metres. Keep both boundaries and all four corner locations visible. Save a raw frame. Do not guess distances.
Run (replace the example values with measured values):
`python calibrate_camera.py raw.png --width 0.64 --near 0.50 --far 1.0`
Click near-left, near-right, far-left, far-right, then Enter. The candidate is saved under output/, not activated. Verify on independent raw images:
`python camera_preflight.py raw.png --model output/calibration-candidate.json --width 0.64`
Check the overlay in output/preflight. If the measured width differs from car.json/default, review and update that profile as part of calibration. Do not install a candidate until ground geometry, forward distances, border association and control parameters are checked. The tool uses four user-measured correspondences; it does not correct lens distortion or perform independent full camera calibration.

## Offline validation of this revision
- Four real stationary raw inputs reproduced the false half-corridor association before this change. All four now reject arming and expose a possible guide for diagnosis. They do **not** show a verified centered start.
- Synthetic pink-road projections with nominal projected widths from 0.64 to 1.28 m exercise the different initial camera scales; both turn directions, missing outer borders, guide interpolation, stale-video recovery, and the one-second physical runner with a mocked motor are covered by tests.
- The physical car was not driven with this revision in the development environment. A new raw centered frame and supervised physical runs are still required; the provisional longitudinal model and profile values are not fully calibrated. No completion or lap time on the real car is claimed.

### Development results
All 42 automated tests passed on Linux, Python 3.12, OpenCV 5.1.0.95 (headless), NumPy 2.3.5. The real laptop uses Python 3.14 and should repeat the suite. Four default-controller 60-second closed-loop benchmarks completed with no departures: practice 4 laps (mean 14.27 s), compact 5 laps (mean 11.06 s), paper 2 laps (mean 26.26 s), and paper-dec25 1 lap (33.24 s). These are simulated and do not establish physical performance.
