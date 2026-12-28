# FPV race guide

## Recorded simulation results

Each standard trial ran for 60 simulated seconds with zero detected departures. The table reports completed laps, mean time per complete lap and minimum body clearance. No physical lap has been verified with this controller.

| Course | Pure Pursuit laps | Mean s | Min m | PD laps | Mean s | Min m |
|---|---:|---:|---:|---:|---:|---:|
| Practice | 4 | 14.27 | 0.186 | 4 | 13.09 | 0.152 |
| Compact | 5 | 11.06 | 0.156 | 6 | 9.73 | 0.114 |
| Paper | 2 | 26.26 | 0.107 | 2 | 24.26 | 0.079 |
| Paper Dec 25 | 1 | 33.24 | 0.186 | 1 | 31.68 | 0.158 |

PD was faster. Pure Pursuit retained more minimum clearance on each standard layout. Both finished the combined visibility stress test and stopped in the two injected failure cases. A 405 px focal-length check completed one practice lap in 14.84 seconds. The 0.58 m and 0.74 m lane-width checks ran for 15 seconds each.

Replay yielded positive speed requests for 7,195 of 7,898 frames marked as moving by the earlier driver. A low-confidence stop may be correct, and a positive request does not prove the steering was correct. The archived frames were downsampled to 320 by 180.

Selection logs predate the focal-length adjustment to the nearest sampled distance (0.260 m during selection, 0.275 m in the final standard comparison). The final comparison and race runner share the adjusted model. Repeating the search may change the rankings.

## Running a race

From the repository root, activate the virtual environment and follow the quick start in [README](../README.md). Use one controller at a time. The web server starts in simulation unless launched with `--car`. Enable autonomous driving, select settings and press Start. Hiding the dashboard requests a stop. A missing owner heartbeat cancels after one second. Keep the dashboard link private. The results panel uses the same key as the controls.

The CLI accepts a JSON object of Settings overrides via `--config path.json`. The dashboard supports lookahead, speed limits, smoothing, rate, gain, PD coefficients and confidence. Blank fields use preset values. Simulation presets load from output/tuning and then docs/benchmarks. Physical mode uses a separate profile. Do not transfer simulator dimensions to hardware.

## Physical calibration

The supplied onboard projection estimates distances from an earlier straight view and assumes zero distortion. Hardware dimensions, steering conversion and speed response still need measurement.

1. Fix the camera mount. Save at least ten checkerboard views named pose01.png, pose02.png and so on. Cover the centre and corners at varied distances and tilts. Use native resolution and unchanged cropping. Count inner corners and measure square side length in metres.
2. Save floor.png with the board flat on the road, columns parallel to the rear axle. Measure its far left inner corner relative to the rear axle centre. X points right and Z points forward. Measure the nearest visible ground distance with both stripes in view. This is the first distance.
3. An example for 9 by 6 corners and 30 mm squares is `python calibrate_camera.py samples --shape 9 6 --square .03 --origin -.12 1.12 --first .90`. Substitute actual values. Inspect calibration.json and verify the projection on a separate floor image across the full working range. Recalibrate after moving the camera.
4. Measure wheelbase, stripe-to-stripe width, full-lock angle in degrees and a radius covering the entire body about the control reference. Include overhang. Set wheelbase, width, lock and body_radius in car.json. Set near and far in metres within the visible interval. Measure trim in steering percentage points. Fit gain by comparing commanded and measured steady turn radii in both directions.
5. With wheels raised and power cutoff accessible, verify neutral, steering direction and watchdog operation. Check the camera before arming. Use `python rc_race.py --car --seconds 1 --preview --config car.json` with measured settings. Esc or Q requests stop. Verify braking on a clear stretch before racing. Measure actual speed over a known distance, stopping distance, acceleration, video and radio delays across battery states. Set acceleration and braking in command points per second and delays in seconds. Physical forward throttle offsets default to 17 and 18, the range used by the earlier driver. Set throttle_min and throttle_max from measured response. The cap of 18 limits usable speed variation. Zero speed always maps to neutral. Percentages are requests, not measured velocities.
6. For lap estimates display the generated output/start-marker.png (ArUco 4x4 ID 0) outside the road once at the start line, visible from one approach. The first view starts timing. Another crossing requires more than two seconds out of sight and five seconds since the last crossing. Verify times against video. Without the marker, laps remain unknown. A gate cannot prove containment or rule out shortcuts. Maintain a clear track. There is no obstacle detector.

The [starter controller](https://github.com/naomital/my-car-control/blob/master/beginner_car_control.py) matches the 16-byte template, steering and throttle at 9 and 10, XOR of bytes 9â€“11 at 14, neutral 128 and steering range 64â€“192. UDP goes to 172.16.11.1 port 23458 and the feed is rtsp://172.16.11.1/live/ch00_1. Tests capture packets on loopback. A separate process sends at about 20 Hz and expires commands against the frame timestamp and race deadline. It attempts ten neutral sends on timeout, EOF, stop or exception. UDP loss or host power loss can prevent delivery. Verify a receiver-side failsafe before relying on radio-loss stopping.

## Controller and recordings

* autonomy.py combines camera correction and perspective rectification in one remap. Adaptive local contrast, Gaussian smoothing, closing and sliding row searches yield quadratic boundary fits. Short spans use linear fits. Width history and the last centre guide association. One edge alone can support up to 0.24 seconds of recovery. Longer estimates require centre evidence. Beyond 0.48 seconds the outside edge must be continuous and curved with multiple separated dash observations at the expected normal distance on each new frame. Low confidence, insufficient near clearance or stale input commands neutral.
* Adaptive Pure Pursuit intersects a speed-dependent circle with the visible centre polyline. Curvature, offset and uncertainty shorten lookahead. For a target (x,z), curvature is 2x/(xÂ²+zÂ²) and steering is atan(wheelbase Ã— curvature). PD uses x/z and its derivative. Both apply smoothing, steering rate limits, trim and adaptive speed. See [Coulter's report](https://publications.ri.cmu.edu/implementation-of-the-pure-pursuit-path-tracking-algorithm).
* Near clearance is estimated at the first visible cross-section. Simulation evaluates a conservative bounding circle about the car at four substeps per frame. Only the evaluator uses true position. The bicycle model has bounded steering, acceleration and braking. The new simulated camera uses a 175 px focal length at 640 by 360. The original simulator defaults to 405 px. This distinction matters for tight turns.
* Blue and green show fitted edges, yellow the tracked centre, red the target and violet the predicted constant-command trajectory. The display flags inferred edges. No target is drawn after detection loss.
* Interactive races create output/races/DATE-TIME-MICROSECONDS containing fpv.mp4, overlay.mp4, commands.csv, config.json and summary.json. Both videos are re-encoded. CSV row zero corresponds to frame zero. Source timestamps govern irregular arrivals. The simulated one-frame delay delivers 1,499 images in 60 seconds. Latest-frame control skips stale backlog. Skipped onboard frames are archived with the prior request when available. A held frame has no new target or dispatch time. Recording begins after alignment. Queue overflow or encoder error aborts the race.
* Processing excludes encoding. Physical decode-to-dispatch measures host time. Exposure, stream buffering and actual radio delivery are unobservable. Packet columns describe queued requests. Simulated latency includes delays rounded to frames plus processing. A simulated communications fault ends the trial at the injected fault. Actual vehicle speed and departures remain unknown on hardware.

## Reproduction

`python benchmark.py --search 2 --workers 3` evaluates the baseline plus two seeded random candidates per method. Increase --search for more trials. The selection scenarios are an offset compact start and both paper layouts. Ranking favors completed clean scenarios, then fewer departures, completed laps, progress and clearance. Parameters include near/far distances, gain, smoothing, PD coefficients, speed limits, acceleration, braking and confidence. The 60-second comparison includes both ovals, both paper layouts, reverse starts, offset, uneven lighting, noise, interrupted markings, blur, increased latency and injected faults. Selection and evaluation layouts overlap.

Batch trials save metrics and configuration. Use rc_race.py for synchronized video. Run `python benchmark.py` to compare locally tuned settings and `python replay_race.py` to evaluate archived output/run*.npz frames. Replay counts positive requests, allowing reacquisition. It cannot demonstrate closed-loop success. Legacy drive.py and simulator.py remain available. The new race controller uses geometry without a memorized steering sequence.

See [comparison](benchmarks/benchmark.json), [Pure Pursuit search](benchmarks/pursuit-search.json), [PD search](benchmarks/pd-search.json), [recorded race](benchmarks/recorded-dec25.json), [sensitivity](benchmarks/sensitivity.json) and [camera replay](benchmarks/replay.json).
