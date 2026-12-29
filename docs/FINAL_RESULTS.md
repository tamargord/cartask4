# APEX Precision · Results and conclusions

The controller completed a lap in **35.33 seconds** in the recorded closed-loop simulation. The latest physical recording shows a return to the starting straight around 45 seconds into the run. A front camera alone cannot establish the exact crossing time or whether every wheel stayed inside the lane.

## How the controller works

The camera supplies forward-facing images. The detector estimates the road surface, extracts high-contrast markings and checks whether neighboring dashes could belong to one continuous path. It projects the marks onto the road plane and selects a point about 23 cm ahead. When dashes disappear in a bend, it can estimate the lane from both edges or from one edge and the estimated lane width.

The controller combines lateral error, its rate of change, preview heading and predicted steering already in flight. It limits abrupt steering changes and reduces speed in bends. A lost observation stops the vehicle. Resuming requires three consecutive tracking observations with at least two dashes and normalized lateral error below 0.65 in magnitude.

## Calibration and benchmark method

This is an image-processing controller with calibrated parameters. There are no trained neural-network weights. We compared command histories and FPV recordings, then varied preview distance and steering response in closed-loop simulation. The [tuner](../src/benchmark/tuner.py) provides coordinate and randomized search. Its score rewards progress and completed laps, heavily penalizes exits, and also accounts for lateral error, wheel boundary time and tracking.

The [lag estimator](../src/benchmark/steering_lag.py) compares steering with horizontal background motion. The peak shifted from 13 frames (0.538 s) in run 222229 to 4 frames (0.165 s) in 222846 after a set of changes including single-thread decoding. This measures the combined response of the car and video path. We cannot isolate the effect of any one change from these two trials.

### Closed-loop results

The 70 × 100 cm pink course has sharp right turns and linked left bends. Each 60-second trial used clockwise driving, simulated video chroma subsampling and glare. The simulator measured position independently of the controller. The first row is the recorded simulation. The other rows use randomized starts and image noise.

| Trial | First lap (s) | Mean lateral error (mm) | Wheel over boundary (s) | Body exits |
|---|---:|---:|---:|---:|
| Standard | 35.33 | 17.0 | 0.70 | 0 |
| Seed 1 | 34.64 | 17.0 | 0.95 | 0 |
| Seed 2 | 35.12 | 16.7 | 0.71 | 0 |
| Seed 3 | 35.17 | 16.9 | 0.69 | 0 |
| Seed 4 | 35.49 | 17.1 | 0.78 | 0 |

Across the same five starts, increasing the preview from 22 to 23 cm reduced average wheel boundary time from 1.22 to 0.77 seconds per minute. Mean lateral error changed only slightly, from 17.12 to 16.94 mm. Wheel crossings still occurred. The simulator counts a body exit separately from a wheel crossing. These trials were used for tuning and do not establish performance on an unseen course.

We also varied the simulated delay while keeping the control profile fixed. First laps took 34.15–37.24 s. At 0.22 s delay the car exited after the first lap. [Trial records](benchmarks/precision.json)

### Physical recordings and offline replay

| Run on 29 December 2026 | Logged interval | Saved frames | Dashes / two edges / one edge | Missing capture indices |
|---|---:|---:|---:|---:|
| 22:28:46 · previous setup | 60.026 s | 1,406 | 1,269 / 2 / 135 | 93 |
| 22:37:02 · selected run | 60.128 s | 1,425 | 1,319 / 7 / 99 | 79 |

The driving logs reported tracking throughout both runs. In the selected run 106 samples relied on boundaries. A tracking flag does not establish lane compliance. The original runs predate automatic configuration snapshots, so their exact launch arguments cannot be independently recovered from the CSV.

Reprocessing the two videos with Precision gave 100.0% tracking on 222846 and 99.9% on 223702 (one held frame, zero lost). Processing averaged 5.89 and 6.07 ms per frame respectively on the development laptop. This offline test measures detection and computation. Its commands cannot change a previously recorded trajectory. [Replay records](benchmarks/precision-replay.json)

## Recording integrity

Each race folder contains original.mp4, overlay.mp4 and commands.csv. The CSV records host time in seconds on a monotonic clock, capture index, wheel and speed percentages, state, confidence, normalized lateral error, observation source, dash count and heading. Subtract the first time to get elapsed seconds. The capture index can jump because the live loop reads the newest available image.

The physical exports use the logged timestamps for video playback. Both streams were checked frame by frame against the original files. All 5,662 decoded images matched exactly and the largest timing discrepancy was below 0.05 ms. The export preserves every saved sample, including gaps. It cannot recover camera images never delivered to the control loop. The simulator recorded all 1,500 frames at 25 fps.

## Conclusion

The main improvement was earlier steering with a shorter measured response delay. The remaining risk is steering through a tight bend when the inner dash disappears. In class, record the full track and both start-line crossings from above alongside the onboard evidence. Count only complete laps that stayed in the lane.
