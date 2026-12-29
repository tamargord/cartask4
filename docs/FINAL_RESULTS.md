# Independent branch – benchmark results

Status: experimental replacement, not hardware-validated. Benchmarks below were executed with the local procedural simulator; no external checkout or physical car connection was used. The generated stadium boards are not exact physical course geometry.

## Reproduction

Run from the repository root:

```bash
python -m pytest -q
python -m src.benchmark.sim_runner --config configs/apex_v2_real_car.json --boards pink_70x100 white_70x100 white_45x130 --duration 60 --direction cw --rtsp-fidelity --window-glare
python -m src.benchmark.sim_runner --config configs/apex_v2_real_car.json --boards pink_70x100 white_70x100 white_45x130 --duration 60 --direction ccw --rtsp-fidelity --window-glare
python -m src.benchmark.sim_runner --config configs/apex_v2_sim_candidate.json --boards pink_70x100 --duration 60 --rtsp-fidelity --window-glare
python -m src.benchmark.sim_runner --config configs/apex_v2_real_car.json --boards pink_70x100 --duration 60 --rtsp-fidelity --window-glare --randomize --seed 4
```

## Results (60 simulated seconds)

| Profile | Course | Direction | Full laps | First lap (s) | Departure events | Lost frames | Mean CTE (mm) |
|---|---|---|---:|---:|---:|---:|---:|
| baseline_cw | pink_70x100 | cw | 3 | 16.55 | 0 | 0 | 1.7 |
| baseline_cw | white_70x100 | cw | 3 | 15.9 | 0 | 0 | 1.8 |
| baseline_cw | white_45x130 | cw | 0 | — | 0 | 1346 | 5.7 |
| baseline_ccw | pink_70x100 | ccw | 1 | 44.48 | 0 | 0 | 7.8 |
| baseline_ccw | white_70x100 | ccw | 1 | 37.79 | 0 | 0 | 6.6 |
| baseline_ccw | white_45x130 | ccw | 0 | — | 0 | 1347 | 0.3 |
| speed_candidate | pink_70x100 | cw | 6 | 9.86 | 0 | 0 | 3.7 |
| random_seed_4 | pink_70x100 | cw | 3 | 16.31 | 0 | 0 | 1.7 |

Raw machine-readable results: [independent_runs.json](benchmarks/independent_runs.json).

## Interpretation

- All 80 automated tests passed in Python 3.12 with OpenCV headless; one environment-level pytest deprecation warning. The single-rail regression now explicitly verifies bounded HOLDING/LOST rather than asserting an independently verified center from a lone rail.
- Pink and medium white courses pass the simulated one-lap/60-second target in both directions. The narrow white course fails the lap target in both directions due to prolonged lane loss, even though no departure was observed. Zero departures alone is not success.
- The speed candidate completed six simulated laps clockwise on the pink course. Its speed schedule is for simulation only; hardware motor limit remains unchanged at 148. The car dynamics, camera parameters and footprint are unvalidated hypotheses. Actual physical performance can differ substantially.
- Only an already-annotated real video was available for this review; overlays can contaminate vision detection. No raw-video benchmark or new physical test was performed. Earlier physical-run and external-simulator results belong to the earlier implementation, available in Git history ([base commit](https://github.com/tamargord/cartask4/tree/0cda2d30733de09f5671dda86162249f012c286e)). The historical recordings cannot validate the new detector.

## Remaining acceptance work

1. Obtain unannotated FPV recordings from the actual course, benchmark and inspect lane loss and turn behavior.
2. Calibrate physical motor response and steering trim independently; keep the stop/watchdog checks.
3. Perform stationary preview, verify physical emergency stop, then supervised short trials on a clear track. Only after successful trials attempt a timed full lap.
4. Before submission, record original/overlay/CSV from the new implementation, verify actual lap duration and lane containment, and address the narrow-course failure. Review the course attribution requirements.

See [PROVENANCE.md](PROVENANCE.md) for source review and historical attribution.
