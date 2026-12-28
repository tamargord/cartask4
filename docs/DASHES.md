# Camera-only dashed-road mode

The default race controller is unchanged. The experimental dashes algorithm is available in rc_race.py via --algorithm dashes. It scores 121 steering arcs using a rectified view. It rewards ink along the center and both edges and penalizes ink in the two intervening spaces. It can bridge gaps using edge evidence and the previous steering estimate. The colored curves show the fitted template. They are not independently measured borders. The clearance estimate starts with nominal half-width minus configured body radius and can be reduced by near-field offset or predicted body clearance. Only the simulator measures actual body clearance against the traced mask.

## Offline runs

From the project root in PowerShell with the project virtual environment active, run

    python dash_sim.py
    python dash_trials.py
    python rc_race.py --algorithm dashes --layout compact --seconds 25 --preview
    python -m unittest discover -s tests

The first script needs FFmpeg and docs/road28.jpg plus road28-mask.png from trace_road28.py. It exports output/dash-drive.mp4 at 2x speed. Only the evaluator sees the board and vehicle pose. The 100 seeded stress trials deform this same board and vary brightness, start offset, direction and steering limit. They are variations of one layout.

The board simulation assumes 1000 by 700 mm, a 68 by 36 mm body, 205 mm per simulator distance unit, 25 fps and two ticks of command delay. It uses a synthetic wide-angle camera and a bicycle model with immediate speed response after delay. A lap requires a full return through the start gate with accumulated rotation. Tests on the other four layouts use the project's separate vehicle model.

## Camera check without motion

    python dash_preview.py path-to-recorded-fpv.mp4
    python dash_preview.py

The second command reads the live stream on an already connected car network. Neither command sends motor packets. Q or Escape closes the preview. The steering and speed shown are predictions. A recorded run cannot establish whether those commands would complete the lap.

The estimated onboard camera projection lost the road on this board. Before physical use, check the actual visible near distance, calibrate the floor projection, and measure the turning radius in both directions. The simulated steering lock and speed do not establish the physical car's limits. Treat the mode as experimental.

## Measured motion and repeated laps

On the local physical dashboard select **Test without motors**, then **Auto calibration**. Apply a checkerboard calibration on the current road before opening **Car measurements**. Measure both turning radii from the center of the rear axle, car dimensions, straight trim, low and high speed and combined camera-to-steering delay. Use the units shown next to each field. No part of the calibration wizard actuates the car. Camera and motion files are local and ignored by Git.

**Use measured motion** enables the measured planner in dashed-road mode. **Restore default motion** removes the local motion profile. The planner evaluates five steering commands at two speeds over 640 ms. It models the previous command during the measured delay, separate left and right steering limits, and the rectangular body at 40 ms intervals. If no candidate fits the estimated corridor it requests a stop. The projection assumes a flat floor and local circular curvature. It cannot see through a blind corner or guarantee clearance between observations.

Without measurements the fallback uses a bounded steering gain adjustment based on configured latency. The left and right factors were selected on simulated trials. They are not measurements of the actual car.

The live simulator and physical runner remember visual turn approaches during the current session. Physical memory needs the ID 0 lap marker and continuous driving. After a completed lap, consecutive similar views can reduce speed before a bend. Ambiguous matches are ignored. Memory never supplies steering or restarts a stopped car. It is cleared when the run ends. Recorded dashed-road runs include a review in **Race results and downloads** with edge inference counts, the weakest view and a suggested check. Live simulation without recording does not create a history entry.

To run the full board benchmark from the repository root, use

    python dash_trials.py --count 1000 --workers 8 --out output/dash-lead.csv

Seeds 0 through 99 are the tuning set. Seeds 100 through 999 exercise new deformations of this same photographed board. Each trial ends after a single lap, stop, contact or timeout. The benchmark evaluates the fallback without measured motion or previous-lap memory. A lost result means the controller requested a stop, which does not establish whether continuing would have been safe.

### Recorded trial results

[Full trial log](benchmarks/dash-lead.csv)

| Seeds | Minimum radius | Completed | Controller stopped | Contact |
| --- | ---: | ---: | ---: | ---: |
| 0-99 | 80 mm | 50 | 0 | 0 |
| 0-99 | 100 mm | 25 | 22 | 3 |
| 100-999 | 80 mm | 449 | 0 | 1 |
| 100-999 | 100 mm | 194 | 214 | 42 |

The prior controller on seeds 0-99 completed 50 of 50 trials at 80 mm and 18 of 50 at 100 mm. The 100 mm case still has frequent failures and 42 of its 219 completions had under 5 mm of clearance. The only 80 mm contact was seed 141. To reproduce it, run the benchmark with --start 141 --count 1 and choose a separate output path.
