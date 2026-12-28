# Camera-only dashed-road mode

The default race controller is unchanged. The experimental dashes algorithm is available in rc_race.py via --algorithm dashes. It scores 121 steering arcs using a rectified view. It rewards ink along the center and both edges and penalizes ink in the two intervening spaces. It can bridge gaps using edge evidence and the previous steering estimate. The colored curves show the fitted template. They are not independently measured borders. The controller clearance field is nominal half-width minus configured body radius. Only the simulator measures actual body clearance against the traced mask.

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
