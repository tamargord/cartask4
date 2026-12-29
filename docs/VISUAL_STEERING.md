# Experimental visual steering — physical course

Two supervised physical runs stopped at the same left corner (7.86 s and
10.90 s). The first logged minimum moving wheel command was 25.72%, the
second 19.35%. Both still lost the lane. Slowing down and increasing a
small metric anticipation term were insufficient.

## Separate controller

The existing Adaptive Pure Pursuit and PD modes are retained. On the
physical APEX dashboard choose **Visual steering (experimental)**. This
mode uses normalized image-space offsets and slopes of the verified road
guide to determine the steering command. Its steering is not computed from
the assumed wheelbase, maximum steering lock, or metric lookahead distance.
The existing road detector still uses a provisional ground projection for
association and safety; this is not a full camera calibration or a removal
of all geometry assumptions. The far guide must be corroborated by a
continuously associated border pair and multiple interior samples.
Steering is smoothed and rate-limited, retains the configured trim, and
can use nearly the full configured steering range on a strongly supported
turn. The physical motor mapping is unchanged. It uses only the previously
configured minimum moving throttle, even on straight sections, during this
experimental stage. That may sacrifice lap time until hardware response
and turning are confirmed.

The pink overlay in this mode shows the observed image guide, not a
predicted physical steering arc. The existing lane verification, freshness
check, alignment check, watchdog and emergency stop remain. Loss of the
lane or stale video stops propulsion; far guide evidence cannot establish a
new lane or override a lost/unsafe near corridor.

## Reproducible comparison on the supplied real recordings

```bash
python replay_physical.py output/races/<race-id> --algorithm visual --out output/visual-replay
```

The offline tool uses the original FPV frames and logged timestamps; it
never sends a command to a vehicle.

| Original physical run | Frames | Minimum logged moving wheel command | Minimum visual replay moving wheel command |
|---|---:|---:|---:|
| First | 198 | 25.72% | 1.02% |
| Second | 274 | 19.35% | 1.02% |

At 7.996 s in the second run, the original 19.61% command becomes 1.02%
in the visual replay, with the same minimum moving throttle byte 143.
The new controller requests a substantially greater left turn. This is
a command comparison, not a measured wheel angle or a new physical
trajectory. The replay of the second recording still reaches the final
lane-loss stop; we cannot establish whether an earlier/stronger physical
turn would change that trajectory without new hardware evidence.

## Mandatory stationary steering check before a moving trial

Power off the car and close APEX and any other controller. Secure the car on
stable support with **all driven wheels clear of the floor**, then power
on, connect to its Wi-Fi, and run:

```bash
python steering_preflight.py
```

Only after checking the setup, type YES. The test sends steering commands
128, 108, 97, 89, 66, 128, 190, 128, each with throttle **128 (neutral)**,
and finishes with ten neutral packets, including on Ctrl-C. Record the
front-wheel response from the side/front without touching moving parts.
If the vehicle moves unexpectedly, or a stop cannot be confirmed, switch
it off. A successful UDP send is not hardware acknowledgement. Do not
run this simultaneously with APEX.

The physical response determines whether a bounded strong-turn trial is
appropriate. If the wheels do not respond to the steering values while
stationary, or reverse direction, do not run autonomy; investigate the
radio/actuator behavior first. Once confirmed, use the physical dashboard's
visual mode and a supervised short trial. A real full lap remains required;
the offline comparison alone is not evidence of reaching the assignment
goal.

No private recording is added to the repository.

## Third physical run and revised corner policy

A third run actually used visual mode (15 s limit), recorded 269 frames,
stopped at 10.725 s with Lane lost, and completed no verified lap. Its
minimum moving steering byte was 69; it requested 80 or below for about
2.53 seconds. Throttle remained at 143. The camera view did turn left
somewhat, but the car did not follow the full corner. No wheel angle or
turning radius was measured; steering under load / battery / floor grip
could limit the response. Do not assume another controller can overcome a
mechanical turning-radius limit.

The revised policy gives a corroborated distant turn more weight when its
image heading is foreshortened, keeps short-lived turn evidence while the
verified local heading still agrees, and does not allow an inferred
corridor to command movement. In the third run the old fitted centre
switched near the end and steering relaxed toward the opposite side
relative to the trim.

Replaying the same 269 compressed FPV frames with logged times:

| Time (s) | Previous visual replay wheel (%) | Revised visual replay wheel (%) |
|---|---:|---:|
| 5.75 | 25.67 | 19.30 |
| 6.72 | 10.02 | 1.04 |
| 9.60 | 16.62 | 11.08 |
| 10.09 | 43.08 (moving) | 50 (neutral, stopped) |

The revised replay first stops on an inferred corridor at 10.094 s.
This is a safety and command-policy improvement, not a successful lap.
The replay software evaluates subsequent recorded frames after a stop for
comparison; the real race ends on the first stop. Compression means the
replayed perception is not always identical to the live perception.

Before another autonomous run, verify the car can physically negotiate a
comparable turn under direct manual control. Use an empty floor, a charged
battery and the teacher's original supported controller; one controller
only, a short supervised check at low speed, with a proven stop and
immediate access to the power switch. No manual measurement is required:
a stationary overhead view of the car turning relative to the drawn road
can show whether the radius fits. If it cannot turn sufficiently even with
direct full-left steering, do not keep increasing autonomous steering or
disable the lane-loss watchdog. Investigate the hardware / motor response
first. Keep the original controller and simulation modes available.
