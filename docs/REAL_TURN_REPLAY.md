# Physical corner replay and emergency-stop revision

## Observed physical run — 27 December 2026

The supplied timed run stopped at 7.86 s with status `Lane lost`. The raw
FPV recording and telemetry contain 198 frames with no reported recording
error. At 7.399 s the controller began relying on an inferred corridor;
the last command at 7.859 s was neutral (128,128). No lap or real-world
speed/clearance measurement was established. The camera model was provisional
with an effective lateral normalization of 0.54237; the nominal width,
forward scale, trim, wheelbase, steering lock and motor mapping still need
independent physical verification.

The old far-bend preview required both projected edges to move together.
The approaching left curve instead widened the pair: the inside stripe and
interior dash shifted left, while the outside stripe remained nearly straight
in the view. Near pure pursuit stayed close to the configured trim-adjusted
straight command (34%). This is evidence for earlier anticipation, not proof
of a motor fault or a measured steering angle.

## Changes

- Track a continuous pair starting from the verified near corridor in the far
  ground view. Require repeated separately observed interior guide evidence
  in the same direction as the inside stripe. Reject an unsupported pair,
  a single marking or an inferred lane. A bounded, filtered cue anticipates
  either turn direction; the cue is reset on stale/lost perception, decays
  when evidence disappears and cannot create or arm a lane.
- Add at most 14 steering-command percentage points of far-corner lead while
  the near geometry remains directly verified and estimated clearance exceeds
  0.10. Keep the existing border protection and steering rate limits.
- Reduce commanded throttle toward the configured minimum for a verified
  strong bend, short visible corridor or inferred corridor. Do not extend the
  lane-loss memory, lower the confidence threshold or change the car profile.
  The throttle mapping is still the supplied 15–17 levels, not measured speed.
- Emergency stop works while driving and while idle. During a run it cancels
  the existing motor owner and awaits control shutdown; when idle it sends
  a neutral burst without racing the active motor owner. Both cases latch
  against restart until explicit reset. A transport failure is visible and
  blocks reset until neutral is retried. UDP provides no physical delivery
  acknowledgement: verify the car is stationary, and switch it off if uncertain.
  Simulation retains its ordinary stop behavior.

## Reproducible offline comparison

From the project with dependencies installed, run:

```bash
python replay_physical.py output/races/<race-id>
```

The script reads config.json, commands.csv and original fpv.mp4, uses logged
capture times, and writes comparison CSV and summary JSON under
output/physical-replay. It never accesses the physical radio or camera.
It does not use the annotated overlay as a perception input.

For the supplied 198-frame run, the new cue first exceeded magnitude 0.30
at 4.23 s and was strong (>= 0.50) for 34 frames. On those same camera frames,
the mean commanded speed was 49.36% in the original log versus 22.08% in
the offline replay. At 5.76 s, original wheel command 29.43% became 17.54%
in the replay, speed command 50.18% became 22%, and throttle byte 145 became
143 (the existing minimum moving throttle). This compares commands only;
the actual car would generate different images when steered earlier.
The lossy FPV recording does not exactly reproduce the final live detector
dropout, even with the prior controller. Do not count replay frames as a
successful lap or proof that lane loss cannot occur.

## Next physical acceptance tests

1. Charge the battery, clear the course, use one controller only, verify
   Wi-Fi and live camera, then obtain Ready to drive on a centered straight.
2. On secure support with all driven wheels safely clear of the floor,
   verify Emergency stop while idle and while a short supervised motion is
   active. The latch must block restart. Check actual wheels stop; do not
   touch moving parts. If uncertain, switch the car off and do not drive.
3. Reset only after confirming the car is stationary. Reposition at a
   clear straight before the first corner, start with a short timed trial,
   keep the tab visible and stop on departure or abnormal motion.
4. Progress to a 15-second trial only after the short trial is safe. Check
   steering direction, entry into the bend and video/log evidence. Then
   attempt the 60-second acceptance run. A lap without leaving the course
   is required; maximize speed only after stable tracking.

All replay/automated tests run without a physical car. No physical
success claim is made for this revision. Keep captured home footage and
race outputs out of Git, and do not publish them without consent.
