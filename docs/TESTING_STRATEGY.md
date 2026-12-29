# Testing Strategy – APEX Autonomous RC Framework

**Course:** Introduction to Software Engineering (Ex4 – The Amazing Race)  
**Institution:** Ariel University  

---

## 1. Testing Philosophy

Autonomous driving on physical hardware introduces a strict safety and reliability requirement: **every perception or control modification must pass automated unit tests, closed-loop high-fidelity simulations, and offline real-video regression tests before running on the physical RC car.**

Our testing architecture is organized into four progressive tiers so defects are caught deterministically offline before hardware trials.

---

## 2. Four-Tier Verification Pyramid

### Tier 1: Automated Unit, Protocol & Safety Tests (`tests/`)

Executed automatically via `pytest`:

```bash
.venv/bin/python -m pytest -q
```

Key test suites (94 automated tests across `tests/`):

- **APEX v2 Modular Pipeline (`tests/test_v2_pipeline.py`)**:
  - Connected-component dash selection, short perspective lookahead, paired-rail fallback and bounded HOLDING.
  - Surface polarity lock (`dark_on_light` vs `light_on_dark`) and contrast invariance.
  - **Single-rail regression**: verifies that a visible lone rail under chroma subsampling is not falsely reported as a verified center, and HOLDING ends in LOST.
  - **Chromatic Off-Board Excursion Guard**: verifies CIE-LAB surface segmentation stops the vehicle (`TrackingState.LOST`, `speed = 0%`) when leaving a colored poster board onto neutral gray/beige floor tiles.
  - **Opposite-Side Clutter Rejection**: ensures single stray blobs near the poster edge cannot flip an active turn lock.
  - **Controller Recovery Priority & Speed Scheduling**: verifies `AdaptivePidController` prioritizes lane recovery over opposing far heading when displaced near an outer border, clamps wheel/speed strictly to `[0, 100]` (no reverse), and brakes smoothly before sharp curves.
  - **UDP Control Packet Encoding**: verifies the 16-byte binary packet structure, steering/throttle byte mapping, and byte-14 XOR checksum (`raw[9] ^ raw[10] ^ raw[11]`).
  - **Frame-Aligned Recording (`SessionLogger`)**: verifies synchronized `original.mp4`, `overlay.mp4`, and `commands.csv` row counts and `<time, frame, wheel, speed>` schema.
- **Safety Latches & Watchdogs (`tests/test_emergency_latch.py`, `tests/test_camera_recovery.py`, `tests/test_stationary_preflight.py`)**:
  - Verifies stale-frame timeout (`frame_timeout_s = 0.30s`), consecutive lane-loss cutoff, latched emergency stop burst transmission, and zero-motion stationary preflight mode (`--dry-run`).
- **Smartphone Web Dashboard & Pairing (`tests/test_web.py`, `tests/test_race_api.py`, `tests/test_pairing.py`, `tests/test_remote.py`)**:
  - Verifies 6-digit phone pairing codes, authenticated session tokens, phone heartbeat loss auto-stop (< 1s), live MJPEG/base64 telemetry, and remote/local LAN discovery.

---

### Tier 2: Closed-Loop Dual FPV Simulation & Disturbance Benchmarks

Both locally implemented simulators obey a **strict blindfold contract**: the `DrivingPipeline` receives only raw BGR camera frames (`FramePacket`) and returns only normalized `DriveCommand(wheel, speed)` percentages. Ground-truth pose and track splines are restricted exclusively to benchmark scoring.

1. **Built-in Lightweight Perspective FPV Simulator (`LocalSimBackend`)**:
   - Tests closed-loop driving on synthetic multi-curve tracks (`practice`, `compact`) in both clockwise and counter-clockwise directions:
     ```bash
     .venv/bin/python -m src.benchmark.sim_runner --config configs/apex_v2.json --local practice compact --duration 60
     ```
2. **Multi-Turn Poster-Board FPV Simulator (`BoardSimBackend` in `src/simulation/board.py`)**:
   - Generates physical-scale `70 x 100 cm` 6-turn C-hairpin courses (`pink_70x100`, `white_70x100`) and a narrow `45 x 130 cm` course (`white_45x130`) on a tiled floor, applies calibrated byte-quantized motor/steering dynamics, `0.13 s` lag, RTSP `YUV420p` 4:2:0 chroma subsampling (`--rtsp-fidelity`), window glare (`--window-glare`), and randomized disturbances (`--randomize`), and checks strict lane containment.
   - Run:
     ```bash
     .venv/bin/python -m src.benchmark.sim_runner --config configs/apex_v2_precision.json --boards pink_70x100 white_70x100 white_45x130 --duration 90 --rtsp-fidelity --window-glare
     ```
   - **Acceptance Gate**: Full laps completed well under 60 seconds (`~28–38 s/lap`) across all courses with `0` off-track exits and `0` lost-lane frames.

---

### Tier 3: Offline Real-Car FPV Video Regression

Every physical run recorded via `SessionLogger` produces an unmodified `original.mp4`. The regression protocol replays recorded physical runs covering challenging real-world conditions (tight 180-degree hairpins, morning window backlight, evening indoor lighting, and off-board floor excursions):

```bash
.venv/bin/python -m src.benchmark.sim_runner \
  --config configs/apex_v2_precision.json \
  --videos races/20261229-223702/original.mp4 \
  --record output/replay-check
```

- **Acceptance Gate**:
  - Continuous tracking (`0` mid-hairpin `LOST` drops) on valid on-track recordings (`> 96%` tracking).
  - Prompt `LOST` transition and `speed = 0%` stop when the vehicle leaves the poster board onto room floor tiles.
  - Real-time processing latency `< 5 ms/frame` (`> 200 FPS` offline throughput on laptop CPU).

---

### Tier 4: Supervised Physical Hardware Acceptance Protocol

Physical trials follow a strict three-stage safety progression (`src/hardware/drive_v2.py` with optional `--phone`):

1. **Stage A – Stationary Dry-Run Preflight (`--dry-run --preview`)**:
   - Connects to `rtsp://172.16.11.1/live/ch00_1` without sending UDP motor packets.
   - Operator verifies yellow centerline overlay, blue/green border dots, `dark_on_light` polarity lock, and expected `wheel`/`speed` HUD values on both straights and turns.
2. **Stage B – Short Supervised Turn Check (`--seconds 15 --preview --record output/real-v2`)**:
   - Requires explicit `YES` operator confirmation with physical power switch accessible.
   - Verifies clean entry and exit through Turn 1 and the 180-degree hairpin, plus instant neutral stop (`byte 128`, 10-packet burst) on `Q`/`Esc` or timer completion.
3. **Stage C – Full Autonomous 60s Race (`--seconds 60 --preview --record output/real-v2`)**:
   - Zero human intervention during driving.
   - Records synchronized `original.mp4`, `overlay.mp4`, and frame-aligned `commands.csv` with variable playback intervals from host capture times. Check the capture indices for gaps.


## Submission checks

The final automated suite passed 94 tests on the development Mac. Tests include HTTP endpoints on loopback, the single-thread camera configuration, stop and reacquisition, and variable-rate MP4 export. Loopback permission is required. The 5 ms offline processing target above remains a stretch goal. See [measured results](FINAL_RESULTS.md).

The iPhone displayed the live simulation and changing telemetry over its personal hotspot. The first Wi-Fi network failed to connect. For a repeat check, launch the simulation with `--phone`. Confirm that the phone displays the same steering and speed as the laptop, then request a stop and verify that the session ends. Repeat in camera-only mode before a supervised physical run. Never rely on the phone alone for emergency shutdown.
