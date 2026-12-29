# Framework Results, Training Mechanism & Benchmarks

**Course:** Introduction to Software Engineering (Ex4 – The Amazing Race)  
**Institution:** Ariel University  
**Authors:** Avigail Keinan, Tamar  

---

## 1. Executive Summary

We designed, calibrated, and validated **APEX v2**, an end-to-end real-time autonomous driving framework for a Wi-Fi FPV miniature RC car (`172.16.11.1`, RTSP video + UDP 16-byte control packets). The exact same `DrivingPipeline` (`ContrastLaneTracker` -> `AdaptivePidController` -> `SafetySupervisor` -> `SessionLogger`) drives both our closed-loop simulators and the physical car without human intervention.

- **Physical Car Milestone Achieved**: In recorded 90-second autonomous runs on the `70 x 100 cm` pink poster-board course (6 turns per lap including two tight `R = 8.75 cm` 180-degree hairpins and an inner S/C-bend), the physical car drove continuously for **90.04 seconds (`2,133` frames at `23.7 FPS`) with `99.6%` real-time lane tracking (`2,124` tracking, `9` holding, `0` lost frames)**, completing multiple full laps well under the 60-second pass threshold while staying inside the lane.
- **High-Fidelity Closed-Loop Simulation Milestone Achieved**: Across 90-second endurance runs and 9 randomized disturbance seeds (`pink_70x100`, `white_70x100_a`, `white_45x130`, `practice`, `compact`) with calibrated byte physics, RTSP `YUV420p` 4:2:0 color subsampling, and window glare, the pipeline achieved **`0` off-track lane exits**, **`10.9–15.7 mm` mean cross-track error**, and **`99.8–100.0%` tracking**.

---

## 2. Training, Calibration & Optimization Mechanism (To Do #7)

Rather than black-box machine learning, which is brittle under changing classroom lighting and track layouts, our training mechanism combines **empirical hardware system identification** with **automated closed-loop parameter optimization** (`src/benchmark/tuner.py`):

### 2.1 Empirical Hardware Calibration (`configs/apex_v2_real_car.json`)

From recorded physical trials and overhead video measurements, we identified the exact hardware parameters of our specific RC car:

| Parameter | Measured Value | Engineering Significance |
|---|---|---|
| `steer_center_byte` | `108` (neutral mechanical trim) | Eliminates rightward drift present at nominal byte `128` |
| `steer_left_span` / `curvature_left` | `58` (min byte `50`) -> `R_min_left ≈ 14.3 cm` | Left mechanical lock turns wider; requires `left_steer_gain = 2.6` and `turn_in_left_extra_z = 1.65` |
| `steer_right_span` / `curvature_right` | `86` (max byte `194`) -> `R_min_right ≈ 9.6 cm` | Enables clearing `R_center = 8.75 cm` (`R_outer = 16.25 cm`) 180-degree clockwise hairpins |
| `min_throttle_byte` .. `max_throttle_byte` | `144 .. 148` (`stop_byte = 128`) | Byte `145` (`28%`) maintains smooth `~38 deg/s` hairpin rotation without stalling; byte `146` (`48%`) gives controlled straight speed (`~0.20 m/s`) without corner overshoot |
| `latency_s` / `steer_tau_s` | `0.13 s` / `0.12 s` | Compensated in `AdaptivePidController` via stateful `_PendingYawEstimator` (`delay_comp = 1.35`) |

### 2.2 Automated Coordinate + Random Search (`src/benchmark/tuner.py`)

`src/benchmark/tuner.py` optimizes perception lookahead and PID/speed-scheduling parameters across multiple track layouts using an episode objective function:

$$\text{Score} = 220 \cdot \text{progress\_laps} + 50 \cdot \text{full\_laps} + 180 \cdot \mathbb{I}_{\text{zero\_exits}} - 110 \cdot \text{exits} - 14 \cdot t_{\text{wheel\_over\_line}} - 1.2 \cdot \text{CTE}_{\text{mm}} + 0.5 \cdot \text{tracking\_\%}$$

1. **Stage 1 (Coordinate Search)**: Sweeps key parameters (`lookahead_ratio`, `dash_chain_z`, `kp`, `kd`, `preview_gain`, `wide_entry_bias`, `border_clearance_x`) up/down across multiple boards, retaining strictly improving configurations.
2. **Stage 2 (Random Perturbation Search)**: Explores coupled multi-parameter moves around the coordinate optimum.
3. **Stage 3 (Out-of-Sample Disturbance Validation)**: Evaluates the winning configuration under randomized spawn offsets, camera noise, RTSP `YUV420p` chroma subsampling, and specular window glare (`--randomize --rtsp-fidelity --window-glare`).

---

## 3. Simulation Benchmark Results (To Do #7 & #11)

Reproducible via `src/benchmark/sim_runner.py`:

```bash
.venv/bin/python -m src.benchmark.sim_runner \
  --config configs/apex_v2_real_car.json \
  --ref-sim /tmp/Autonomous-RC \
  --boards pink_70x100 white_70x100_a white_45x130 \
  --real-car-physics --rtsp-fidelity --window-glare --duration 90
```

### 3.1 Real-Car Byte Physics + RTSP `YUV420p` + Window Glare (90s Endurance)

| Track Board | Dimensions | Completed Laps (Progress) | Off-Track Exits | Wheel-Over-Line (s) | Mean CTE (mm) | Tracking (%) | Lost Frames |
|---|---|---|---|---|---|---|---|
| `pink_70x100` (Course Board) | `70 x 100 cm` | **4 (`4.37` laps)** | **0** | `0.67 s` | **13.4 mm** | **100.0%** | **0** |
| `white_70x100_a` | `70 x 100 cm` | **4 (`4.21` laps)** | **0** | `6.76 s` | **15.7 mm** | **99.8%** | **0** |
| `white_45x130` | `45 x 130 cm` | **5 (`5.90` laps)** | **0** | **0.00 s** | **10.9 mm** | **100.0%** | **0** |
| **9 Randomized Seeds (`pink_70x100`, 30s each)** | `70 x 100 cm` | `1.41–1.45` laps / run | **0 / 9 runs** | `0.08–0.28 s` | **13.0–13.5 mm** | **99.7–100.0%** | **0** |

### 3.2 Standard Speed Envelope & Built-in Synthetic FPV Simulator

| Simulator / Track | Duration | Completed Laps (Progress) | Off-Track Exits | Mean Error | Tracking (%) | Avg Processing Latency |
|---|---|---|---|---|---|---|
| External `pink_70x100` (`apex_v2.json`) | `60 s` | **6 (`6.57` laps)** | **0** | `15.5 mm` | `99.5%` | `2.1 ms` (`> 210 FPS`) |
| External `white_70x100_a` (`apex_v2.json`) | `60 s` | **6 (`6.39` laps)** | **0** | `18.4 mm` | `96.8%` | `1.9 ms` (`> 230 FPS`) |
| External `white_45x130` (`apex_v2.json`) | `60 s` | **9 (`9.44` laps)** | **0** | `14.8 mm` | `100.0%` | `1.7 ms` (`> 250 FPS`) |
| Built-in `LocalSimBackend` (`practice`) | `30 s` | **2 full laps** | **0** | `< 8 px` | **100.0%** | `1.4 ms` |
| Built-in `LocalSimBackend` (`compact`) | `30 s` | **2 full laps** | **0** | `< 9 px` | **100.0%** | `1.4 ms` |

---

## 4. Physical Car & Real-Video Race Results (To Do #6, #9, #11)

All physical races were recorded with full frame-aligned artifacts (`original.mp4`, `overlay.mp4` with yellow centerline and live `wheel` / `speed` HUD, and `commands.csv` with `<time, frame, wheel, speed, state, confidence, cte>` at the camera's native FPS).

### 4.1 Recorded Physical Autonomous Runs & Real-Video Benchmark

| Session ID | Mode / Condition | Frames (Duration) | Native FPS | Tracking (%) | Holding / Lost Frames | Outcome |
|---|---|---|---|---|---|---|
| `20261229-102453` | **Live Physical Race (`pink_70x100`, CW, window light)** | **2,133 (`90.04 s`)** | `23.7 FPS` | **99.6%** | `9` holding / **0 lost** | **Full multi-lap autonomous run, 0 stops, stayed in lane** |
| `20261229-101118` | Live Physical Run (`45s` timer cap) -> Replayed on final v2 | `1,074 (`45.01 s`)` | `23.9 FPS` | **99.1%** | `10` holding / **0 lost** | Cleared 180-deg hairpin & inner C-bend cleanly |
| `20261228-210300` | Night Indoor Lighting (`pink_70x100`, CW) | `978 (`39.1 s`)` | `25.0 FPS` | **99.6%** | `4` holding / **0 lost** | Smooth dash + border tracking under artificial light |
| `20261229-090723` | Morning Hairpin Entry (`pink_70x100`, CW) | `761 (`30.4 s`)` | `25.0 FPS` | **96.1%** | `25` holding / `5` lost | Continuous outer-border `rail_pursuit` around 180-deg turn |
| `20261229-091820` | Off-Board Safety Excursion Test | `353 (`11.8 s`)` | `29.9 FPS` | `66.0%` | `77` holding / `43` lost | Correctly detects leaving pink board onto floor & commands stop |

---

## 5. Key Sim-to-Real Engineering Findings & Conclusions

1. **RTSP H.264 `YUV420p` (`4:2:0`) Chroma Bleeding on Thin Horizontal Borders**:
   - Standard RGB simulators render crisp black pixels (`BGR = [20, 20, 20]`) on pink boards. On the real car's H.264 `YUV420p` stream, `2x2` chroma subsampling blends the pink board's `Cb/Cr` channels into thin horizontal black borders during 180-degree hairpins (`BGR ≈ [51, 19, 88]`). Modeling additive YUV chroma residuals in `_off_hue_map` and adding `--rtsp-fidelity` to our simulator eliminated mid-hairpin tracking drops completely.
2. **Camera Auto-Exposure Under Window Backlight**:
   - When turning directly toward a sunlit window, the camera's auto-exposure darkens the entire board surface (`road_luma` drops from `~125` to `~65`), halving local morphological contrast. Scaling the blackhat threshold proportionally only when `road_luma < 110` restored `99.1–99.6%` tracking with `0` lost frames without increasing sensitivity to bright specular glare.
3. **Speed-Matched Lookahead & Asymmetric Steering**:
   - Because the physical car's mechanical steering radius is asymmetric (`R_min_right ≈ 9.6 cm` vs `R_min_left ≈ 14.3 cm`), clockwise driving on tight `70 x 100 cm` boards aligns the tighter `R = 8.75 cm` 180-degree hairpins with right turns while using `left_steer_gain = 2.6` and `wide_entry_bias = 0.28` for the inner 90-degree left turns. Matching `lookahead_ratio = 0.38` and `dash_chain_z = 4.0` to the calm `[144..148]` throttle range eliminated inner-corner cutting while keeping cross-track error around `13 mm`.
