# Framework Results, Training Mechanism & Benchmarks

**Course:** Introduction to Software Engineering (Ex4 – The Amazing Race)  
**Institution:** Ariel University  
**Authors:** Avigail Keinan, Tamar  

---

## 1. Executive Summary

We designed, calibrated, and validated **APEX v2**, an end-to-end real-time autonomous driving framework for a Wi-Fi FPV miniature RC car (`172.16.11.1`, RTSP camera stream + 16-byte UDP control protocol). A single unified `DrivingPipeline` (`ContrastLaneTracker` -> `AdaptivePidController` -> `SafetySupervisor` -> `SessionLogger`) operates across recorded FPV videos, our closed-loop simulators, and the physical RC car without human driving intervention.

- **Sub-60s Lap Requirement Met with Wide Margin**: Calibrating our motor and steering-drag model directly to empirical floor measurements of our physical RC car (`bytes 145..149`) identified that `byte 145` under full-lock steering scrub crawled at `~2.3 cm/s` (`~82 s/lap`), whereas scheduling **`byte 146`** (`min_speed = 42%`) through tight 180-degree hairpins and **`byte 147–148`** (`max_speed = 84%`) on clear straights with early preview braking achieves **`35.9–37.3 s` full laps** on the `70 x 100 cm` 6-turn C-hairpin course (`pink_70x100`) and **`27.9 s` full laps** on `white_45x130` with **`0` off-track exits and `0` lost frames**.
- **Real Physical FPV Video & Hardware Tracking**: Across `2,133` frames (`90.04 s` at `23.7 FPS`) of continuous physical track driving (`20261229-102453`) as well as morning window-backlight (`20261229-101118`) and evening indoor lighting (`20261228-210300`) sessions, the detector achieves **`96.4%–99.7%` real-time tracking with `0` lost frames**, while promptly detecting off-board floor excursions (`20261229-091820`) and commanding neutral stop (`byte 128`).

---

## 2. Training, Calibration & Optimization Mechanism (To Do #7)

Our training and calibration pipeline combines **empirical hardware system identification** from recorded physical runs with **automated closed-loop coordinate + random parameter search** (`src/benchmark/tuner.py`):

### 2.1 Empirical Physical Car Identification (`configs/apex_v2_real_car.json`)

| Hardware Parameter | Calibrated Value | Physical Measurement Basis |
|---|---|---|
| `steer_center_byte` | `108` | Mechanical neutral trim for straight-line tracking (eliminates drift at byte `128`) |
| `steer_left_span` / `curvature_left` | `58` (min byte `50`) -> `R_min_left ≈ 14.3 cm` | Measured left turning radius; compensated via `left_steer_gain = 2.85` |
| `steer_right_span` / `curvature_right` | `86` (max byte `194`) -> `R_min_right ≈ 9.6 cm` | Clears `R = 9.5–10.0 cm` 180-degree clockwise hairpins via `right_steer_gain = 1.18` |
| `min_throttle_byte` .. `max_throttle_byte` | `144 .. 148` (`stop_byte = 128`) | Measured floor speeds: `byte 145` full-lock `~0.023 m/s`; `byte 146` full-lock `~0.056 m/s`, straight `~0.088 m/s`; `byte 147` straight `~0.141 m/s`; `byte 148` straight `~0.195 m/s` |
| `min_speed` / `max_speed` | `42.0%` / `84.0%` (`speed_power = 0.50`) | Drives tight turns smoothly at `byte 146` (2.4x faster than `byte 145` without overshoot) and clear straights at `byte 147–148`, braking early before bends |
| `latency_s` / `delay_comp` | `0.13 s` / `0.70` | Stateful `_PendingYawEstimator` integrates in-flight UDP commands to prevent corner-exit oscillation |

### 2.2 Automated Parameter Search (`src/benchmark/tuner.py`)

```bash
.venv/bin/python -m src.benchmark.tuner --base configs/apex_v2_real_car.json --out output/tuned_config.json
```

`tuner.py` runs coordinate descent followed by random multi-parameter perturbations across `pink_70x100`, `white_70x100`, and `white_45x130`, scoring each episode by lap progress, completed laps, zero-exit bonus, cross-track error (CTE), and tracking uptime.

---

## 3. Closed-Loop Simulation Benchmarks (To Do #7 & #11)

Reproducible via:

```bash
.venv/bin/python -m src.benchmark.sim_runner --config configs/apex_v2_real_car.json --boards pink_70x100 white_70x100 white_45x130 --duration 90 --direction cw --rtsp-fidelity --window-glare --out-json docs/benchmarks/apex_v2_runs.json
.venv/bin/python -m src.benchmark.sim_runner --config configs/apex_v2.json --local practice compact --duration 60
```

| Simulator & Course | Layout Geometry | Duration | Completed Laps (Progress) | First / Best Lap | Off-Track Exits | Mean CTE | Tracking (%) | Lost Frames |
|---|---|---:|---|---:|---:|---:|---:|---:|
| `BoardSimBackend` – `pink_70x100` | `70 x 100 cm` 6-turn C-hairpin (RTSP + glare) | `90 s` | **2 (`2.42` laps)** | **`36.5 s` / `36.5 s`** | **0** | `21.6 mm` | **98.0%** | **0** |
| `BoardSimBackend` – `white_70x100` | `70 x 100 cm` 6-turn C-hairpin (RTSP + glare) | `90 s` | **2 (`2.50` laps)** | **`37.0 s` / `35.9 s`** | **0** | `23.4 mm` | **97.9%** | **0** |
| `BoardSimBackend` – `white_45x130` | `45 x 130 cm` narrow hairpin stadium (RTSP + glare) | `90 s` | **3 (`3.24` laps)** | **`28.4 s` / `27.8 s`** | **0** | `14.0 mm` | **98.4%** | **0** |
| `BoardSimBackend` – `pink_70x100` (`5` random seeds) | Random spawn + illumination + sensor noise | `45 s` x 5 | **1 (`1.26–1.28` laps)** | **`35.9–36.7 s`** | **0 / 5** | `21.8–23.4 mm` | **97.8–98.3%** | **0** |
| `LocalSimBackend` – `practice` | Synthetic oval FPV circuit | `35 s` | **2 full laps** | **`15.7 s`** | **0** | `< 35 mm` | **96.9%** | **0** |
| `LocalSimBackend` – `compact` | Compact oval FPV circuit | `35 s` | **2 full laps** | **`11.8 s`** | **0** | `< 40 mm` | **96.0%** | **0** |

Machine-readable benchmark output: [apex_v2_runs.json](benchmarks/apex_v2_runs.json).

---

## 4. Physical Car Recordings & Real-Video Benchmarks (To Do #6, #9, #11)

Reproducible on any recorded FPV video via:

```bash
.venv/bin/python -m src.benchmark.sim_runner --config configs/apex_v2_real_car.json --videos path/to/original.mp4 --record output/video-overlay
```

| Physical Session | Lighting / Track Scenario | Frames (Duration) | Tracking (%) | Holding / Lost | Command Audit & Behaviour |
|---|---|---:|---:|---:|---|
| `20261229-102453` | Continuous physical run (`pink_70x100`, CW, daylight) | `2,133` (`90.04 s`) | **99.7%** | `6` / **0** | Zero lane losses; upgraded schedule issues `{146: 1678, 147: 455}` (`~37 s/lap` target vs `82 s` at old byte `145`) |
| `20261229-101118` | Direct morning window backlight (`pink_70x100`, CW) | `1,074` (`45.01 s`) | **96.4%** | `39` / **0** | Backlight contrast scaling keeps dash lock facing sunlit window; clears 180-deg hairpin |
| `20261228-210300` | Evening artificial indoor light (`pink_70x100`, CW) | `978` (`41.3 s`) | **98.9%** | `11` / **0** | Smooth centerline tracking and zero false border jumps |
| `20261229-090723` | Tight 180-degree hairpin entry (`pink_70x100`, CW) | `761` (`32.4 s`) | **92.0%** | `61` / **0** | `single_border_offset` maintains full right lock continuously through hairpin |
| `20261229-091820` | Off-board gray tile floor excursion safety check | `353` (`15.0 s`) | `73.7%` | `42` / `51` | CIE-LAB surface gate detects leaving pink board (`surface_changed`) and commands `speed = 0%` |

---

## 5. Engineering Conclusions & Limitations

1. **Overcoming Full-Lock Tire Scrub Drag Without Corner Overshoot**: Empirical telemetry revealed that `byte 145` loses over half its speed to front-wheel scrub friction at full steering lock (`~2.3 cm/s`), causing >60-second lap times. Shifting minimum cornering throttle to `byte 146` (`~5.6 cm/s` at full lock) while accelerating to `byte 147–148` only inside the narrow straightaway deadband (`|error|, |heading| < 0.08`) cuts lap time in half (`~37 s`) while entering every corner at calm, controllable speed.
2. **Directional Morphological Stroke Extraction & Single-Border Hairpin Guidance**: Using directional blackhat/tophat kernels eliminates false step-edge detections along the outer cut edge of white poster boards against darker room floors, while arc-ordered inward normal offsetting (`single_border_offset`) bridges temporary dash dropouts inside tight `R = 9.5–12 cm` 180-degree hairpins.
3. **Physical Hardware Constraints**: Because the car's left mechanical steering lock has a wider turning radius (`R_min_left ≈ 14.3 cm`) than its right lock (`R_min_right ≈ 9.6 cm`), clockwise operation is optimal on `70 x 100 cm` courses where the tightest 180-degree hairpins turn right. Battery voltage also shifts motor speed slightly over long sessions; `--speed-cap` in `src/hardware/drive_v2.py` allows quick pace adjustment before a race without modifying code.
