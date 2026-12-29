"""Benchmark our APEX v2 DrivingPipeline on local tracks or real poster-board tracks.

Usage examples:
  python -m src.benchmark.sim_runner --local practice compact --duration 60
  python -m src.benchmark.sim_runner --ref-sim /path/to/Autonomous-RC --boards pink_70x100 white_70x100_a white_70x100_b white_45x130
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

from src.core import ApexConfig
from src.pipeline import DrivingPipeline
from src.recording.session_logger import SessionLogger
from src.simulation.backends import ExternalBoardSimBackend, LocalSimBackend, VideoFileBackend


def run_one(
    cfg: ApexConfig,
    backend: LocalSimBackend | ExternalBoardSimBackend | VideoFileBackend,
    *,
    speed_cap: float = 100.0,
    record_dir: Path | None = None,
    source_label: str | None = None,
) -> dict[str, Any]:
    pipeline = DrivingPipeline(cfg)
    with backend:
        meta = backend.metadata()
        if record_dir is not None:
            with SessionLogger(record_dir, meta.width, meta.height, meta.fps) as logger:
                metrics = pipeline.run(backend, logger=logger, speed_cap=speed_cap)
        else:
            metrics = pipeline.run(backend, speed_cap=speed_cap)
        rep = backend.report() if hasattr(backend, "report") else {
            "source": "recorded_video",
            "video": source_label or "",
            "fps_source": round(meta.fps, 2),
        }
    rep.update({
        "frames": metrics.total_frames,
        "tracking_pct": round(metrics.tracking_pct, 1),
        "holding_frames": metrics.holding_frames,
        "lost_frames": metrics.lost_frames,
        "avg_latency_ms": round(metrics.avg_latency_ms, 2),
        "avg_fps": round(metrics.avg_fps, 1),
        "steering_zigzag": round(metrics.steering_zigzag, 2),
        "wheel_range": f"{metrics.wheel_min:.1f}-{metrics.wheel_max:.1f}",
        "speed_range": f"{metrics.speed_min:.1f}-{metrics.speed_max:.1f}",
    })
    return rep


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("configs/apex_v2.json"))
    parser.add_argument("--duration", type=float, default=60.0)
    parser.add_argument("--speed-cap", type=float, default=100.0)
    parser.add_argument("--direction", choices=("cw", "ccw"), default="cw")
    parser.add_argument("--local", nargs="*", default=None, help="Local tracks: practice compact")
    parser.add_argument("--ref-sim", type=Path, default=None, help="Path to Autonomous-RC checkout")
    parser.add_argument(
        "--boards",
        nargs="*",
        default=["pink_70x100", "white_70x100_a", "white_70x100_b", "white_45x130"],
    )
    parser.add_argument("--ref-config", type=str, default="config.live_v8.yaml")
    parser.add_argument("--real-car-physics", action="store_true", help="Use config's physical byte ranges & empirical floor speeds")
    parser.add_argument("--rtsp-fidelity", action="store_true", help="Simulate H.264 YUV420p 4:2:0 chroma subsampling")
    parser.add_argument("--window-glare", action="store_true", help="Simulate specular window glare on board")
    parser.add_argument("--randomize", action="store_true")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--videos", nargs="*", type=Path, default=None, help="Recorded FPV .mp4 files to benchmark/annotate")
    parser.add_argument("--record", type=Path, default=None, help="Optional output folder for video/CSV")
    parser.add_argument("--out-json", type=Path, default=None)
    args = parser.parse_args()

    cfg = ApexConfig.from_json(args.config)
    results: list[dict[str, Any]] = []

    if args.videos:
        for vid_path in args.videos:
            v_backend = VideoFileBackend(vid_path, fallback_fps=cfg.camera.fps)
            rec = (args.record / f"video_{vid_path.stem}") if args.record else None
            res = run_one(cfg, v_backend, speed_cap=args.speed_cap, record_dir=rec, source_label=str(vid_path))
            results.append(res)
            print(json.dumps(res, ensure_ascii=False))

    if args.local is not None:
        tracks = args.local or ["practice", "compact"]
        for name in tracks:
            backend = LocalSimBackend(name, duration_s=args.duration, reverse=(args.direction == "ccw"))
            rec = (args.record / f"local_{name}_{args.direction}") if args.record else None
            res = run_one(cfg, backend, speed_cap=args.speed_cap, record_dir=rec)
            results.append(res)
            print(json.dumps(res, ensure_ascii=False))

    if args.ref_sim is not None:
        for board in args.boards:
            backend = ExternalBoardSimBackend(
                args.ref_sim,
                track_name=board,
                direction=args.direction,
                duration_s=args.duration,
                config_file=args.ref_config,
                seed=args.seed,
                randomize=args.randomize,
                car_model=cfg.car_model if args.real_car_physics else None,
                rtsp_fidelity=args.rtsp_fidelity,
                window_glare=args.window_glare,
            )
            rec = (args.record / f"board_{board}_{args.direction}") if args.record else None
            res = run_one(cfg, backend, speed_cap=args.speed_cap, record_dir=rec)
            results.append(res)
            print(json.dumps(res, ensure_ascii=False))

    if not results:
        parser.error("Provide --local, --ref-sim, and/or --videos.")

    if args.out_json is not None:
        args.out_json.parent.mkdir(parents=True, exist_ok=True)
        args.out_json.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
