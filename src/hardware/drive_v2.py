"""Run APEX v2 DrivingPipeline on the physical RC car (or safe --dry-run preview).

Examples:
  # Safe stationary camera preview (NEVER sends motor commands):
  .venv/bin/python -m src.hardware.drive_v2 --config configs/apex_v2_real_car.json --dry-run --preview

  # Short supervised driving run (starts only after pressing Y, Q/Esc stops immediately):
  .venv/bin/python -m src.hardware.drive_v2 --config configs/apex_v2_real_car.json --seconds 5 --preview --record output/real-v2
"""

from __future__ import annotations

import argparse
from datetime import datetime
from pathlib import Path
from time import perf_counter

import cv2

from src.core import ApexConfig
from src.hardware.rc_backend import PhysicalCarBackend
from src.pipeline import DrivingPipeline
from src.recording.session_logger import SessionLogger

WINDOW = "APEX v2 - Q or Esc to stop"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("configs/apex_v2_real_car.json"))
    parser.add_argument("--seconds", type=float, default=90.0, help="Max drive duration (0..600)")
    parser.add_argument("--speed-cap", type=float, default=100.0, help="Upper cap on speed %% (0..100)")
    parser.add_argument("--dry-run", action="store_true", help="Camera/overlay only, never send UDP commands")
    parser.add_argument("--experimental-trial", action="store_true", help="Explicit opt-in to an unvalidated short trial")
    parser.add_argument("--preview", action="store_true", help="Show live preview window")
    parser.add_argument("--record", type=Path, default=None, help="Directory to save original.mp4, overlay.mp4, commands.csv")
    args = parser.parse_args()

    if not (0.0 < args.seconds <= 600.0):
        parser.error("--seconds must be in (0, 600].")

    cfg = ApexConfig.from_json(args.config)
    if not args.dry_run:
        if not args.experimental_trial or args.seconds > 10 or not args.preview:
            parser.error("Independent detector is unvalidated on hardware; use --dry-run, or an explicit supervised --experimental-trial --seconds <=10 --preview")
        if cfg.car_model.max_throttle_byte > 148 or args.speed_cap > 48:
            parser.error("Experimental trial requires max throttle byte <=148 and --speed-cap <=48")
        answer = input(
            f"Physical car mode using {args.config} for up to {args.seconds:.1f}s.\n"
            "Confirm track is clear and power switch is within reach. Type YES to start: "
        )
        if answer.strip() != "YES":
            print("Cancelled. No motor commands sent.")
            return

    backend = PhysicalCarBackend(cfg.car_model, cfg.safety, dry_run=args.dry_run)
    pipe = DrivingPipeline(cfg)
    deadline: float | None = None

    def on_step(pkt, lane, cmd, overlay) -> bool:
        nonlocal deadline
        if deadline is None:
            # Start the drive timer only after the camera delivers its first frame,
            # so RTSP connection time never eats into the requested run duration.
            deadline = perf_counter() + args.seconds
        if args.preview and overlay is not None:
            cv2.imshow(WINDOW, overlay)
            if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                return False
            if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                return False
        return perf_counter() < deadline

    try:
        with backend:
            meta = backend.metadata()
            if args.record is not None:
                stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
                out_dir = args.record / stamp
                with SessionLogger(out_dir, meta.width, meta.height, meta.fps) as logger:
                    metrics = pipe.run(backend, logger=logger, speed_cap=args.speed_cap, on_step=on_step)
                print(f"Saved recording to {out_dir}")
            else:
                metrics = pipe.run(backend, speed_cap=args.speed_cap, on_step=on_step)
        print(
            f"Done: frames={metrics.total_frames} tracked={metrics.tracking_pct:.1f}% "
            f"holding={metrics.holding_frames} lost={metrics.lost_frames} "
            f"avg_lat={metrics.avg_latency_ms:.2f}ms fps={metrics.avg_fps:.1f}"
        )
    finally:
        if args.preview:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
