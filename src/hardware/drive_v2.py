"""Run APEX v2 DrivingPipeline on the physical RC car (or safe --dry-run preview).

Examples:
  # Safe stationary camera preview (NEVER sends motor commands):
  .venv/bin/python -m src.hardware.drive_v2 --config configs/apex_v2_precision.json --dry-run --preview

  # Full 60s autonomous recorded race (starts after typing YES, Q/Esc stops immediately):
  .venv/bin/python -m src.hardware.drive_v2 --config configs/apex_v2_precision.json --seconds 60 --preview --record output/real-v2
"""

from __future__ import annotations

import argparse
from contextlib import ExitStack
import json
from datetime import datetime
from pathlib import Path
from time import perf_counter, sleep

import cv2

from src.core import ApexConfig
from src.hardware.rc_backend import PhysicalCarBackend
from src.pipeline import DrivingPipeline
from src.recording.session_logger import SessionLogger

WINDOW = "APEX v2 - Q or Esc to stop"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path("configs/apex_v2_precision.json"))
    parser.add_argument("--seconds", type=float, default=60.0, help="Max drive duration (0..600)")
    parser.add_argument("--speed-cap", type=float, default=100.0, help="Upper cap on speed %% (0..100)")
    parser.add_argument("--dry-run", action="store_true", help="Camera/overlay only, never send UDP commands")
    parser.add_argument("--preview", action="store_true", help="Show live preview window")
    parser.add_argument("--record", type=Path, default=None, help="Directory to save original.mp4, overlay.mp4, commands.csv")
    parser.add_argument("--phone", action="store_true", help="Share the live dashboard on trusted Wi-Fi")
    parser.add_argument("--simulate", action="store_true", help="Run the pink board simulator without a physical car")
    args = parser.parse_args()

    if not (0.0 < args.seconds <= 600.0):
        parser.error("--seconds must be in (0, 600].")

    cfg = ApexConfig.from_json(args.config)
    mode = "simulation" if args.simulate else ("camera" if args.dry_run else "car")
    with ExitStack() as stack:
        panel = None
        if args.phone:
            from src.web.precision import Dashboard
            panel = stack.enter_context(Dashboard(mode))
        run_session(args, cfg, panel)


def run_session(args, cfg, panel):
    if args.simulate:
        from src.simulation.board import BoardSimBackend
        backend = BoardSimBackend(track_name="pink_70x100", duration_s=args.seconds,
                                  car_model=cfg.car_model, rtsp_fidelity=True, window_glare=True)
        if panel:
            input("Open the dashboard and press Enter here to start simulation. ")
    else:
        backend = PhysicalCarBackend(cfg.car_model, cfg.safety, dry_run=args.dry_run)
    if not args.dry_run and not args.simulate:
        answer = input(
            f"Physical car mode using {args.config} for up to {args.seconds:.1f}s.\n"
            "Confirm track is clear and power switch is within reach. Type YES to start: "
        )
        if answer.strip() != "YES":
            print("Cancelled. No motor commands sent.")
            return

    if panel and panel.stop.is_set():
        return
    pipe = DrivingPipeline(cfg)
    deadline: float | None = None

    def on_step(pkt, lane, cmd, overlay) -> bool:
        nonlocal deadline
        if deadline is None:
            # Start the drive timer only after the camera delivers its first frame,
            # so RTSP connection time never eats into the requested run duration.
            deadline = perf_counter() + args.seconds
        elapsed = perf_counter() - (deadline - args.seconds)
        if args.simulate:
            sleep(max(0.0, pkt.timestamp - elapsed))
            elapsed = pkt.timestamp
        if panel:
            panel.publish(overlay, lane, cmd, elapsed)
            if panel.stop.is_set():
                return False
        if args.preview and overlay is not None:
            cv2.imshow(WINDOW, overlay)
            if cv2.waitKey(1) & 0xFF in (27, ord("q")):
                return False
            if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                return False
        return args.simulate or perf_counter() < deadline

    def cancelled():
        return (panel is not None and panel.stop.is_set()) or (
            not args.simulate and deadline is not None and perf_counter() >= deadline)

    out_dir = None
    try:
        with backend:
            meta = backend.metadata()
            if args.record is not None:
                stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
                out_dir = args.record / stamp
                out_dir.mkdir(parents=True, exist_ok=False)
                cfg.to_json(out_dir / "config.json")
                (out_dir / "run.json").write_text(json.dumps(dict(
                    mode="simulation" if args.simulate else ("camera" if args.dry_run else "car"),
                    seconds=args.seconds, speed_cap=args.speed_cap, reported_fps=meta.fps,
                ), indent=2), encoding="utf-8")
                with SessionLogger(out_dir, meta.width, meta.height, meta.fps) as logger:
                    metrics = pipe.run(backend, logger=logger, speed_cap=args.speed_cap, on_step=on_step, cancelled=cancelled)
                print(f"Saved recording to {out_dir}")
            else:
                metrics = pipe.run(backend, speed_cap=args.speed_cap, on_step=on_step, cancelled=cancelled)
        if out_dir and not args.simulate and metrics.total_frames >= 2:
            from src.recording.timing import export
            export(out_dir, out_dir / "synced")
            print(f"Time-aligned race files saved to {out_dir / 'synced'}")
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
