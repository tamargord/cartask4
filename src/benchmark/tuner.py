"""Automated parameter search for APEX v2 (coordinate + random search, zero ML)."""

from __future__ import annotations

import argparse
from dataclasses import replace
import json
from pathlib import Path
import random
from typing import Any

from src.core import ApexConfig
from src.pipeline import DrivingPipeline
from src.simulation.backends import ExternalBoardSimBackend


DEFAULT_BOARDS = ["pink_70x100", "white_70x100_a", "white_70x100_b", "white_45x130"]


def _score_report(rep: dict[str, Any], tracking_pct: float) -> float:
    laps = float(rep["laps_completed"])
    progress = float(rep["progress_laps"])
    exits = int(rep["off_track_events"])
    exit_s = float(rep.get("off_track_seconds", 0.0))
    wheel_s = float(rep.get("wheel_over_line_s", 0.0))
    cte_mm = float(rep.get("mean_cte_mm", 100.0))
    cuts = int(rep.get("shortcut_events", 0))
    score = 220.0 * progress + 50.0 * laps
    if exits == 0 and cuts == 0 and rep.get("failure_reason") is None and progress >= 0.5:
        score += 180.0
    score -= 110.0 * exits + 30.0 * exit_s + 14.0 * wheel_s + 180.0 * cuts
    score -= 1.2 * cte_mm
    score += 0.5 * tracking_pct
    if rep.get("failure_reason") == "left_world":
        score -= 260.0
    return score


def evaluate(
    cfg: ApexConfig,
    ref_sim: Path,
    boards: list[str],
    *,
    duration_s: float = 20.0,
    direction: str = "cw",
    ref_config: str = "config.live_v6.yaml",
    randomize: bool = False,
    seed: int = 0,
) -> tuple[float, list[dict[str, Any]]]:
    total = 0.0
    rows: list[dict[str, Any]] = []
    for board in boards:
        backend = ExternalBoardSimBackend(
            ref_sim,
            track_name=board,
            direction=direction,
            duration_s=duration_s,
            config_file=ref_config,
            seed=seed,
            randomize=randomize,
        )
        pipe = DrivingPipeline(cfg)
        with backend:
            metrics = pipe.run(backend)
            rep = backend.report()
        rep["tracking_pct"] = round(metrics.tracking_pct, 1)
        rep["zigzag"] = round(metrics.steering_zigzag, 2)
        s = _score_report(rep, metrics.tracking_pct)
        rep["tune_score"] = round(s, 1)
        total += s
        rows.append(rep)
    return total / max(1, len(boards)), rows


def _apply(cfg: ApexConfig, updates: dict[str, float]) -> ApexConfig:
    vis = dict(cfg.vision.__dict__)
    ctl = dict(cfg.control.__dict__)
    for key, val in updates.items():
        if key in vis:
            vis[key] = int(round(val)) if isinstance(vis[key], int) else float(val)
        elif key in ctl:
            ctl[key] = float(val)
    if ctl["min_speed"] > ctl["max_speed"]:
        ctl["min_speed"] = ctl["max_speed"]
    return replace(
        cfg,
        vision=type(cfg.vision)(**vis),
        control=type(cfg.control)(**ctl),
    )


def _get(cfg: ApexConfig, key: str) -> float:
    if hasattr(cfg.vision, key):
        return float(getattr(cfg.vision, key))
    return float(getattr(cfg.control, key))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", type=Path, default=Path("configs/apex_v2.json"))
    parser.add_argument("--out", type=Path, default=Path("configs/apex_v2_tuned.json"))
    parser.add_argument("--ref-sim", type=Path, required=True)
    parser.add_argument("--boards", nargs="*", default=DEFAULT_BOARDS)
    parser.add_argument("--direction", choices=("cw", "ccw"), default="cw")
    parser.add_argument("--duration", type=float, default=22.0)
    parser.add_argument("--random-iters", type=int, default=28)
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()

    rng = random.Random(args.seed)
    best_cfg = ApexConfig.from_json(args.base)
    best_score, best_rows = evaluate(best_cfg, args.ref_sim, args.boards, duration_s=args.duration, direction=args.direction)
    print(f"BASE score={best_score:.1f}  " + " | ".join(
        f"{r['track']}:{r['progress_laps']:.2f}L/e{r['off_track_events']}" for r in best_rows
    ), flush=True)

    # Coordinate search space: (param, step, lo, hi)
    grid = [
        ("lookahead_z", 0.4, 2.2, 4.8),
        ("kp", 12.0, 40.0, 110.0),
        ("preview_gain", 16.0, 15.0, 95.0),
        ("kd", 2.0, 0.0, 10.0),
        ("left_steer_gain", 0.2, 1.0, 2.0),
        ("delay_comp", 0.25, 0.0, 1.3),
        ("max_edge_bias", 0.08, 0.0, 0.40),
        ("min_speed", 4.0, 26.0, 42.0),
        ("max_speed", 6.0, 48.0, 72.0),
        ("preview_speed_weight", 0.25, 0.3, 1.6),
    ]

    for key, step, lo, hi in grid:
        cur = _get(best_cfg, key)
        for cand_val in (max(lo, min(hi, cur - step)), max(lo, min(hi, cur + step))):
            if abs(cand_val - cur) < 1e-6:
                continue
            cand_cfg = _apply(best_cfg, {key: cand_val})
            sc, rows = evaluate(cand_cfg, args.ref_sim, args.boards, duration_s=args.duration, direction=args.direction)
            if sc > best_score + 0.5:
                best_score, best_cfg, best_rows = sc, cand_cfg, rows
                cur = cand_val
                print(f"COORD {key}={cand_val:.2f} -> score={best_score:.1f}  " + " | ".join(
                    f"{r['track']}:{r['progress_laps']:.2f}L/e{r['off_track_events']}" for r in rows
                ), flush=True)

    # Random local search around best config
    for it in range(1, args.random_iters + 1):
        updates: dict[str, float] = {}
        k_pick = rng.sample(grid, k=rng.randint(2, 4))
        for key, step, lo, hi in k_pick:
            cur = _get(best_cfg, key)
            updates[key] = max(lo, min(hi, cur + rng.uniform(-1.1, 1.1) * step))
        cand_cfg = _apply(best_cfg, updates)
        sc, rows = evaluate(cand_cfg, args.ref_sim, args.boards, duration_s=args.duration, direction=args.direction)
        if sc > best_score + 0.5:
            best_score, best_cfg, best_rows = sc, cand_cfg, rows
            desc = ", ".join(f"{k}={v:.2f}" for k, v in updates.items())
            print(f"RAND[{it}] {desc} -> score={best_score:.1f}  " + " | ".join(
                f"{r['track']}:{r['progress_laps']:.2f}L/e{r['off_track_events']}" for r in rows
            ), flush=True)

    # Full 60s verification
    v_score, v_rows = evaluate(best_cfg, args.ref_sim, args.boards, duration_s=60.0, direction=args.direction)
    print(f"\nVERIFY 60s score={v_score:.1f}")
    for r in v_rows:
        print(json.dumps(r))
    best_cfg.to_json(args.out)
    print(f"\nSaved tuned config to {args.out}")


if __name__ == "__main__":
    main()
