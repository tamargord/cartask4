"""Offline reconstruction of motor-byte distribution from a command CSV.

This does not transmit anything or measure actual motor speed.
"""
from __future__ import annotations

import argparse
from collections import Counter
import csv
import json
from pathlib import Path

from src.core import ApexConfig
from src.hardware.rc_backend import encode_control_packet


def audit(csv_path: Path, cfg: ApexConfig) -> dict:
    motor, states = Counter(), Counter()
    saturated = lost_powered = frames = 0
    with csv_path.open(newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            speed, wheel = float(row["speed"]), float(row["wheel"])
            _, _, byte = encode_control_packet(wheel, speed, cfg.car_model)
            motor[byte] += 1
            states[row["state"]] += 1
            lost_powered += row["state"] == "lost" and byte != cfg.car_model.stop_byte
            saturated += wheel <= 0 or wheel >= 100
            frames += 1
    if not frames:
        raise ValueError("No command rows")
    return {"frames": frames, "states": dict(states), "motor_byte_counts": dict(sorted(motor.items())),
            "steering_saturated_pct": round(100 * saturated / frames, 2),
            "lost_powered_frames": lost_powered,
            "note": "Reconstructed command bytes only; no hardware measurement or transmission."}


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("csv", type=Path)
    p.add_argument("--config", type=Path, default=Path("configs/apex_v2_real_car.json"))
    args = p.parse_args()
    print(json.dumps(audit(args.csv, ApexConfig.from_json(args.config)), indent=2))


if __name__ == "__main__":
    main()
