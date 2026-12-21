"""Compare both existing lane detectors on the same offline video."""

import argparse
import csv
import json
from pathlib import Path

import cv2

from drive import find_drawn_lane
from overlay import Controller


def compare(source: Path, output: Path) -> dict:
    cap = cv2.VideoCapture(str(source))

    try:
        if not cap.isOpened():
            raise ValueError(f"Cannot open video: {source}")

        output.mkdir(parents=True, exist_ok=True)

        controller = Controller()
        previous = []
        frames = dash_hits = edge_hits = both = 0

        with (output / "detectors.csv").open(
            "w", newline=""
        ) as file:
            writer = csv.writer(file)
            writer.writerow([
                "frame",
                "dash_detected",
                "edge_detected"
            ])

            while True:
                ok, frame = cap.read()

                if not ok:
                    break

                dashed_path, _, _ = controller.update(frame)

                _, edge_path = find_drawn_lane(
                    frame, previous
                )

                if edge_path:
                    previous = edge_path

                dash = bool(dashed_path)
                edge = bool(edge_path)

                writer.writerow([
                    frames,
                    int(dash),
                    int(edge)
                ])

                frames += 1
                dash_hits += dash
                edge_hits += edge
                both += dash and edge

        if not frames:
            raise ValueError(
                "Video contains no readable frames"
            )

        result = {
            "frames": frames,
            "dash_detected": dash_hits,
            "edge_detected": edge_hits,
            "both_detected": both,
            "neither_detected":
                frames - dash_hits - edge_hits + both,
            "dash_coverage_pct":
                round(100 * dash_hits / frames, 2),
            "edge_coverage_pct":
                round(100 * edge_hits / frames, 2),
        }

        (output / "summary.json").write_text(
            json.dumps(result, indent=2) + "\n",
            encoding="utf-8"
        )

        return result

    finally:
        cap.release()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description=__doc__
    )

    parser.add_argument("video", type=Path)

    parser.add_argument(
        "--out",
        type=Path,
        default=Path("output/comparison")
    )

    args = parser.parse_args()

    print(json.dumps(
        compare(args.video, args.out),
        indent=2
    ))
