"""Frame-aligned recording of raw video, annotated video, and command CSV."""

from __future__ import annotations

import csv
from pathlib import Path
from typing import TextIO

import cv2
import numpy as np

from src.core import DriveCommand, LaneObservation


class SessionLogger:
    """Writes original.mp4, overlay.mp4, and frame-aligned commands.csv."""

    def __init__(self, out_dir: str | Path, width: int, height: int, fps: float) -> None:
        self.out_dir = Path(out_dir)
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.width = int(width)
        self.height = int(height)
        self.fps = float(fps) if fps > 0 else 25.0

        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        self._raw_path = self.out_dir / "original.mp4"
        self._ovr_path = self.out_dir / "overlay.mp4"
        self._csv_path = self.out_dir / "commands.csv"
        self._raw = cv2.VideoWriter(str(self._raw_path), fourcc, self.fps, (self.width, self.height))
        self._ovr = cv2.VideoWriter(str(self._ovr_path), fourcc, self.fps, (self.width, self.height))
        self._csv_file: TextIO = self._csv_path.open("w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._csv_file)
        self._writer.writerow(["time", "frame", "wheel", "speed", "state", "confidence", "cte", "source", "dash_count", "heading"])
        self._rows = 0

    def write(
        self,
        timestamp: float,
        frame_idx: int,
        raw_frame: np.ndarray,
        overlay_frame: np.ndarray,
        lane: LaneObservation,
        command: DriveCommand,
    ) -> None:
        raw_out = raw_frame
        if raw_out.shape[1] != self.width or raw_out.shape[0] != self.height:
            raw_out = cv2.resize(raw_out, (self.width, self.height))
        ovr_out = overlay_frame
        if ovr_out.shape[1] != self.width or ovr_out.shape[0] != self.height:
            ovr_out = cv2.resize(ovr_out, (self.width, self.height))
        self._raw.write(raw_out)
        self._ovr.write(ovr_out)
        self._writer.writerow([
            f"{timestamp:.4f}",
            int(frame_idx),
            f"{command.wheel:.3f}",
            f"{command.speed:.3f}",
            lane.state.value,
            f"{lane.confidence:.3f}",
            f"{lane.lateral_error:.4f}",
            lane.note, lane.dash_count, f"{lane.preview_heading:.4f}",
        ])
        self._rows += 1

    @property
    def row_count(self) -> int:
        return self._rows

    def close(self) -> None:
        self._raw.release()
        self._ovr.release()
        self._csv_file.close()

    def __enter__(self) -> SessionLogger:
        return self

    def __exit__(self, *args: object) -> None:
        self.close()
