"""Lossless timing export for single-track OpenCV mp4v race recordings.

Only the final moov metadata is rewritten. Original files remain untouched.
The CSV times are host capture times, not camera sensor timestamps.
"""
import argparse
import csv
import json
from pathlib import Path
import shutil
import struct

import cv2


def boxes(data):
    pos = 0
    while pos < len(data):
        size, tag = struct.unpack_from(">I4s", data, pos)
        if size < 8 or pos + size > len(data):
            raise ValueError("Unsupported MP4 box layout")
        yield tag, data[pos+8:pos+size]
        pos += size


def box(tag, payload):
    return struct.pack(">I4s", len(payload)+8, tag) + payload


def timeline(moov, times):
    # OpenCV writes one video track without frame reordering. Reject other layouts.
    seen = set()
    duration = times[-1] + (times[-1] / (len(times)-1))
    spans = {}
    for tag, payload in boxes(moov):
        if tag == b'mvhd':
            scale = struct.unpack_from(">I", payload, 12)[0]
            spans[b'mvhd'] = spans[b'tkhd'] = spans[b'elst'] = round(duration * scale)

    def rewrite(data):
        nonlocal rate
        output = bytearray()
        for tag, payload in boxes(data):
            if tag in (b'trak', b'mdia', b'minf', b'stbl', b'edts'):
                payload = rewrite(payload)
            elif tag == b'ctts':
                raise ValueError("Reordered video is unsupported")
            elif tag in (b'mvhd', b'tkhd', b'elst', b'mdhd', b'stts'):
                if tag in seen or payload[0] != 0:
                    raise ValueError("Expected a single version-0 video track")
                seen.add(tag)
                if tag == b'mdhd':
                    rate = struct.unpack_from(">I", payload, 12)[0]
                    spans[tag] = round(duration * rate)
                if tag == b'stts':
                    if len(payload) != 16 or struct.unpack_from(">II", payload, 4) != (1, len(times)):
                        raise ValueError("Expected one constant-rate sample per CSV row")
                    ticks = [round(t * rate) for t in times] + [spans[b'mdhd']]
                    payload = bytearray(struct.pack(">II", 0, len(times)))
                    for a, b in zip(ticks, ticks[1:]):
                        if b <= a:
                            raise ValueError("Non-increasing presentation timestamps")
                        payload.extend(struct.pack(">II", 1, b-a))
                else:
                    if tag == b'elst' and (len(payload) != 20 or payload[12:16] != bytes(4)):
                        raise ValueError("Unexpected edit list")
                    offset = {b'mvhd': 16, b'tkhd': 20, b'elst': 8, b'mdhd': 16}[tag]
                    payload = bytearray(payload)
                    struct.pack_into(">I", payload, offset, spans[tag])
            output.extend(box(tag, payload))
        return output

    # mdhd precedes stts in the enclosing media box.
    rate = 0
    updated = rewrite(moov)
    if not {b'mvhd', b'tkhd', b'mdhd', b'stts'} <= seen:
        raise ValueError("Incomplete MP4 timing metadata")
    return updated


def retime(source, target, times):
    with source.open("rb") as src, target.open("xb") as dest:
        while True:
            header = src.read(8)
            if len(header) != 8:
                raise ValueError("Missing final movie metadata")
            size, tag = struct.unpack(">I4s", header)
            if size < 8 or size-8 > source.stat().st_size - src.tell():
                raise ValueError("Invalid box size")
            if tag == b'moov':
                data = src.read(size-8)
                if src.read(1):
                    raise ValueError("Expected metadata at end of file")
                dest.write(box(tag, timeline(data, times)))
                break
            dest.write(header)
            remaining = size-8
            while remaining:
                chunk = src.read(min(remaining, 1024*1024))
                if not chunk:
                    raise ValueError("Truncated video")
                dest.write(chunk)
                remaining -= len(chunk)
    cap = cv2.VideoCapture(str(target))
    try:
        if not cap.isOpened() or int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) != len(times):
            raise ValueError("Export frame count mismatch")
    finally:
        cap.release()


def export(run, destination):
    with (run / "commands.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    if len(rows) < 2:
        raise ValueError("Need at least two samples")
    times = [float(r["time"]) - float(rows[0]["time"]) for r in rows]
    report = dict(samples=len(rows), elapsed_s=round(times[-1], 4),
                  skipped_indices=int(rows[-1]["frame"])-int(rows[0]["frame"])+1-len(rows),
                  timing="Variable frame rate from commands.csv. No missing camera frames reconstructed.")
    destination.mkdir(parents=True, exist_ok=False)
    for name in ("original.mp4", "overlay.mp4"):
        retime(run/name, destination/name, times)
    shutil.copy2(run/"commands.csv", destination/"commands.csv")
    (destination/"timing.json").write_text(json.dumps(report, indent=2)+"\n")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    print(export(args.run, args.destination))
