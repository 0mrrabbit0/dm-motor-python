#!/usr/bin/env python3
"""Read-only Xense monitor. This example never opens or commands the gripper."""

from __future__ import annotations

import argparse
import time
from pathlib import Path

from dm_tactile import MockTactileSensor, TactileRecorder, XenseSensor


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--list", action="store_true", help="list connected Xense sensors and exit")
    parser.add_argument("--serial", help="sensor serial number to open")
    parser.add_argument("--mock", action="store_true", help="use deterministic mock frames")
    parser.add_argument("--frames", type=int, default=100, help="number of frames to read")
    parser.add_argument("--record", type=Path, help="optional output recording directory")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.frames <= 0:
        raise SystemExit("--frames must be positive")

    if args.list:
        devices = XenseSensor.enumerate()
        if not devices:
            print("No Xense sensors found.")
            return 1
        for device in devices:
            print(f"{device.serial_number}\tcamera={device.camera_id}")
        return 0

    if args.mock:
        source = MockTactileSensor()
    else:
        if not args.serial:
            raise SystemExit("provide --serial SERIAL, --list, or --mock")
        source = XenseSensor(args.serial, disable_infer=True)

    recorder = None
    if args.record is not None:
        recorder = TactileRecorder(
            args.record,
            sensor_id=source.sensor_id,
            metadata={"mode": "raw", "inference": "disabled"},
        )

    with source:
        if recorder is not None:
            recorder.open()
        start = time.monotonic()
        try:
            for _ in range(args.frames):
                sample = source.read()
                if recorder is not None:
                    recorder.record(sample)
                image = sample.rectify
                shape = None if image is None else image.shape
                print(
                    f"seq={sample.frame_seq:06d} "
                    f"sensor_ts={sample.sensor_timestamp_s!s:>12} "
                    f"host_ns={sample.host_timestamp_ns} "
                    f"rectify={shape} "
                    f"backend={sample.inference_backend.value}"
                )
        finally:
            if recorder is not None:
                recorder.close()

    elapsed = time.monotonic() - start
    print(f"Read {args.frames} frames in {elapsed:.3f}s ({args.frames / elapsed:.1f} FPS).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
