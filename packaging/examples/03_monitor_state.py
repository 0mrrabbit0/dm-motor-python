#!/usr/bin/env python3
"""Print gripper state at 5 Hz until Ctrl+C is pressed."""

import argparse
import json
import time
from pathlib import Path

from dm_gripper import Gripper


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--calibration",
        type=Path,
        help="device calibration JSON; otherwise use the configured standard path",
    )
    args = parser.parse_args()
    calibration = None if args.calibration is None else str(args.calibration)
    with Gripper(calib_path=calibration) as gripper:
        try:
            while True:
                print(json.dumps(gripper.get_state(), ensure_ascii=False))
                time.sleep(0.2)
        except KeyboardInterrupt:
            print("Monitoring stopped")


if __name__ == "__main__":
    main()
