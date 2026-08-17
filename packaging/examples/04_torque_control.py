#!/usr/bin/env python3
"""Apply a small closing torque briefly, then stop safely."""

import argparse
import time
from pathlib import Path

from dm_gripper import Gripper


TORQUE_NM = 0.15
DURATION_S = 1.0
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
            gripper.set_torque(TORQUE_NM)
            time.sleep(DURATION_S)
            print(gripper.get_state())
        finally:
            gripper.stop()


if __name__ == "__main__":
    main()
