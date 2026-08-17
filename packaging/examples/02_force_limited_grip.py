#!/usr/bin/env python3
"""Open, then close with a bounded motor torque in position mode."""

import argparse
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
        gripper.set_position(100, speed=0.6)
        if not gripper.wait_until_reached(timeout=5.0):
            raise TimeoutError("timed out while opening the gripper")

        print("Closing with a 0.3 Nm motor-torque limit ...")
        gripper.set_position(0, force_limit=0.3)
        for _ in range(20):
            print(gripper.get_state())
            time.sleep(0.1)
        gripper.stop()


if __name__ == "__main__":
    main()
