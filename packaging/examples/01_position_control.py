#!/usr/bin/env python3
"""Move the gripper through several percentage positions."""

import argparse
from pathlib import Path

from dm_gripper import Gripper


DEFAULT_CALIBRATION = (
    Path(__file__).resolve().parents[1] / "configs/gripper_calibration.json"
)


def move_and_wait(gripper: Gripper, percent: float, speed: float = 0.6) -> None:
    print(f"Moving to {percent:.0f}% ...")
    gripper.set_position(percent, speed=speed)
    if not gripper.wait_until_reached(timeout=5.0):
        raise TimeoutError(f"timed out while moving to {percent:.0f}%")
    print(gripper.get_state())


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--calibration", type=Path, default=DEFAULT_CALIBRATION)
    args = parser.parse_args()
    with Gripper(calib_path=str(args.calibration)) as gripper:
        move_and_wait(gripper, 100)
        move_and_wait(gripper, 50)
        move_and_wait(gripper, 20)


if __name__ == "__main__":
    main()
