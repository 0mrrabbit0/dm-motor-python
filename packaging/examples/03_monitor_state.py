#!/usr/bin/env python3
"""Print gripper state at 5 Hz until Ctrl+C is pressed."""

import argparse
import json
import time
from pathlib import Path

from dm_gripper import Gripper


DEFAULT_CALIBRATION = (
    Path(__file__).resolve().parents[1] / "configs/gripper_calibration.json"
)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--calibration", type=Path, default=DEFAULT_CALIBRATION)
    args = parser.parse_args()
    with Gripper(calib_path=str(args.calibration)) as gripper:
        try:
            while True:
                print(json.dumps(gripper.get_state(), ensure_ascii=False))
                time.sleep(0.2)
        except KeyboardInterrupt:
            print("Monitoring stopped")


if __name__ == "__main__":
    main()
