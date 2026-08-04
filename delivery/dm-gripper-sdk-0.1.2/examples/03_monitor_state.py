"""Print gripper state at 5 Hz until Ctrl+C is pressed."""

import json
import time

from dm_gripper import Gripper


def main():
    with Gripper() as gripper:
        try:
            while True:
                print(json.dumps(gripper.get_state(), ensure_ascii=False))
                time.sleep(0.2)
        except KeyboardInterrupt:
            print("Monitoring stopped")


if __name__ == "__main__":
    main()
