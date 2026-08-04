"""Apply a small closing torque for one second, then stop safely."""

import time

from dm_gripper import Gripper


TORQUE_NM = 0.3
DURATION_S = 1.0


def main():
    with Gripper() as gripper:
        try:
            gripper.set_torque(TORQUE_NM)
            time.sleep(DURATION_S)
            print(gripper.get_state())
        finally:
            gripper.stop()


if __name__ == "__main__":
    main()
