"""Open the gripper, then close with a 1 Nm force limit."""

import time

from dm_gripper import Gripper


def main():
    with Gripper() as gripper:
        gripper.set_position(100, speed=0.6)
        if not gripper.wait_until_reached(timeout=5.0):
            raise TimeoutError("Timed out while opening the gripper")

        print("Closing with a 1.0 Nm force limit ...")
        gripper.set_position(0, force_limit=1.0)
        for _ in range(20):
            print(gripper.get_state())
            time.sleep(0.1)
        gripper.stop()


if __name__ == "__main__":
    main()
