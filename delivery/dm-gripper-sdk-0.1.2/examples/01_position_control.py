"""Move the gripper through several percentage positions."""

from dm_gripper import Gripper


def move_and_wait(gripper: Gripper, percent: float, speed: float = 0.6):
    print(f"Moving to {percent:.0f}% ...")
    gripper.set_position(percent, speed=speed)
    if not gripper.wait_until_reached(timeout=5.0):
        raise TimeoutError(f"Timed out while moving to {percent:.0f}%")
    print(gripper.get_state())


def main():
    with Gripper() as gripper:
        move_and_wait(gripper, 100)
        move_and_wait(gripper, 50)
        move_and_wait(gripper, 20)


if __name__ == "__main__":
    main()
