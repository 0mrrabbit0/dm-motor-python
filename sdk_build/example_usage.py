from dm_gripper import Gripper


with Gripper() as gripper:
    gripper.set_position(100, speed=1.0)
    gripper.wait_until_reached(timeout=5.0)

    gripper.set_position(0, force_limit=1.0)
    print(gripper.get_state())
