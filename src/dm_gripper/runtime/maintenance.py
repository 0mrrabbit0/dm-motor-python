"""Explicit engineering boundary for Studio calibration and diagnostics."""

from pathlib import Path

from dm_gripper.core.kinematics import MechanismType
from dm_gripper.hal.motor.damiao import DmDevice, GripperController
from dm_gripper.infrastructure.config.calibration import read_gripper_calibration


def read_commissioning_mechanism(
    calibration_path: str | Path,
) -> MechanismType | None:
    """Return the mechanism of an existing calibration, if one exists."""

    path = Path(calibration_path).expanduser().resolve()
    if not path.is_file():
        return None
    return read_gripper_calibration(str(path)).mechanism

__all__ = [
    "DmDevice",
    "GripperController",
    "MechanismType",
    "read_commissioning_mechanism",
]
