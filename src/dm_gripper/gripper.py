"""Backward-compatible imports for the original public module path."""

from dm_gripper.api.client import (
    Gripper,
    _CALIBRATION_ENV,
    _PKG_DIR,
    _SOURCE_CALIB,
    _SYSTEM_CALIB,
    _USER_CALIB,
    _default_calibration_path,
    _resolve_calibration_path,
    os,
)
from dm_gripper.adapters.dm_motor.controller import GripperController, GripperMode
from dm_gripper.adapters.dm_motor.sdk import DmDevice

__all__ = ["Gripper"]
