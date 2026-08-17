"""DAMIÃO motor and CAN-FD adapter."""

from .controller import GripperController, GripperMode, GripperState
from .friction import LuGreModel
from .sdk import (
    CtrlMode,
    DmCommunicationError,
    DmDevice,
    MotorType,
    decode_feedback,
    encode_mit,
    encode_pos_force,
    encode_pos_vel,
)

__all__ = [
    "CtrlMode",
    "DmCommunicationError",
    "DmDevice",
    "GripperController",
    "GripperMode",
    "GripperState",
    "LuGreModel",
    "MotorType",
    "decode_feedback",
    "encode_mit",
    "encode_pos_force",
    "encode_pos_vel",
]
