"""Hardware-independent operating modes and lifecycle states."""

from enum import Enum


class GripperMode(Enum):
    POSITION = "position"
    TORQUE = "torque"
    FORCE_LIMITED_POSITION = "force_limited_position"
    TACTILE = "tactile"


class GripperState(Enum):
    IDLE = "idle"
    TRACKING = "tracking"
    HOLDING = "holding"
    COMPLYING = "complying"


__all__ = ["GripperMode", "GripperState"]
