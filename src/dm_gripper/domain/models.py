"""Hardware-independent operating modes and lifecycle states."""

from enum import Enum


class GripperMode(Enum):
    POSITION = "position"
    TORQUE = "torque"
    HYBRID = "hybrid"
    TACTILE = "tactile"
    TACTILE_TORQUE = "tactile_torque"


class GripperState(Enum):
    IDLE = "idle"
    TRACKING = "tracking"
    HOLDING = "holding"
    COMPLYING = "complying"


__all__ = ["GripperMode", "GripperState"]
