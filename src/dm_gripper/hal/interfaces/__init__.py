"""Vendor-neutral interfaces implemented by hardware drivers."""

from .gripper_actuator import GripperActuatorPort
from .tactile_sensor import TactileSensorPort

__all__ = ["GripperActuatorPort", "TactileSensorPort"]
