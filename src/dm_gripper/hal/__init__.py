"""Hardware abstraction layer: interfaces, drivers and registry."""

from .interfaces import GripperActuatorPort, TactileSensorPort
from .registry import (
    MotorDriverFactory,
    MotorDriverRequest,
    MotorSession,
    TactileDriverFactory,
    TactileDriverRequest,
    register_motor_driver,
    register_tactile_driver,
)

__all__ = [
    "GripperActuatorPort",
    "MotorDriverFactory",
    "MotorDriverRequest",
    "MotorSession",
    "TactileDriverFactory",
    "TactileDriverRequest",
    "TactileSensorPort",
    "register_motor_driver",
    "register_tactile_driver",
]
