"""Runtime composition and lifecycle boundary."""

from dm_gripper.hal.registry import (
    MotorDriverFactory,
    MotorDriverRequest,
    MotorSession,
    TactileDriverFactory,
    TactileDriverRequest,
    register_motor_driver,
    register_tactile_driver,
)

from .composition import open_motor_session, open_tactile_service, resolve_calibration

__all__ = [
    "MotorDriverFactory",
    "MotorDriverRequest",
    "MotorSession",
    "TactileDriverFactory",
    "TactileDriverRequest",
    "open_motor_session",
    "open_tactile_service",
    "register_motor_driver",
    "register_tactile_driver",
    "resolve_calibration",
]
