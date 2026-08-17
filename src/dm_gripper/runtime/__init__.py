"""Runtime composition and lifecycle boundary."""

from .composition import open_motor_session, open_tactile_service, resolve_calibration

__all__ = ["open_motor_session", "open_tactile_service", "resolve_calibration"]
