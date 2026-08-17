"""Motor capabilities required by application-level gripper use cases."""

from __future__ import annotations

from typing import Any, Protocol, runtime_checkable


@runtime_checkable
class GripperActuatorPort(Protocol):
    """Vendor-neutral actuator capabilities consumed by SDK use cases."""

    @property
    def default_move_duration_s(self) -> float: ...

    @property
    def is_enabled(self) -> bool: ...

    def enable(self) -> None: ...

    def disable(self) -> None: ...

    def get_state(self) -> dict[str, Any]: ...

    def move_to_pct(self, percent: float, duration: float | None = None) -> None: ...

    def force_limited_move_to_pct(
        self,
        percent: float,
        effort_limit: float,
        duration: float | None = None,
    ) -> None: ...

    def set_grip_torque(self, torque_nm: float) -> None: ...

    def stop(self) -> None: ...

    def calibrate(self, output_path: str) -> None: ...

    def set_tactile_reference(
        self,
        opening_pct: float,
        close_speed_pct_s: float,
        *,
        kp: float,
        kd: float,
        timeout_s: float,
        torque_limit_nm: float | None = None,
    ) -> None: ...

    def stop_tactile_reference(self) -> None: ...


__all__ = ["GripperActuatorPort"]
