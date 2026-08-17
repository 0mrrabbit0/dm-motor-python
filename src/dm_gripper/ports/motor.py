"""Motor capabilities required by application-level gripper use cases."""

from __future__ import annotations

from typing import Any, Protocol, runtime_checkable


@runtime_checkable
class MotorControllerPort(Protocol):
    """Structural interface consumed by tactile grasp orchestration."""

    def get_state(self) -> dict[str, Any]: ...

    def move_to_pct(self, percent: float, duration: float | None = None) -> None: ...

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


__all__ = ["MotorControllerPort"]
