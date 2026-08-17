"""Pure position-trajectory primitives."""

from __future__ import annotations

import time
from collections.abc import Callable


class MinJerkTrajectory:
    """Generate a smooth position/velocity profile with quiet endpoints."""

    def __init__(
        self,
        q0: float,
        qf: float,
        duration: float,
        *,
        monotonic: Callable[[], float] | None = None,
    ) -> None:
        self.q0 = q0
        self.qf = qf
        self.duration = max(duration, 0.05)
        self._monotonic = time.monotonic if monotonic is None else monotonic
        self.t_start = self._monotonic()

    def sample(self) -> tuple[float, float, bool]:
        """Return ``(desired_position, desired_velocity, finished)``."""

        elapsed = self._monotonic() - self.t_start
        if elapsed >= self.duration:
            return self.qf, 0.0, True

        phase_time = elapsed / self.duration
        phase = (
            10 * phase_time**3
            - 15 * phase_time**4
            + 6 * phase_time**5
        )
        phase_rate = (
            30 * phase_time**2
            - 60 * phase_time**3
            + 30 * phase_time**4
        ) / self.duration
        desired_position = self.q0 + (self.qf - self.q0) * phase
        desired_velocity = (self.qf - self.q0) * phase_rate
        return desired_position, desired_velocity, False


__all__ = ["MinJerkTrajectory"]
