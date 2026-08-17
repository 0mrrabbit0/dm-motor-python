"""Source protocol implemented by live, mock, and replay sensors."""

from __future__ import annotations

from typing import Protocol, runtime_checkable

from dm_gripper.domain.tactile_models import TactileHealth, TactileSample


@runtime_checkable
class TactileSource(Protocol):
    @property
    def sensor_id(self) -> str: ...

    @property
    def is_open(self) -> bool: ...

    def open(self) -> None: ...

    def read(self) -> TactileSample: ...

    def health(self) -> TactileHealth: ...

    def close(self) -> None: ...

    def __enter__(self) -> "TactileSource": ...

    def __exit__(self, exc_type, exc, traceback) -> None: ...
