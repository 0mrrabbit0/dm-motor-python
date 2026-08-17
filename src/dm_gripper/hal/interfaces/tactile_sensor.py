"""Vendor-neutral tactile sensor contract."""

from __future__ import annotations

from collections.abc import Iterable
from typing import TYPE_CHECKING, Any, Protocol, runtime_checkable

if TYPE_CHECKING:
    from dm_gripper.core.tactile_models import (
        TactileHealth,
        TactileOutput,
        TactileSample,
    )
else:
    TactileHealth = Any
    TactileOutput = Any
    TactileSample = Any


@runtime_checkable
class TactileSensorPort(Protocol):
    @property
    def sensor_id(self) -> str: ...

    @property
    def is_open(self) -> bool: ...

    def open(self) -> None: ...

    def read(self) -> TactileSample: ...

    def set_outputs(self, outputs: Iterable[TactileOutput]) -> None: ...

    def health(self) -> TactileHealth: ...

    def close(self) -> None: ...

    def __enter__(self) -> "TactileSensorPort": ...

    def __exit__(self, exc_type, exc, traceback) -> None: ...


__all__ = ["TactileSensorPort"]
