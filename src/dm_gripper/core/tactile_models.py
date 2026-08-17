"""Public data models shared by live, simulated, and replay tactile sources."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from enum import Enum
from types import MappingProxyType
from typing import Mapping

import numpy as np
from numpy.typing import NDArray


Array = NDArray[np.generic]
TactileValue = Array | float


class TactileOutput(str, Enum):
    RAW = "Raw"
    RECTIFY = "Rectify"
    DIFFERENCE = "Difference"
    DEPTH = "Depth"
    MARKER_2D = "Marker2D"
    FORCE = "Force"
    FORCE_NORM = "ForceNorm"
    FORCE_RESULTANT = "ForceResultant"
    MESH_3D = "Mesh3D"
    MESH_3D_INIT = "Mesh3DInit"
    MESH_3D_FLOW = "Mesh3DFlow"
    TIMESTAMP = "TimeStamp"


RAW_OUTPUTS = (TactileOutput.RECTIFY, TactileOutput.TIMESTAMP)
INFERRED_OUTPUTS = frozenset(TactileOutput) - {
    TactileOutput.RAW,
    TactileOutput.RECTIFY,
    TactileOutput.TIMESTAMP,
}


class InferenceBackend(str, Enum):
    DISABLED = "disabled"
    CPU = "cpu"
    CUDA = "cuda"
    UNKNOWN = "unknown"


class TactileDeviceState(str, Enum):
    CLOSED = "closed"
    OPEN = "open"
    FAULT = "fault"


@dataclass(frozen=True)
class TactileDeviceInfo:
    serial_number: str
    camera_id: int | str


@dataclass(frozen=True)
class TactileHealth:
    sensor_id: str
    state: TactileDeviceState
    frames_read: int
    last_frame_host_ns: int | None
    data_age_ms: float | None
    last_error: str | None = None


@dataclass(frozen=True)
class TactileSample:
    """One internally consistent sensor frame.

    Every value in ``outputs`` comes from one ``selectSensorInfo`` call. Arrays
    are marked read-only to prevent downstream code from changing recorded
    sensor data by accident.
    """

    sensor_id: str
    frame_seq: int
    host_timestamp_ns: int
    sensor_timestamp_s: float | None
    outputs: Mapping[TactileOutput, TactileValue]
    inference_backend: InferenceBackend = InferenceBackend.UNKNOWN
    inference_error: str | None = None
    _valid_outputs: frozenset[TactileOutput] = field(init=False, repr=False)

    def __post_init__(self) -> None:
        if not self.sensor_id:
            raise ValueError("sensor_id must not be empty")
        if self.frame_seq < 0:
            raise ValueError("frame_seq must be non-negative")
        if self.host_timestamp_ns <= 0:
            raise ValueError("host_timestamp_ns must be positive")
        if self.sensor_timestamp_s is not None and not math.isfinite(self.sensor_timestamp_s):
            raise ValueError("sensor_timestamp_s must be finite")

        normalized: dict[TactileOutput, TactileValue] = {}
        for key, value in self.outputs.items():
            output = key if isinstance(key, TactileOutput) else TactileOutput(key)
            if isinstance(value, np.ndarray):
                value.setflags(write=False)
            normalized[output] = value

        object.__setattr__(self, "outputs", MappingProxyType(normalized))
        object.__setattr__(self, "_valid_outputs", frozenset(normalized))

    @property
    def valid_outputs(self) -> frozenset[TactileOutput]:
        return self._valid_outputs

    def has(self, output: TactileOutput) -> bool:
        return output in self._valid_outputs

    def get(self, output: TactileOutput) -> TactileValue | None:
        return self.outputs.get(output)

    @property
    def rectify(self) -> Array | None:
        value = self.get(TactileOutput.RECTIFY)
        return value if isinstance(value, np.ndarray) else None

    @property
    def raw(self) -> Array | None:
        value = self.get(TactileOutput.RAW)
        return value if isinstance(value, np.ndarray) else None

    @property
    def depth(self) -> Array | None:
        value = self.get(TactileOutput.DEPTH)
        return value if isinstance(value, np.ndarray) else None

    @property
    def force_resultant(self) -> Array | None:
        value = self.get(TactileOutput.FORCE_RESULTANT)
        return value if isinstance(value, np.ndarray) else None

    @property
    def age_ms(self) -> float:
        return max(0.0, (time.monotonic_ns() - self.host_timestamp_ns) / 1_000_000.0)


@dataclass(frozen=True)
class TactilePair:
    left: TactileSample
    right: TactileSample

    @property
    def timestamp_delta_ms(self) -> float:
        # Sensor clocks are useful within one device but are not guaranteed to
        # share an epoch across two Xense devices. Host monotonic timestamps
        # are the common clock used for bilateral synchronization.
        return abs(self.left.host_timestamp_ns - self.right.host_timestamp_ns) / 1_000_000.0
