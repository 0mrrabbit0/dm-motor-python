"""Deterministic tactile source for development and fault-injection tests."""

from __future__ import annotations

import time
from collections.abc import Callable, Mapping

import numpy as np

from dm_gripper.domain.errors import TactileDeviceError, TactileErrorCode
from dm_gripper.domain.tactile_models import (
    InferenceBackend,
    TactileDeviceState,
    TactileHealth,
    TactileOutput,
    TactileSample,
    TactileValue,
)


OutputFactory = Callable[[int, float], TactileValue]


def _default_rectify(frame_seq: int, _: float) -> np.ndarray:
    image = np.zeros((24, 32, 3), dtype=np.uint8)
    image[..., 1] = frame_seq % 256
    return image


class MockTactileSensor:
    def __init__(
        self,
        sensor_id: str = "MOCK0001",
        *,
        output_factories: Mapping[TactileOutput, OutputFactory] | None = None,
        sensor_timestamp_step_s: float = 1.0 / 30.0,
        fail_after_frames: int | None = None,
        monotonic_ns: Callable[[], int] = time.monotonic_ns,
    ) -> None:
        if not sensor_id:
            raise ValueError("sensor_id must not be empty")
        if sensor_timestamp_step_s <= 0:
            raise ValueError("sensor_timestamp_step_s must be positive")
        self._sensor_id = sensor_id
        self._factories = dict(
            output_factories
            or {
                TactileOutput.RECTIFY: _default_rectify,
            }
        )
        self._step_s = sensor_timestamp_step_s
        self._fail_after_frames = fail_after_frames
        self._monotonic_ns = monotonic_ns
        self._open = False
        self._frame_seq = 0
        self._last_frame_host_ns: int | None = None
        self._last_error: str | None = None

    @property
    def sensor_id(self) -> str:
        return self._sensor_id

    @property
    def is_open(self) -> bool:
        return self._open

    def open(self) -> None:
        if self._open:
            raise TactileDeviceError(
                TactileErrorCode.DEVICE_ALREADY_OPEN,
                f"mock tactile sensor {self.sensor_id} is already open",
            )
        self._open = True
        self._last_error = None

    def read(self) -> TactileSample:
        if not self._open:
            raise TactileDeviceError(
                TactileErrorCode.DEVICE_NOT_OPEN,
                f"mock tactile sensor {self.sensor_id} is not open",
            )
        if self._fail_after_frames is not None and self._frame_seq >= self._fail_after_frames:
            self._last_error = "injected mock read failure"
            raise TactileDeviceError(TactileErrorCode.READ_FAILED, self._last_error)

        sensor_timestamp_s = self._frame_seq * self._step_s
        outputs: dict[TactileOutput, TactileValue] = {
            output: factory(self._frame_seq, sensor_timestamp_s)
            for output, factory in self._factories.items()
        }
        outputs[TactileOutput.TIMESTAMP] = sensor_timestamp_s
        host_timestamp_ns = self._monotonic_ns()
        sample = TactileSample(
            sensor_id=self.sensor_id,
            frame_seq=self._frame_seq,
            host_timestamp_ns=host_timestamp_ns,
            sensor_timestamp_s=sensor_timestamp_s,
            outputs=outputs,
            inference_backend=InferenceBackend.DISABLED,
        )
        self._frame_seq += 1
        self._last_frame_host_ns = host_timestamp_ns
        return sample

    def health(self) -> TactileHealth:
        age_ms = None
        if self._last_frame_host_ns is not None:
            age_ms = max(0.0, (self._monotonic_ns() - self._last_frame_host_ns) / 1_000_000.0)
        state = TactileDeviceState.OPEN if self._open else TactileDeviceState.CLOSED
        if self._last_error is not None:
            state = TactileDeviceState.FAULT
        return TactileHealth(
            sensor_id=self.sensor_id,
            state=state,
            frames_read=self._frame_seq,
            last_frame_host_ns=self._last_frame_host_ns,
            data_age_ms=age_ms,
            last_error=self._last_error,
        )

    def close(self) -> None:
        self._open = False

    def __enter__(self) -> "MockTactileSensor":
        self.open()
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.close()
