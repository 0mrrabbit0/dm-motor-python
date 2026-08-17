"""Thin, defensive driver around XenseSDK 2.1.2."""

from __future__ import annotations

import signal
import threading
import time
from collections.abc import Callable, Iterable
from pathlib import Path
from typing import Any

from dm_gripper.core.errors import (
    TactileDeviceError,
    TactileErrorCode,
    TactileFrameError,
    TactileSdkUnavailableError,
)
from dm_gripper.core.tactile_models import (
    INFERRED_OUTPUTS,
    RAW_OUTPUTS,
    InferenceBackend,
    TactileDeviceInfo,
    TactileDeviceState,
    TactileHealth,
    TactileOutput,
    TactilePair,
    TactileSample,
)
from .validation import validate_output


def _load_sensor_class():
    try:
        from xensesdk import Sensor
    except (ImportError, OSError) as exc:
        raise TactileSdkUnavailableError(str(exc)) from exc
    return Sensor


def _normalize_outputs(outputs: Iterable[TactileOutput]) -> tuple[TactileOutput, ...]:
    normalized = tuple(TactileOutput(item) for item in outputs)
    if not normalized:
        raise ValueError("at least one tactile output must be requested")
    if len(set(normalized)) != len(normalized):
        raise ValueError("duplicate tactile outputs are not allowed")
    if TactileOutput.TIMESTAMP not in normalized:
        normalized += (TactileOutput.TIMESTAMP,)
    return normalized


class XenseSensor:
    """Synchronous reader for one Xense sensor.

    The default profile disables inference and requests only ``Rectify`` and
    ``TimeStamp``. This keeps S0 independent of CUDA while preserving a stable
    data model for later inferred outputs.
    """

    def __init__(
        self,
        serial_number: str,
        *,
        outputs: Iterable[TactileOutput] = RAW_OUTPUTS,
        disable_infer: bool = True,
        config_path: str | Path | None = None,
        infer_mode: str | None = None,
        sensor_class: Any | None = None,
        monotonic_ns: Callable[[], int] = time.monotonic_ns,
    ) -> None:
        if not serial_number:
            raise ValueError("serial_number must not be empty")
        self._sensor_id = serial_number
        self._outputs = _normalize_outputs(outputs)
        if disable_infer and INFERRED_OUTPUTS.intersection(self._outputs):
            requested = ", ".join(
                output.value for output in self._outputs if output in INFERRED_OUTPUTS
            )
            raise ValueError(
                f"inferred outputs require disable_infer=False: {requested}"
            )
        self._disable_infer = disable_infer
        self._config_path = config_path
        self._infer_mode = infer_mode
        self._sensor_class = sensor_class
        self._monotonic_ns = monotonic_ns
        self._sensor: Any | None = None
        self._frame_seq = 0
        self._last_frame_host_ns: int | None = None
        self._last_error: str | None = None
        self._state = TactileDeviceState.CLOSED

    @property
    def sensor_id(self) -> str:
        return self._sensor_id

    @property
    def is_open(self) -> bool:
        return self._sensor is not None

    @property
    def outputs(self) -> tuple[TactileOutput, ...]:
        return self._outputs

    def set_outputs(self, outputs: Iterable[TactileOutput]) -> None:
        """Apply a new output selection to the next sensor read.

        Tuple replacement is intentional: a concurrent reader sees either the
        complete old selection or the complete new one, never a partial list.
        """
        normalized = _normalize_outputs(outputs)
        if self._disable_infer and INFERRED_OUTPUTS.intersection(normalized):
            requested = ", ".join(
                output.value for output in normalized if output in INFERRED_OUTPUTS
            )
            raise ValueError(
                f"inferred outputs require disable_infer=False: {requested}"
            )
        self._outputs = normalized

    @classmethod
    def enumerate(cls, *, sensor_class: Any | None = None) -> tuple[TactileDeviceInfo, ...]:
        sdk_sensor = sensor_class or _load_sensor_class()
        try:
            devices = sdk_sensor.scanSerialNumber()
        except Exception as exc:
            raise TactileDeviceError(
                TactileErrorCode.ENUMERATION_FAILED,
                f"failed to enumerate Xense sensors: {exc}",
            ) from exc
        if not isinstance(devices, dict):
            raise TactileDeviceError(
                TactileErrorCode.ENUMERATION_FAILED,
                f"XenseSDK returned {type(devices).__name__}, expected dict",
            )
        return tuple(
            TactileDeviceInfo(serial_number=str(serial), camera_id=camera_id)
            for serial, camera_id in sorted(devices.items(), key=lambda item: str(item[0]))
        )

    def open(self) -> None:
        if self.is_open:
            raise TactileDeviceError(
                TactileErrorCode.DEVICE_ALREADY_OPEN,
                f"Xense sensor {self.sensor_id} is already open",
            )
        sdk_sensor = self._sensor_class or _load_sensor_class()
        kwargs: dict[str, Any] = {"disable_infer": self._disable_infer}
        if self._config_path is not None:
            kwargs["config_path"] = self._config_path
        if self._infer_mode is not None:
            kwargs["infer_mode"] = self._infer_mode
        previous_sigint_handler = (
            signal.getsignal(signal.SIGINT)
            if threading.current_thread() is threading.main_thread()
            else None
        )
        try:
            sensor = sdk_sensor.create(self.sensor_id, **kwargs)
        except Exception as exc:
            self._state = TactileDeviceState.FAULT
            self._last_error = str(exc)
            raise TactileDeviceError(
                TactileErrorCode.DEVICE_OPEN_FAILED,
                f"failed to open Xense sensor {self.sensor_id}: {exc}",
            ) from exc
        finally:
            # XenseSDK installs a process-wide handler while opening a camera.
            # Keep that vendor behavior inside this driver boundary.
            if previous_sigint_handler is not None:
                signal.signal(signal.SIGINT, previous_sigint_handler)
        if not sensor:
            self._state = TactileDeviceState.FAULT
            self._last_error = "Sensor.create returned no sensor"
            raise TactileDeviceError(
                TactileErrorCode.DEVICE_NOT_FOUND,
                f"Xense sensor {self.sensor_id} was not found",
            )
        self._sensor = sensor
        self._state = TactileDeviceState.OPEN
        self._last_error = None

    def read(self) -> TactileSample:
        if self._sensor is None:
            raise TactileDeviceError(
                TactileErrorCode.DEVICE_NOT_OPEN,
                f"Xense sensor {self.sensor_id} is not open",
            )
        outputs = self._outputs
        output_types = tuple(getattr(self._sensor.OutputType, output.value) for output in outputs)
        try:
            result = self._sensor.selectSensorInfo(*output_types)
            values = (result,) if len(outputs) == 1 else tuple(result)
            if len(values) != len(outputs):
                raise TactileFrameError(
                    TactileErrorCode.INVALID_FRAME,
                    f"XenseSDK returned {len(values)} values for {len(outputs)} outputs",
                )
            validated = {
                output: validate_output(output, value)
                for output, value in zip(outputs, values, strict=True)
            }
        except TactileFrameError as exc:
            self._state = TactileDeviceState.FAULT
            self._last_error = str(exc)
            raise
        except Exception as exc:
            self._state = TactileDeviceState.FAULT
            self._last_error = str(exc)
            raise TactileDeviceError(
                TactileErrorCode.READ_FAILED,
                f"failed to read Xense sensor {self.sensor_id}: {exc}",
            ) from exc

        host_timestamp_ns = self._monotonic_ns()
        sensor_timestamp = validated.get(TactileOutput.TIMESTAMP)
        sample = TactileSample(
            sensor_id=self.sensor_id,
            frame_seq=self._frame_seq,
            host_timestamp_ns=host_timestamp_ns,
            sensor_timestamp_s=float(sensor_timestamp) if sensor_timestamp is not None else None,
            outputs=validated,
            inference_backend=(
                InferenceBackend.DISABLED if self._disable_infer else InferenceBackend.UNKNOWN
            ),
        )
        self._frame_seq += 1
        self._last_frame_host_ns = host_timestamp_ns
        self._state = TactileDeviceState.OPEN
        self._last_error = None
        return sample

    def calibrate_no_contact(self) -> None:
        if self._sensor is None:
            raise TactileDeviceError(
                TactileErrorCode.DEVICE_NOT_OPEN,
                f"Xense sensor {self.sensor_id} is not open",
            )
        try:
            self._sensor.calibrateSensor()
        except Exception as exc:
            self._last_error = str(exc)
            raise TactileDeviceError(
                TactileErrorCode.CALIBRATION_FAILED,
                f"failed to calibrate Xense sensor {self.sensor_id}: {exc}",
            ) from exc

    def reconnect(self, *, attempts: int = 3, delay_s: float = 0.5) -> None:
        """Release and reopen the sensor with bounded retries."""

        if attempts < 1:
            raise ValueError("attempts must be at least 1")
        if delay_s < 0:
            raise ValueError("delay_s must be non-negative")

        self.close()
        last_error: TactileDeviceError | None = None
        for attempt in range(attempts):
            try:
                self.open()
                return
            except TactileDeviceError as exc:
                last_error = exc
                if attempt + 1 < attempts and delay_s:
                    time.sleep(delay_s)
        assert last_error is not None
        raise last_error

    def export_runtime_config(self, save_dir: str | Path, *, binary: bool = False) -> None:
        if self._sensor is None:
            raise TactileDeviceError(
                TactileErrorCode.DEVICE_NOT_OPEN,
                f"Xense sensor {self.sensor_id} is not open",
            )
        self._sensor.exportRuntimeConfig(Path(save_dir), binary=binary)

    def health(self) -> TactileHealth:
        age_ms = None
        if self._last_frame_host_ns is not None:
            age_ms = max(0.0, (self._monotonic_ns() - self._last_frame_host_ns) / 1_000_000.0)
        return TactileHealth(
            sensor_id=self.sensor_id,
            state=self._state,
            frames_read=self._frame_seq,
            last_frame_host_ns=self._last_frame_host_ns,
            data_age_ms=age_ms,
            last_error=self._last_error,
        )

    def close(self) -> None:
        sensor, self._sensor = self._sensor, None
        if sensor is not None:
            try:
                sensor.release()
            finally:
                self._state = TactileDeviceState.CLOSED

    def __enter__(self) -> "XenseSensor":
        self.open()
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.close()


class DualXenseReader:
    """Own two sensors and return a pair without applying S1 synchronization."""

    def __init__(self, left: XenseSensor, right: XenseSensor) -> None:
        if left.sensor_id == right.sensor_id:
            raise ValueError("left and right sensor serial numbers must differ")
        self.left = left
        self.right = right

    @property
    def is_open(self) -> bool:
        return self.left.is_open and self.right.is_open

    def open(self) -> None:
        self.left.open()
        try:
            self.right.open()
        except Exception:
            self.left.close()
            raise

    def read_pair(self) -> TactilePair:
        return TactilePair(left=self.left.read(), right=self.right.read())

    def close(self) -> None:
        try:
            self.right.close()
        finally:
            self.left.close()

    def __enter__(self) -> "DualXenseReader":
        self.open()
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.close()
