"""Safe frame-at-a-time recording and replay for tactile samples."""

from __future__ import annotations

import json
import os
import time
from pathlib import Path
from typing import Any

import numpy as np

from dm_gripper.domain.errors import TactileErrorCode, TactileRecordingError
from dm_gripper.domain.tactile_models import (
    InferenceBackend,
    TactileDeviceState,
    TactileHealth,
    TactileOutput,
    TactileSample,
)


SCHEMA_VERSION = 1
MANIFEST_NAME = "manifest.json"
FRAMES_DIRECTORY = "frames"


def _write_json_atomic(path: Path, data: dict[str, Any]) -> None:
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(
        json.dumps(data, ensure_ascii=False, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    os.replace(temporary, path)


class TactileRecorder:
    """Record one sensor stream without pickle or a monolithic data file."""

    def __init__(self, directory: str | Path, *, sensor_id: str, metadata: dict[str, Any] | None = None) -> None:
        if not sensor_id:
            raise ValueError("sensor_id must not be empty")
        self.directory = Path(directory)
        self.sensor_id = sensor_id
        self.frames_directory = self.directory / FRAMES_DIRECTORY
        self._manifest_path = self.directory / MANIFEST_NAME
        self._metadata = dict(metadata or {})
        self._created_unix_ns = time.time_ns()
        self._frame_count = 0
        self._open = False

    @property
    def frame_count(self) -> int:
        return self._frame_count

    def open(self) -> None:
        if self._open:
            raise TactileRecordingError(
                TactileErrorCode.RECORDING_FAILED,
                "recorder is already open",
            )
        if self._manifest_path.exists():
            raise TactileRecordingError(
                TactileErrorCode.RECORDING_FAILED,
                f"recording already exists: {self.directory}",
            )
        self.frames_directory.mkdir(parents=True, exist_ok=True)
        self._open = True
        self._write_manifest(complete=False)

    def _write_manifest(self, *, complete: bool) -> None:
        _write_json_atomic(
            self._manifest_path,
            {
                "schema_version": SCHEMA_VERSION,
                "sensor_id": self.sensor_id,
                "frame_count": self._frame_count,
                "complete": complete,
                "created_unix_ns": self._created_unix_ns,
                "metadata": self._metadata,
            },
        )

    def record(self, sample: TactileSample) -> Path:
        if not self._open:
            raise TactileRecordingError(
                TactileErrorCode.RECORDING_FAILED,
                "recorder is not open",
            )
        if sample.sensor_id != self.sensor_id:
            raise TactileRecordingError(
                TactileErrorCode.RECORDING_FAILED,
                f"sample is from {sample.sensor_id}, expected {self.sensor_id}",
            )

        path = self.frames_directory / f"{self._frame_count:08d}.npz"
        temporary = path.with_suffix(".npz.tmp")
        data: dict[str, Any] = {
            "__sensor_id": np.asarray(sample.sensor_id),
            "__frame_seq": np.asarray(sample.frame_seq, dtype=np.int64),
            "__host_timestamp_ns": np.asarray(sample.host_timestamp_ns, dtype=np.int64),
            "__sensor_timestamp_s": np.asarray(
                np.nan if sample.sensor_timestamp_s is None else sample.sensor_timestamp_s,
                dtype=np.float64,
            ),
            "__inference_backend": np.asarray(sample.inference_backend.value),
            "__inference_error": np.asarray(sample.inference_error or ""),
        }
        data.update({output.value: value for output, value in sample.outputs.items()})
        try:
            with temporary.open("wb") as file_handle:
                np.savez_compressed(file_handle, **data)
            os.replace(temporary, path)
        except Exception as exc:
            temporary.unlink(missing_ok=True)
            raise TactileRecordingError(
                TactileErrorCode.RECORDING_FAILED,
                f"failed to record tactile frame: {exc}",
            ) from exc
        self._frame_count += 1
        self._write_manifest(complete=False)
        return path

    def close(self) -> None:
        if self._open:
            self._write_manifest(complete=True)
            self._open = False

    def __enter__(self) -> "TactileRecorder":
        self.open()
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.close()


class TactileReplay:
    """Replay a recording through the same source interface as a live sensor."""

    def __init__(self, directory: str | Path, *, loop: bool = False) -> None:
        self.directory = Path(directory)
        self._manifest_path = self.directory / MANIFEST_NAME
        self._loop = loop
        self._manifest: dict[str, Any] | None = None
        self._frame_paths: tuple[Path, ...] = ()
        self._index = 0
        self._open = False
        self._last_frame_host_ns: int | None = None
        self._last_error: str | None = None

    @property
    def sensor_id(self) -> str:
        if self._manifest is None:
            return "unopened-replay"
        return str(self._manifest["sensor_id"])

    @property
    def is_open(self) -> bool:
        return self._open

    def open(self) -> None:
        try:
            manifest = json.loads(self._manifest_path.read_text(encoding="utf-8"))
            if manifest.get("schema_version") != SCHEMA_VERSION:
                raise ValueError(f"unsupported schema version {manifest.get('schema_version')}")
            frame_paths = tuple(sorted((self.directory / FRAMES_DIRECTORY).glob("*.npz")))
            if len(frame_paths) != int(manifest["frame_count"]):
                raise ValueError("manifest frame count does not match frame files")
        except Exception as exc:
            raise TactileRecordingError(
                TactileErrorCode.RECORDING_FAILED,
                f"failed to open tactile recording {self.directory}: {exc}",
            ) from exc
        self._manifest = manifest
        self._frame_paths = frame_paths
        self._index = 0
        self._open = True
        self._last_error = None

    def read(self) -> TactileSample:
        if not self._open:
            raise TactileRecordingError(TactileErrorCode.DEVICE_NOT_OPEN, "replay is not open")
        if self._index >= len(self._frame_paths):
            if self._loop and self._frame_paths:
                self._index = 0
            else:
                raise TactileRecordingError(
                    TactileErrorCode.REPLAY_EXHAUSTED,
                    "tactile replay reached the end of the recording",
                )

        path = self._frame_paths[self._index]
        self._index += 1
        try:
            with np.load(path, allow_pickle=False) as frame:
                sensor_timestamp = float(frame["__sensor_timestamp_s"])
                outputs = {
                    TactileOutput(key): np.array(frame[key], copy=True)
                    if frame[key].ndim > 0
                    else float(frame[key])
                    for key in frame.files
                    if not key.startswith("__")
                }
                sample = TactileSample(
                    sensor_id=str(frame["__sensor_id"]),
                    frame_seq=int(frame["__frame_seq"]),
                    host_timestamp_ns=int(frame["__host_timestamp_ns"]),
                    sensor_timestamp_s=None if np.isnan(sensor_timestamp) else sensor_timestamp,
                    outputs=outputs,
                    inference_backend=InferenceBackend(str(frame["__inference_backend"])),
                    inference_error=str(frame["__inference_error"]) or None,
                )
        except Exception as exc:
            self._last_error = str(exc)
            raise TactileRecordingError(
                TactileErrorCode.RECORDING_FAILED,
                f"failed to read recorded frame {path.name}: {exc}",
            ) from exc
        self._last_frame_host_ns = time.monotonic_ns()
        return sample

    def health(self) -> TactileHealth:
        state = TactileDeviceState.OPEN if self._open else TactileDeviceState.CLOSED
        if self._last_error is not None:
            state = TactileDeviceState.FAULT
        return TactileHealth(
            sensor_id=self.sensor_id,
            state=state,
            frames_read=self._index,
            last_frame_host_ns=self._last_frame_host_ns,
            data_age_ms=None,
            last_error=self._last_error,
        )

    def close(self) -> None:
        self._open = False

    def __enter__(self) -> "TactileReplay":
        self.open()
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.close()
