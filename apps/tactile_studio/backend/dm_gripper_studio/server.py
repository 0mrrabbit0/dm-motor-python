"""JSON-lines hardware engine for the Tauri tactile studio.

The process deliberately has no GUI dependency. Tactile acquisition and motor
commands run in their own threads, while stdin/stdout form a small transport
boundary that can also be exercised without a WebView.
"""

from __future__ import annotations

import base64
import json
import math
import os
import queue
import socket
import sys
import threading
import time
from collections import deque
from dataclasses import asdict, dataclass, replace
from enum import Enum
from pathlib import Path
from typing import Any, Sequence

import cv2
import numpy as np

from dm_gripper.presentation.studio import (
    STREAM_PROTOCOL,
    TactileOutput,
    TactileRecorder,
    TactileSample,
    TactileStreamSubscriber,
)

from .diagnostics import summarize_opening_speed


VISUAL_MODES = ("rectify", "depth", "force", "vectors")
DISPLAY_INTERVAL_S = 1.0 / 40.0


def _motor_runtime_info() -> dict[str, Any]:
    info: dict[str, Any] = {
        "python": sys.executable,
        "python_version": ".".join(str(value) for value in sys.version_info[:3]),
        "available": False,
        "error": None,
    }
    try:
        from dm_gripper.runtime import maintenance  # noqa: F401
    except Exception as exc:
        info["error"] = str(exc)
    else:
        info["available"] = True
    return info


@dataclass(frozen=True)
class StudioBackendConfig:
    history_seconds: float
    record_directory: Path | None
    max_frames: int
    paced_source: bool
    adapter_serial: str | None
    can_id: int
    master_id: int
    calibration_path: Path | None
    calibration_directory: Path | None = None
    tactile_config_path: Path | None = None
    tactile_calibration_directory: Path | None = None
    friction_path: Path | None = None


@dataclass
class _TactileCalibrationSession:
    left_serial: str
    right_serial: str
    baseline_left_force: np.ndarray
    baseline_right_force: np.ndarray
    baseline_left_depth: np.ndarray
    baseline_right_depth: np.ndarray
    runtime: Any
    direct_force: Any
    loaded_left_force: np.ndarray | None = None
    loaded_left_depth: np.ndarray | None = None
    loaded_right_force: np.ndarray | None = None
    loaded_right_depth: np.ndarray | None = None
    next_stage: str = "left"


def _describe_tactile_config_record(
    path: Path | None,
    directory: Path | None,
) -> dict[str, Any] | None:
    if path is None:
        return None
    from dm_gripper.runtime.maintenance import (
        TactileCalibrationArchive,
        TactileSystemConfig,
        default_tactile_calibration_directory,
    )

    archive = TactileCalibrationArchive(
        directory or default_tactile_calibration_directory()
    )
    archived = archive.describe_active()
    if archived is not None and Path(archived.path) == path:
        return archived.to_dict()
    try:
        config = TactileSystemConfig.load(path)
        return {
            "calibration_id": None,
            "created_at": None,
            "path": str(path),
            "left_serial": config.left.serial_number,
            "right_serial": config.right.serial_number,
            "legacy": True,
        }
    except Exception:
        return None


class JsonEmitter:
    """Serialize complete events without interleaving worker output."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._closed = False

    def emit(self, event_type: str, **payload: Any) -> None:
        event = {"type": event_type, "time": time.time(), **payload}
        with self._lock:
            if self._closed:
                return
            try:
                print(
                    json.dumps(event, ensure_ascii=False, separators=(",", ":")),
                    flush=True,
                )
            except BrokenPipeError:
                self._closed = True

    def emit_serialized(self, event: bytes) -> None:
        """Forward a validated JSON event without parsing and encoding it again."""
        line = event.decode("utf-8")
        with self._lock:
            if self._closed:
                return
            try:
                print(line, flush=True)
            except BrokenPipeError:
                self._closed = True

    def log(self, level: str, message: str) -> None:
        self.emit("log", level=level, message=message)


class _FrameRate:
    def __init__(self) -> None:
        self._timestamps: deque[float] = deque(maxlen=60)

    def update(self) -> float:
        now = time.monotonic()
        self._timestamps.append(now)
        if len(self._timestamps) < 2:
            return 0.0
        elapsed = self._timestamps[-1] - self._timestamps[0]
        return 0.0 if elapsed <= 0 else (len(self._timestamps) - 1) / elapsed


def _normalize_scalar(data: np.ndarray, *, symmetric: bool = False) -> np.ndarray:
    values = np.asarray(data, dtype=np.float32)
    finite = values[np.isfinite(values)]
    if finite.size == 0:
        return np.zeros(values.shape, dtype=np.uint8)
    if symmetric:
        bound = float(np.percentile(np.abs(finite), 98))
        if bound <= np.finfo(np.float32).eps:
            return np.full(values.shape, 127, dtype=np.uint8)
        scaled = (np.clip(values, -bound, bound) + bound) * (255.0 / (2.0 * bound))
    else:
        low, high = (float(value) for value in np.percentile(finite, (2, 98)))
        if high - low <= np.finfo(np.float32).eps:
            return np.zeros(values.shape, dtype=np.uint8)
        scaled = (np.clip(values, low, high) - low) * (255.0 / (high - low))
    return scaled.astype(np.uint8)


def _as_bgr(image: np.ndarray | None) -> np.ndarray | None:
    if image is None:
        return None
    array = np.asarray(image)
    if array.ndim == 2:
        return cv2.cvtColor(_normalize_scalar(array), cv2.COLOR_GRAY2BGR)
    if array.ndim != 3:
        return None
    if array.shape[-1] == 4:
        return cv2.cvtColor(array.astype(np.uint8), cv2.COLOR_BGRA2BGR)
    if array.shape[-1] == 3:
        if array.dtype == np.uint8:
            return np.array(array, copy=True)
        return np.stack(
            [_normalize_scalar(array[..., index]) for index in range(3)], axis=-1
        )
    return None


def _depth_image(sample: TactileSample) -> np.ndarray | None:
    if sample.depth is None:
        return None
    return cv2.applyColorMap(_normalize_scalar(sample.depth), cv2.COLORMAP_TURBO)


def _force_image(sample: TactileSample) -> np.ndarray | None:
    force = sample.get(TactileOutput.FORCE)
    if not isinstance(force, np.ndarray) or force.ndim != 3 or force.shape[-1] < 3:
        return None
    return cv2.applyColorMap(
        _normalize_scalar(force[..., 2], symmetric=True), cv2.COLORMAP_TURBO
    )


def _vector_image(sample: TactileSample) -> np.ndarray | None:
    base = _as_bgr(sample.rectify)
    force = sample.get(TactileOutput.FORCE)
    markers = sample.get(TactileOutput.MARKER_2D)
    if base is None:
        if not isinstance(force, np.ndarray) and not isinstance(markers, np.ndarray):
            return None
        base = np.full((400, 700, 3), 232, dtype=np.uint8)
    height, width = base.shape[:2]
    if isinstance(markers, np.ndarray) and markers.ndim >= 2 and markers.shape[-1] == 2:
        points = markers.reshape(-1, 2)
        if (
            points.size
            and isinstance(force, np.ndarray)
            and force.ndim >= 2
            and np.nanmax(points[:, 0]) <= force.shape[1] + 2
        ):
            points = points * np.asarray(
                (
                    width / max(1, force.shape[1] - 1),
                    height / max(1, force.shape[0] - 1),
                )
            )
        for x_value, y_value in points[:: max(1, len(points) // 240)]:
            if math.isfinite(float(x_value)) and math.isfinite(float(y_value)):
                center = (int(round(x_value)), int(round(y_value)))
                cv2.circle(base, center, 4, (34, 42, 31), -1, cv2.LINE_AA)
                cv2.circle(base, center, 2, (112, 221, 247), -1, cv2.LINE_AA)
    if isinstance(force, np.ndarray) and force.ndim == 3 and force.shape[-1] >= 2:
        rows, columns = force.shape[:2]
        stride = max(1, int(math.ceil(max(rows, columns) / 18)))
        sampled = np.asarray(force[::stride, ::stride, :2], dtype=np.float32)
        magnitudes = np.linalg.norm(sampled, axis=-1)
        finite_magnitudes = magnitudes[np.isfinite(magnitudes)]
        scale_bound = (
            float(np.percentile(finite_magnitudes, 95))
            if finite_magnitudes.size
            else 0.0
        )
        arrow_bound = max(
            12.0,
            min(width / max(columns, 1), height / max(rows, 1)) * 1.15,
        )
        noise_floor = max(np.finfo(np.float32).eps, scale_bound * 0.015)
        for row in range(0, rows, stride):
            for column in range(0, columns, stride):
                vector = np.asarray(force[row, column, :2], dtype=np.float32)
                if not np.isfinite(vector).all() or scale_bound <= noise_floor:
                    continue
                magnitude = float(np.linalg.norm(vector))
                if magnitude <= noise_floor:
                    continue
                start = (int((column + 0.5) * width / columns), int((row + 0.5) * height / rows))
                direction = vector / magnitude
                length = max(5.0, min(arrow_bound, magnitude / scale_bound * arrow_bound))
                end = (
                    int(np.clip(round(start[0] + float(direction[0]) * length), 2, width - 3)),
                    int(np.clip(round(start[1] + float(direction[1]) * length), 2, height - 3)),
                )
                if end == start:
                    continue
                # A dark keyline keeps the measured vectors legible over both
                # bright contact regions and the dark camera background.
                cv2.arrowedLine(base, start, end, (34, 42, 31), 5, cv2.LINE_AA, tipLength=0.34)
                cv2.arrowedLine(base, start, end, (72, 216, 250), 2, cv2.LINE_AA, tipLength=0.34)
    return base


def _encode_image(image: np.ndarray | None, *, quality: int = 82) -> str | None:
    bgr = _as_bgr(image)
    if bgr is None:
        return None
    height, width = bgr.shape[:2]
    if width > 960:
        scale = 960.0 / width
        bgr = cv2.resize(bgr, (960, max(1, int(height * scale))), interpolation=cv2.INTER_AREA)
    ok, encoded = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        return None
    return "data:image/jpeg;base64," + base64.b64encode(encoded).decode("ascii")


def sample_payload(
    sample: TactileSample,
    fps: float,
    visual_mode: str = "all",
    *,
    image_quality: int = 82,
) -> dict[str, Any]:
    """Convert one tactile sample into the stable frontend event schema."""
    if visual_mode not in (*VISUAL_MODES, "all", "none"):
        raise ValueError(f"unsupported visual mode: {visual_mode}")
    resultant = sample.force_resultant
    force_values = None
    if isinstance(resultant, np.ndarray) and resultant.size >= 6:
        force_values = [float(value) for value in np.asarray(resultant).reshape(-1)[:6]]
    images: dict[str, str | None] = dict.fromkeys(VISUAL_MODES)
    requested_modes = VISUAL_MODES if visual_mode == "all" else (visual_mode,)
    for mode in requested_modes:
        if mode == "rectify":
            images[mode] = _encode_image(sample.rectify, quality=image_quality)
        elif mode == "depth":
            images[mode] = _encode_image(_depth_image(sample), quality=image_quality)
        elif mode == "force":
            images[mode] = _encode_image(_force_image(sample), quality=image_quality)
        elif mode == "vectors":
            images[mode] = _encode_image(_vector_image(sample), quality=image_quality)
    return {
        "sensor_id": sample.sensor_id,
        "frame_seq": sample.frame_seq,
        "age_ms": sample.age_ms,
        "fps": fps,
        "backend": sample.inference_backend.value,
        "inference_error": sample.inference_error,
        "outputs": sorted(output.value for output in sample.valid_outputs),
        "force_resultant": force_values,
        "image_mode": visual_mode,
        "images": images,
    }


class TactileEngine(threading.Thread):
    def __init__(
        self,
        sources: Sequence[Any],
        config: StudioBackendConfig,
        emitter: JsonEmitter,
    ) -> None:
        super().__init__(name="tactile-engine", daemon=True)
        self._sources = tuple(sources)
        self._config = config
        self._emitter = emitter
        self._stop_event = threading.Event()
        self._paused = threading.Event()
        self._visual_mode = "rectify"
        self._visual_mode_lock = threading.Lock()
        self._recorder_lock = threading.Lock()
        self._recorders: list[TactileRecorder] = []
        self._requested_recording = config.record_directory
        self._calibration_commands: queue.Queue[
            tuple[str, dict[str, Any], str | None]
        ] = queue.Queue()
        self._calibration_abort = threading.Event()
        self._calibration_session: _TactileCalibrationSession | None = None
        self._active_tactile_config_path = config.tactile_config_path
        self._tactile_calibration_directory = config.tactile_calibration_directory
        if self._tactile_calibration_directory is None:
            from dm_gripper.runtime.maintenance import (
                default_tactile_calibration_directory,
            )

            self._tactile_calibration_directory = (
                default_tactile_calibration_directory()
            )

    def request_stop(self) -> None:
        self._stop_event.set()
        self._calibration_abort.set()

    def post_calibration(
        self,
        action: str,
        arguments: dict[str, Any],
        request_id: str | None,
    ) -> None:
        self._calibration_commands.put((action, arguments, request_id))

    def abort_calibration(self) -> None:
        self._calibration_abort.set()
        self._calibration_commands.put(("abort_tactile_calibration", {}, None))

    def set_paused(self, paused: bool) -> None:
        if paused:
            self._paused.set()
        else:
            self._paused.clear()
        self._emitter.emit("tactile_status", state="paused" if paused else "online")

    def set_visual_mode(self, mode: str | None) -> None:
        normalized = "none" if mode is None else str(mode)
        if normalized not in (*VISUAL_MODES, "none"):
            raise ValueError(f"unsupported visual mode: {normalized}")
        with self._visual_mode_lock:
            self._visual_mode = normalized

    def start_recording(self, directory: Path) -> None:
        with self._recorder_lock:
            if self._recorders:
                raise RuntimeError("触觉数据已在记录")
            recorders: list[TactileRecorder] = []
            try:
                for source in self._sources:
                    target = directory if len(self._sources) == 1 else directory / source.sensor_id
                    recorder = TactileRecorder(
                        target,
                        sensor_id=source.sensor_id,
                        metadata={"producer": "dm-tactile-studio", "transport": "tauri-jsonl"},
                    )
                    recorder.open()
                    recorders.append(recorder)
            except Exception:
                for recorder in recorders:
                    recorder.close()
                raise
            self._recorders = recorders
        self._emitter.emit("recording_status", active=True, directory=str(directory))

    def stop_recording(self) -> None:
        with self._recorder_lock:
            recorders, self._recorders = self._recorders, []
        total = sum(recorder.frame_count for recorder in recorders)
        for recorder in recorders:
            recorder.close()
        self._emitter.emit("recording_status", active=False, frame_count=total)

    def tactile_calibration_record(self) -> dict[str, Any] | None:
        return _describe_tactile_config_record(
            self._active_tactile_config_path,
            self._tactile_calibration_directory,
        )

    def _emit_calibration_phase(
        self,
        phase: str,
        message: str,
        *,
        progress: float | None = None,
        result: dict[str, Any] | None = None,
    ) -> None:
        payload: dict[str, Any] = {
            "phase": phase,
            "message": message,
            "running": phase not in {"idle", "complete", "failed"},
        }
        if progress is not None:
            payload["progress"] = progress
        if result is not None:
            payload["result"] = result
        self._emitter.emit("tactile_calibration_phase", **payload)

    def _capture_calibration_stage(
        self,
        phase: str,
        message: str,
        *,
        samples: int,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        from dm_gripper.runtime.maintenance import (
            SynchronizedTactileReader,
            capture_calibration_samples,
        )

        self._emit_calibration_phase(phase, message, progress=0.0)
        reader = SynchronizedTactileReader(
            self._sources[0],
            self._sources[1],
            max_pair_delta_ms=35.0,
        )
        reader.start()
        try:
            return capture_calibration_samples(
                reader,
                samples,
                progress=lambda completed, total: self._emit_calibration_phase(
                    phase,
                    message,
                    progress=completed / total,
                ),
                abort_requested=self._calibration_abort.is_set,
            )
        finally:
            reader.stop()

    def _require_tactile_calibration_sources(self) -> tuple[Any, Any]:
        if len(self._sources) != 2:
            raise RuntimeError("触觉标定需要直接连接两块传感器")
        left, right = self._sources
        for source in (left, right):
            if not callable(getattr(source, "calibrate_no_contact", None)):
                raise RuntimeError("触觉标定只支持 Studio 主动连接的 Xense 设备")
            outputs = set(getattr(source, "outputs", ()))
            if not {TactileOutput.DEPTH, TactileOutput.FORCE_RESULTANT}.issubset(
                outputs
            ):
                raise RuntimeError("触觉标定需要在数据源设置中启用推理输出")
        return left, right

    def _control_template(self) -> tuple[Any, Any]:
        from dm_gripper.runtime.maintenance import (
            DirectForceControllerConfig,
            TactileRuntimeConfig,
            TactileSystemConfig,
        )

        path = self._active_tactile_config_path
        if path is None:
            return TactileRuntimeConfig(), DirectForceControllerConfig()
        config = TactileSystemConfig.load(path)
        return config.runtime, config.direct_force

    def _start_tactile_calibration(
        self,
        arguments: dict[str, Any],
    ) -> dict[str, Any]:
        if self._calibration_session is not None:
            raise RuntimeError("已有触觉标定正在进行")
        with self._recorder_lock:
            if self._recorders:
                raise RuntimeError("请先停止样本记录再进行触觉标定")
        left, right = self._require_tactile_calibration_sources()
        requested_left = str(arguments.get("left_serial") or left.sensor_id)
        requested_right = str(arguments.get("right_serial") or right.sensor_id)
        if requested_left != left.sensor_id or requested_right != right.sensor_id:
            raise RuntimeError("左右传感器顺序与当前 Studio 数据源不一致")
        samples = int(arguments.get("samples", 120))
        if not 30 <= samples <= 1000:
            raise ValueError("触觉标定采样数必须在 30 到 1000 之间")
        runtime, direct_force = self._control_template()
        self._calibration_abort.clear()
        self._emit_calibration_phase(
            "calibrating_reference",
            "正在执行 Xense 无接触校零",
        )
        for _ in range(5):
            if self._calibration_abort.is_set():
                raise RuntimeError("触觉标定已中止")
            left.read()
            right.read()
        left.calibrate_no_contact()
        right.calibrate_no_contact()
        for _ in range(5):
            if self._calibration_abort.is_set():
                raise RuntimeError("触觉标定已中止")
            left.read()
            right.read()
        baseline = self._capture_calibration_stage(
            "capturing_baseline",
            "正在采集双侧无接触基线",
            samples=samples,
        )
        self._calibration_session = _TactileCalibrationSession(
            left_serial=left.sensor_id,
            right_serial=right.sensor_id,
            baseline_left_force=baseline[0],
            baseline_right_force=baseline[1],
            baseline_left_depth=baseline[2],
            baseline_right_depth=baseline[3],
            runtime=runtime,
            direct_force=direct_force,
        )
        result = {"left_serial": left.sensor_id, "right_serial": right.sensor_id}
        self._emit_calibration_phase(
            "awaiting_left_press",
            "请只垂直按压左侧触觉面中心并保持稳定",
            result=result,
        )
        return result

    def _capture_tactile_calibration(
        self,
        arguments: dict[str, Any],
    ) -> dict[str, Any]:
        session = self._calibration_session
        if session is None:
            raise RuntimeError("当前没有进行中的触觉标定")
        stage = str(arguments.get("stage", ""))
        if stage != session.next_stage:
            raise RuntimeError(
                f"当前应采集 {session.next_stage} 阶段，收到 {stage or '空'}"
            )
        samples = int(arguments.get("samples", 120))
        if not 30 <= samples <= 1000:
            raise ValueError("触觉标定采样数必须在 30 到 1000 之间")
        if stage == "left":
            captured = self._capture_calibration_stage(
                "capturing_left_press",
                "正在采集左侧稳定按压响应",
                samples=samples,
            )
            from dm_gripper.runtime.maintenance import calibrate_sensor_response

            calibrate_sensor_response(
                session.left_serial,
                session.baseline_left_force,
                captured[0],
                session.baseline_left_depth,
                captured[2],
            )
            session.loaded_left_force = captured[0]
            session.loaded_left_depth = captured[2]
            session.next_stage = "right"
            self._emit_calibration_phase(
                "awaiting_right_press",
                "请释放左侧，再只垂直按压右侧触觉面中心",
            )
            return {"captured": "left"}
        if stage == "right":
            captured = self._capture_calibration_stage(
                "capturing_right_press",
                "正在采集右侧稳定按压响应",
                samples=samples,
            )
            from dm_gripper.runtime.maintenance import calibrate_sensor_response

            calibrate_sensor_response(
                session.right_serial,
                session.baseline_right_force,
                captured[1],
                session.baseline_right_depth,
                captured[3],
            )
            session.loaded_right_force = captured[1]
            session.loaded_right_depth = captured[3]
            session.next_stage = "release"
            self._emit_calibration_phase(
                "awaiting_release",
                "请释放两侧触觉面，保持完全无接触",
            )
            return {"captured": "right"}
        return self._finish_tactile_calibration(session, samples=samples)

    def _finish_tactile_calibration(
        self,
        session: _TactileCalibrationSession,
        *,
        samples: int,
    ) -> dict[str, Any]:
        from dm_gripper.runtime.maintenance import (
            AdmittanceConfig,
            build_tactile_control_config,
            calibrate_sensor_response,
            release_diagnostics,
        )
        from dm_gripper.runtime.maintenance import TactileCalibrationArchive

        if (
            session.loaded_left_force is None
            or session.loaded_left_depth is None
            or session.loaded_right_force is None
            or session.loaded_right_depth is None
        ):
            raise RuntimeError("左右按压响应尚未完整采集")
        released = self._capture_calibration_stage(
            "capturing_release",
            "正在验证释放后的回零状态",
            samples=samples,
        )
        self._emit_calibration_phase("saving", "正在验证结果并保存完整配置")
        left = calibrate_sensor_response(
            session.left_serial,
            session.baseline_left_force,
            session.loaded_left_force,
            session.baseline_left_depth,
            session.loaded_left_depth,
        )
        right = calibrate_sensor_response(
            session.right_serial,
            session.baseline_right_force,
            session.loaded_right_force,
            session.baseline_right_depth,
            session.loaded_right_depth,
        )
        release = {
            "left": release_diagnostics(
                session.baseline_left_force,
                released[0],
            ),
            "right": release_diagnostics(
                session.baseline_right_force,
                released[1],
            ),
        }
        if not all(
            bool(side["returned_to_baseline"]) for side in release.values()
        ):
            self._emitter.log(
                "warning",
                "触觉标定已保存，但释放后仍有可见零点偏移；使用前建议查看力曲线",
            )
        payload = build_tactile_control_config(
            left,
            right,
            runtime=session.runtime,
            direct_force=session.direct_force,
        )
        payload["release_validation"] = release
        archive = TactileCalibrationArchive(self._tactile_calibration_directory)
        path, calibration_id, created_at = archive.allocate_path(
            left_serial=session.left_serial,
            right_serial=session.right_serial,
        )
        path.write_text(
            json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
        record = archive.activate(
            path,
            calibration_id=calibration_id,
            created_at=created_at,
            left_serial=session.left_serial,
            right_serial=session.right_serial,
        )
        self._active_tactile_config_path = Path(record.path)
        self._calibration_session = None
        result = {
            "record": record.to_dict(),
            "left": {
                "serial_number": left["serial_number"],
                "normal_axis": left["normal_axis"],
                "response_snr": left["response_snr"],
            },
            "right": {
                "serial_number": right["serial_number"],
                "normal_axis": right["normal_axis"],
                "response_snr": right["response_snr"],
            },
            "release_validation": release,
        }
        self._emit_calibration_phase(
            "complete",
            "双触觉标定完成，完整控制配置已设为当前版本",
            progress=1.0,
            result=result,
        )
        self._emitter.emit(
            "force_control_capability",
            capability={
                "available": True,
                "reason": None,
                "config_path": str(record.path),
                "max_force_n": session.runtime.verified_max_force_n,
                "max_open_speed_pct_s": session.runtime.max_open_speed_pct_s,
                "admittance": asdict(session.direct_force.admittance_config()),
                "admittance_profiles": {
                    profile: asdict(AdmittanceConfig.from_profile(profile))
                    for profile in ("default", "delicate", "tweezer")
                },
            },
        )
        return result

    def _execute_calibration_command(
        self,
        action: str,
        arguments: dict[str, Any],
    ) -> Any:
        if action == "calibrate_tactile":
            return self._start_tactile_calibration(arguments)
        if action == "capture_tactile_calibration":
            return self._capture_tactile_calibration(arguments)
        if action == "abort_tactile_calibration":
            self._calibration_abort.set()
            self._calibration_session = None
            self._emit_calibration_phase("idle", "触觉标定已中止")
            return None
        raise ValueError(f"未知触觉标定操作：{action}")

    def _process_calibration_commands(self) -> None:
        while True:
            try:
                action, arguments, request_id = self._calibration_commands.get_nowait()
            except queue.Empty:
                return
            try:
                result = self._execute_calibration_command(action, arguments)
            except Exception as exc:
                if action == "calibrate_tactile":
                    self._calibration_session = None
                    self._emit_calibration_phase("failed", str(exc))
                elif action == "capture_tactile_calibration":
                    session = self._calibration_session
                    if session is not None:
                        retry_phase = {
                            "left": "awaiting_left_press",
                            "right": "awaiting_right_press",
                            "release": "awaiting_release",
                        }[session.next_stage]
                        self._emit_calibration_phase(
                            retry_phase,
                            f"采集未通过：{exc}。调整后可重新采集当前阶段",
                        )
                self._emitter.emit(
                    "action_result",
                    request_id=request_id,
                    action=action,
                    ok=False,
                    message=str(exc),
                    result=None,
                )
                self._emitter.log("error", f"{action}：{exc}")
            else:
                self._emitter.emit(
                    "action_result",
                    request_id=request_id,
                    action=action,
                    ok=True,
                    message="操作完成",
                    result=result,
                )

    def run(self) -> None:
        meters = {source.sensor_id: _FrameRate() for source in self._sources}
        updates = 0
        display_condition = threading.Condition()
        latest_display: tuple[list[TactileSample], dict[str, float]] | None = None
        display_stopping = False

        def display_loop() -> None:
            nonlocal latest_display
            next_display_s = time.monotonic()
            while True:
                with display_condition:
                    while latest_display is None and not display_stopping:
                        display_condition.wait(timeout=0.1)
                    if display_stopping and latest_display is None:
                        return
                    remaining = next_display_s - time.monotonic()
                    if remaining > 0 and not display_stopping:
                        display_condition.wait(timeout=remaining)
                        continue
                    item, latest_display = latest_display, None
                samples, rates = item
                with self._visual_mode_lock:
                    visual_mode = self._visual_mode
                try:
                    payload = [
                        sample_payload(sample, rates[sample.sensor_id], visual_mode)
                        for sample in samples
                    ]
                    self._emitter.emit("tactile_frame", sensors=payload)
                except Exception as exc:
                    self._emitter.log("warning", f"触觉画面生成失败：{exc}")
                next_display_s += DISPLAY_INTERVAL_S
                now_s = time.monotonic()
                if now_s - next_display_s > DISPLAY_INTERVAL_S:
                    next_display_s = now_s + DISPLAY_INTERVAL_S

        display_thread = threading.Thread(
            target=display_loop,
            name="tactile-display",
            daemon=True,
        )
        try:
            for source in self._sources:
                source.open()
            display_thread.start()
            self._emitter.emit(
                "tactile_status",
                state="online",
                sensors=[source.sensor_id for source in self._sources],
            )
            if self._requested_recording is not None:
                self.start_recording(self._requested_recording)
            while not self._stop_event.is_set() and (
                self._config.max_frames == 0 or updates < self._config.max_frames
            ):
                self._process_calibration_commands()
                if self._paused.is_set():
                    time.sleep(0.025)
                    continue
                samples = [source.read() for source in self._sources]
                with self._recorder_lock:
                    if self._recorders:
                        for recorder, sample in zip(self._recorders, samples, strict=True):
                            recorder.record(sample)
                rates = {
                    sample.sensor_id: meters[sample.sensor_id].update()
                    for sample in samples
                }
                with display_condition:
                    # The WebView only needs the newest visual sample. Replacing
                    # a pending display frame prevents rendering or IPC latency
                    # from ever applying back-pressure to hardware acquisition.
                    latest_display = (samples, rates)
                    display_condition.notify()
                updates += 1
                if self._config.paced_source:
                    time.sleep(1.0 / 30.0)
        except Exception as exc:
            self._emitter.emit("tactile_status", state="fault", message=str(exc))
            self._emitter.log("error", f"触觉采集故障：{exc}")
        finally:
            with display_condition:
                display_stopping = True
                display_condition.notify_all()
            if display_thread.is_alive():
                display_thread.join(timeout=2.0)
            try:
                self.stop_recording()
            except Exception as exc:
                self._emitter.log("warning", f"结束记录失败：{exc}")
            for source in reversed(self._sources):
                try:
                    source.close()
                except Exception:
                    pass
            self._emitter.emit("tactile_status", state="offline", updates=updates)


class SharedTactileEngine(threading.Thread):
    """Relay an existing tactile owner's stream without opening hardware."""

    def __init__(self, stream_path: Path, emitter: JsonEmitter) -> None:
        super().__init__(name="tactile-observer", daemon=True)
        self._stream_path = Path(stream_path)
        self._emitter = emitter
        self._stop_event = threading.Event()
        self._paused = threading.Event()
        self._lock = threading.Lock()
        self._visual_mode = "rectify"
        self._subscriber: TactileStreamSubscriber | None = None
        self._connected = False

    def request_stop(self) -> None:
        self._stop_event.set()
        with self._lock:
            subscriber = self._subscriber
        if subscriber is not None:
            subscriber.close()

    def set_paused(self, paused: bool) -> None:
        if paused:
            self._paused.set()
        else:
            self._paused.clear()
        state = "paused" if paused else "online" if self._connected else "offline"
        self._emitter.emit("tactile_status", state=state)

    def set_visual_mode(self, mode: str | None) -> None:
        normalized = "none" if mode is None else str(mode)
        if normalized not in (*VISUAL_MODES, "none"):
            raise ValueError(f"unsupported visual mode: {normalized}")
        # The publisher encodes only the requested view. Reconnecting updates
        # the subscription without adding a control path into force logic.
        requested = "rectify" if normalized == "none" else normalized
        with self._lock:
            if requested == self._visual_mode:
                return
            self._visual_mode = requested
            subscriber = self._subscriber
        if subscriber is not None:
            subscriber.close()

    def start_recording(self, directory: Path) -> None:
        raise RuntimeError(
            "共享观察模式不拥有原始传感器；请在运行触觉控制的程序中记录数据"
        )

    def stop_recording(self) -> None:
        self._emitter.emit("recording_status", active=False)

    def run(self) -> None:
        updates = 0
        waiting_logged = False
        session_announced = False
        while not self._stop_event.is_set():
            with self._lock:
                mode = self._visual_mode
            subscriber = TactileStreamSubscriber(
                self._stream_path,
                visual_mode=mode,
            )
            with self._lock:
                self._subscriber = subscriber
            try:
                subscriber.connect(timeout_s=0.5)
            except (OSError, ConnectionError, TimeoutError, ValueError):
                if not waiting_logged:
                    self._emitter.emit("tactile_status", state="offline")
                    self._emitter.log(
                        "info",
                        f"等待触觉程序发布实时流：{self._stream_path}",
                    )
                    waiting_logged = True
                self._stop_event.wait(0.25)
                continue
            self._connected = True
            waiting_logged = False
            first_frame = True
            try:
                while not self._stop_event.is_set():
                    try:
                        encoded = subscriber.read_encoded(timeout_s=0.75)
                    except socket.timeout:
                        continue
                    except (OSError, ConnectionError, ValueError, RuntimeError):
                        break
                    if first_frame:
                        message = json.loads(encoded.decode("utf-8"))
                        if (
                            not isinstance(message, dict)
                            or message.get("type") != "tactile_frame"
                            or int(message.get("protocol", -1)) != STREAM_PROTOCOL
                            or not isinstance(message.get("sensors"), list)
                        ):
                            break
                        sensors = message["sensors"]
                        self._emitter.emit(
                            "tactile_status",
                            state="paused" if self._paused.is_set() else "online",
                            sensors=[str(sensor.get("sensor_id", "")) for sensor in sensors],
                            source="shared",
                        )
                        if not session_announced:
                            self._emitter.log("success", "已接入触觉程序的共享实时流")
                            session_announced = True
                        first_frame = False
                    if not self._paused.is_set():
                        self._emitter.emit_serialized(encoded)
                        updates += 1
            finally:
                self._connected = False
                subscriber.close()
                with self._lock:
                    mode_changed = self._visual_mode != mode
                    if self._subscriber is subscriber:
                        self._subscriber = None
                if not self._stop_event.is_set() and not mode_changed:
                    session_announced = False
                    self._emitter.emit("tactile_status", state="offline")
        self._emitter.emit("tactile_status", state="offline", updates=updates)


class ForceControlEngine(threading.Thread):
    """Hand Studio-owned hardware to the production tactile grasp service."""

    ACTIONS = {
        "force_connect",
        "force_grasp",
        "force_set_target",
        "force_configure_admittance",
        "force_release",
        "force_stop",
        "force_disconnect",
    }

    def __init__(
        self,
        sources: Sequence[Any],
        emitter: JsonEmitter,
        motor_engine: Any,
        *,
        suspend_direct_tactile,
        restore_direct_tactile,
        tactile_config_path,
    ) -> None:
        super().__init__(name="force-control-engine", daemon=True)
        self._sources = tuple(sources)
        self._emitter = emitter
        self._motor_engine = motor_engine
        self._suspend_direct_tactile = suspend_direct_tactile
        self._restore_direct_tactile = restore_direct_tactile
        self._tactile_config_path = tactile_config_path
        self._commands: queue.PriorityQueue[
            tuple[int, int, str, dict[str, Any], str | None]
        ] = queue.PriorityQueue()
        self._sequence = 0
        self._stop_event = threading.Event()
        self._lock = threading.RLock()
        self._service: Any = None
        self._observer: SharedTactileEngine | None = None
        self._source_outputs: tuple[tuple[Any, ...], ...] = ()
        self._transitioning = False
        runtime_directory = Path(os.environ.get("XDG_RUNTIME_DIR", "/tmp"))
        self._stream_path = runtime_directory / (
            f"dm-tactile-studio-force-{os.getuid()}-{os.getpid()}.sock"
        )

    @property
    def owns_tactile(self) -> bool:
        with self._lock:
            return self._transitioning or self._service is not None

    @property
    def motor_control_locked(self) -> bool:
        with self._lock:
            service = self._service
            transitioning = self._transitioning
        if transitioning:
            return True
        if service is None:
            return False
        state = service.get_state()
        return str(getattr(state.lifecycle, "value", state.lifecycle)) in {
            "active",
            "releasing",
        }

    def capability(self) -> dict[str, Any]:
        path = self._tactile_config_path()
        if len(self._sources) != 2:
            return {
                "available": False,
                "reason": "触觉力控需要 Studio 主动连接两块传感器",
                "config_path": None if path is None else str(path),
            }
        if path is None or not Path(path).is_file():
            return {
                "available": False,
                "reason": "请先在标定中心完成双触觉标定",
                "config_path": None,
            }
        try:
            from dm_gripper.runtime.maintenance import (
                AdmittanceConfig,
                TactileSystemConfig,
            )

            config = TactileSystemConfig.load(path)
            config.require_validated()
        except Exception as exc:
            return {
                "available": False,
                "reason": f"触觉标定文件不可用：{exc}",
                "config_path": str(path),
            }
        selected_ids = tuple(str(source.sensor_id) for source in self._sources)
        configured_ids = (
            config.left.serial_number,
            config.right.serial_number,
        )
        if selected_ids != configured_ids:
            return {
                "available": False,
                "reason": (
                    "当前左右传感器与标定不匹配："
                    f"已连接 {selected_ids[0]} / {selected_ids[1]}，"
                    f"标定要求 {configured_ids[0]} / {configured_ids[1]}"
                ),
                "config_path": str(path),
            }
        return {
            "available": True,
            "reason": None,
            "config_path": str(path),
            "max_force_n": config.runtime.verified_max_force_n,
            "max_open_speed_pct_s": config.runtime.max_open_speed_pct_s,
            "admittance": asdict(config.direct_force.admittance_config()),
            "admittance_profiles": {
                profile: asdict(AdmittanceConfig.from_profile(profile))
                for profile in ("default", "delicate", "tweezer")
            },
        }

    def post(
        self,
        action: str,
        arguments: dict[str, Any] | None = None,
        *,
        request_id: str | None = None,
        priority: int = 10,
    ) -> None:
        self._sequence += 1
        self._commands.put(
            (priority, self._sequence, action, arguments or {}, request_id)
        )

    def request_stop(self) -> None:
        self._stop_event.set()
        self.post("force_disconnect", priority=0)

    def emergency_stop(self) -> None:
        with self._lock:
            service = self._service
        if service is not None:
            try:
                service.stop("emergency")
            except Exception:
                pass

    def set_paused(self, paused: bool) -> bool:
        with self._lock:
            observer = self._observer
        if observer is None:
            return False
        observer.set_paused(paused)
        return True

    def set_visual_mode(self, mode: str | None) -> bool:
        with self._lock:
            observer = self._observer
        if observer is None:
            return False
        observer.set_visual_mode(mode)
        return True

    def _restore_outputs(self) -> None:
        for source, outputs in zip(
            self._sources,
            self._source_outputs,
            strict=True,
        ):
            try:
                source.set_outputs(outputs)
            except Exception as exc:
                self._emitter.log(
                    "warning",
                    f"恢复 {source.sensor_id} 输出选择失败：{exc}",
                )
        self._source_outputs = ()

    def _connect(self) -> dict[str, Any]:
        with self._lock:
            if self._service is not None:
                return self.capability()
            if self._transitioning:
                raise RuntimeError("触觉力控资源正在切换")
            self._transitioning = True
        suspended = False
        try:
            self._emitter.emit(
                "force_control_state",
                state={
                    "connected": False,
                    "lifecycle": "connecting",
                    "active": False,
                    "direct_force_phase": "idle",
                },
            )
            capability = self.capability()
            if not capability["available"]:
                raise RuntimeError(str(capability["reason"]))
            controller = self._motor_engine._require_controller()
            self._source_outputs = tuple(
                tuple(getattr(source, "outputs", ())) for source in self._sources
            )
            self._suspend_direct_tactile()
            suspended = True
            from dm_gripper.runtime.maintenance import (
                open_tactile_service_from_sources,
            )

            service = open_tactile_service_from_sources(
                controller,
                self._sources[0],
                self._sources[1],
                config_path=str(self._tactile_config_path()),
                publish_stream=True,
                stream_path=str(self._stream_path),
            )
            observer = SharedTactileEngine(self._stream_path, self._emitter)
            observer.start()
            with self._lock:
                self._service = service
                self._observer = observer
            self._emit_admittance_config(service)
            self._emitter.emit(
                "force_control_connection",
                connected=True,
                config_path=str(self._tactile_config_path()),
            )
            self._emitter.log("success", "触觉恒力控制已接管双侧传感器")
            return capability
        except Exception:
            self._restore_outputs()
            if suspended:
                self._restore_direct_tactile()
            raise
        finally:
            with self._lock:
                self._transitioning = False

    def _disconnect(self, *, restore_direct: bool) -> None:
        with self._lock:
            observer, self._observer = self._observer, None
            service, self._service = self._service, None
        owned_resources = observer is not None or service is not None
        try:
            if observer is not None:
                observer.request_stop()
                observer.join(timeout=2.0)
            if service is not None:
                service.close()
        finally:
            if owned_resources:
                self._restore_outputs()
                if restore_direct:
                    self._restore_direct_tactile()
                self._emitter.emit("force_control_connection", connected=False)
                self._emitter.log("info", "触觉恒力控制已断开")

    @staticmethod
    def _state_payload(state: Any) -> dict[str, Any]:
        payload = asdict(state)
        for key, value in tuple(payload.items()):
            if isinstance(value, Enum):
                payload[key] = value.value
        return payload

    def _emit_state(self) -> None:
        with self._lock:
            service = self._service
        if service is None:
            self._emitter.emit(
                "force_control_state",
                state={
                    "connected": False,
                    "lifecycle": "disabled",
                    "active": False,
                    "direct_force_phase": "idle",
                },
            )
            return
        self._emitter.emit(
            "force_control_state",
            state=self._state_payload(service.get_state()),
        )

    def _wait_for_result(self, service: Any, timeout_s: float) -> None:
        try:
            result = service.wait_for_result(timeout_s=timeout_s + 1.0)
        except Exception as exc:
            self._emitter.emit(
                "force_grasp_result",
                ok=False,
                result=None,
                message=str(exc),
            )
            return
        self._emitter.emit(
            "force_grasp_result",
            ok=bool(result.success),
            result=asdict(result),
            message=result.reason,
        )

    def _emit_admittance_config(self, service: Any) -> dict[str, float]:
        payload = asdict(service.get_admittance_config())
        self._emitter.emit("force_admittance_config", config=payload)
        return payload

    def _execute(self, action: str, arguments: dict[str, Any]) -> Any:
        if action == "force_connect":
            return self._connect()
        if action == "force_disconnect":
            self._disconnect(restore_direct=not self._stop_event.is_set())
            return None
        if action == "force_grasp":
            self._connect()
            with self._lock:
                service = self._service
            assert service is not None
            from dm_gripper.runtime.maintenance import DirectForceGraspCommand

            command = DirectForceGraspCommand(
                target_force_n=float(arguments["target_force_n"]),
                timeout_s=float(arguments.get("timeout_s", 15.0)),
                adaptive_slip=bool(arguments.get("slip_control", False)),
                tactile_failure_policy=str(
                    arguments.get("tactile_failure_policy", "release")
                ),
            )
            service.start_force_grasp(command)
            threading.Thread(
                target=self._wait_for_result,
                args=(service, command.timeout_s),
                name="force-grasp-result",
                daemon=True,
            ).start()
            return {"started": True, "target_force_n": command.target_force_n}
        if action == "force_set_target":
            with self._lock:
                service = self._service
            if service is None:
                raise RuntimeError("触觉恒力控制尚未连接")
            target = float(arguments["target_force_n"])
            service.set_force(target)
            return {"target_force_n": target}
        if action == "force_configure_admittance":
            self._connect()
            with self._lock:
                service = self._service
            assert service is not None
            from dm_gripper.runtime.maintenance import AdmittanceConfig

            current = asdict(service.get_admittance_config())
            supported = set(current)
            unknown = set(arguments) - supported
            if unknown:
                raise ValueError(
                    "不支持的导纳参数：" + ", ".join(sorted(unknown))
                )
            values = {
                name: float(arguments.get(name, value))
                for name, value in current.items()
            }
            service.configure_admittance(AdmittanceConfig(**values))
            return self._emit_admittance_config(service)
        if action == "force_release":
            with self._lock:
                service = self._service
            if service is None:
                raise RuntimeError("触觉恒力控制尚未连接")
            service.release(
                float(arguments.get("open_to_pct", 100.0)),
                float(arguments.get("max_open_speed_pct_s", 30.0)),
            )
            return None
        if action == "force_stop":
            with self._lock:
                service = self._service
            if service is not None:
                service.stop("operator_stop")
            return None
        raise ValueError(f"未知触觉力控操作：{action}")

    def run(self) -> None:
        next_state_s = 0.0
        self._emit_state()
        try:
            while not self._stop_event.is_set() or not self._commands.empty():
                now_s = time.monotonic()
                if now_s >= next_state_s:
                    self._emit_state()
                    next_state_s = now_s + 0.05
                try:
                    _, _, action, arguments, request_id = self._commands.get(
                        timeout=0.02
                    )
                except queue.Empty:
                    continue
                try:
                    result = self._execute(action, arguments)
                except Exception as exc:
                    self._emitter.emit(
                        "action_result",
                        request_id=request_id,
                        action=action,
                        ok=False,
                        message=str(exc),
                        result=None,
                    )
                    self._emitter.log("error", f"{action}：{exc}")
                else:
                    self._emitter.emit(
                        "action_result",
                        request_id=request_id,
                        action=action,
                        ok=True,
                        message="操作完成",
                        result=result,
                    )
        finally:
            self._disconnect(restore_direct=False)


class MotorEngine(threading.Thread):
    def __init__(self, config: StudioBackendConfig, emitter: JsonEmitter) -> None:
        super().__init__(name="motor-engine", daemon=True)
        self._config = config
        self._emitter = emitter
        self._commands: queue.PriorityQueue[tuple[int, int, str, dict[str, Any], str | None]] = queue.PriorityQueue()
        self._sequence = 0
        self._stop_event = threading.Event()
        self._abort_action = threading.Event()
        self._orientation_event = threading.Event()
        self._orientation_value = False
        self._device: Any = None
        self._controller: Any = None
        self._active_calibration_path = config.calibration_path
        self._calibration_directory = config.calibration_directory
        if self._calibration_directory is None:
            from dm_gripper.runtime.maintenance import (
                default_mechanical_calibration_directory,
            )

            self._calibration_directory = default_mechanical_calibration_directory()

    def post(
        self,
        name: str,
        arguments: dict[str, Any] | None = None,
        *,
        request_id: str | None = None,
        priority: int = 10,
    ) -> None:
        self._sequence += 1
        self._commands.put((priority, self._sequence, name, arguments or {}, request_id))

    def emergency_stop(self, request_id: str | None = None) -> None:
        self._abort_action.set()
        self._orientation_event.set()
        self.post("emergency", request_id=request_id, priority=0)

    def provide_calibration_orientation(self, limit_b_is_open: bool) -> None:
        self._orientation_value = bool(limit_b_is_open)
        self._orientation_event.set()

    def request_stop(self) -> None:
        self._abort_action.set()
        self._orientation_event.set()
        self._stop_event.set()

    def _require_controller(self) -> Any:
        if self._controller is None:
            raise RuntimeError("夹爪尚未连接")
        return self._controller

    def _connect(self) -> None:
        if self._controller is not None:
            return
        from dm_gripper.runtime.maintenance import (
            DmDevice,
            GripperController,
            MechanismType,
            read_commissioning_mechanism,
        )

        self._emitter.log("info", "正在自动识别 DM USB2CAN / USB2FDCAN")
        device = DmDevice()
        controller = None
        try:
            device.open(
                sn=self._config.adapter_serial,
            )
            for _ in range(5):
                device.enable(self._config.can_id)
                time.sleep(0.005)
            time.sleep(0.2)
            for _ in range(20):
                device.control_mit(
                    self._config.can_id, kp=0, kd=1.0, q=0, dq=0, tau=0
                )
                time.sleep(0.005)
            feedback = device.get_feedback(self._config.master_id)
            if not feedback or feedback["err"] not in (0, 1):
                device.reset()
            for _ in range(3):
                device.disable(self._config.can_id)
                time.sleep(0.005)
            calibrated_mechanism = read_commissioning_mechanism(
                self._active_calibration_path
            )
            controller = GripperController(
                device,
                self._config.can_id,
                self._config.master_id,
                # An uncalibrated controller needs a provisional strategy for
                # connection diagnostics only. The operator must select the
                # real mechanism on the calibration page before motion starts.
                mechanism=calibrated_mechanism or MechanismType.RACK_AND_PINION,
            )
            if (
                self._active_calibration_path is not None
                and self._active_calibration_path.is_file()
            ):
                controller.load_calibration(str(self._active_calibration_path))
            if (
                calibrated_mechanism is not None
                and self._config.friction_path is not None
            ):
                controller.load_friction(str(self._config.friction_path))
            controller.enable()
        except Exception:
            if controller is not None:
                try:
                    controller.disable()
                except Exception:
                    pass
            device.close()
            raise
        self._device = device
        self._controller = controller
        self._emitter.emit(
            "motor_connection",
            connected=True,
            adapter_type=device.adapter_type,
            adapter_serial=device.adapter_serial,
            serial_port=device.serial_port,
            can_profile=(
                "CAN 1M" if device.adapter_type == "usb2can" else "CAN-FD 1M/5M"
            ),
        )
        self._emitter.log(
            "success",
            f"夹爪已通过 {device.adapter_type} 连接，控制循环运行中",
        )

    def _disconnect(self) -> None:
        controller, device = self._controller, self._device
        self._controller = None
        self._device = None
        if controller is not None:
            try:
                controller.disable()
            except Exception as exc:
                self._emitter.log("warning", f"停机时禁用电机失败：{exc}")
        if device is not None:
            device.close()
        self._emitter.emit("motor_connection", connected=False)

    def _commission_motor(self) -> dict[str, Any]:
        if self._controller is not None or self._device is not None:
            raise RuntimeError("初始化新电机前请先断开当前夹爪")

        from dm_gripper.runtime.maintenance import commission_damiao_motor

        def report_progress(phase: str, message: str) -> None:
            self._emitter.emit(
                "motor_commissioning",
                phase=phase,
                message=message,
                running=phase != "complete",
                result=None,
            )

        try:
            result = commission_damiao_motor(
                target_can_id=self._config.can_id,
                target_master_id=self._config.master_id,
                adapter_serial=self._config.adapter_serial,
                progress=report_progress,
            )
        except Exception as exc:
            self._emitter.emit(
                "motor_commissioning",
                phase="failed",
                message=str(exc),
                running=False,
                result=None,
            )
            raise
        payload = result.to_dict()
        self._emitter.emit(
            "motor_commissioning",
            phase="complete",
            message="新电机初始化完成，可连接夹爪并进行机械标定",
            running=False,
            result=payload,
        )
        return payload

    def _resolve_calibration_orientation(self) -> bool:
        self._orientation_event.clear()
        self._emitter.emit("calibration_orientation_requested")
        while not self._orientation_event.wait(0.1):
            if self._abort_action.is_set():
                raise RuntimeError("calibration aborted")
        if self._abort_action.is_set():
            raise RuntimeError("calibration aborted")
        self._emitter.emit("calibration_phase", phase="confirming_closed_limit")
        return self._orientation_value

    @staticmethod
    def _state_snapshot(controller: Any) -> dict[str, Any]:
        state = controller.get_state()
        state.update(
            angle_close=controller._angle_close,
            angle_open=controller._angle_open,
            stroke_mm=controller._stroke_mm,
            parameters={
                key: getattr(controller, key)
                for key in (
                    "kp_track",
                    "kd_track",
                    "kp_hold",
                    "kd_hold",
                    "tau_friction",
                    "move_duration",
                    "tau_safety",
                )
            },
        )
        return state

    def _calibrate(
        self,
        *,
        mechanism: str,
        stroke_mm: float | None,
    ) -> dict[str, Any]:
        controller = self._require_controller()
        from dm_gripper.runtime.maintenance import MechanicalCalibrationArchive

        archive = MechanicalCalibrationArchive(self._calibration_directory)
        record_path, calibration_id, created_at = archive.allocate_path(
            mechanism=mechanism,
            can_id=self._config.can_id,
        )
        self._abort_action.clear()
        self._emitter.emit("calibration_phase", phase="finding_limits")
        try:
            controller.disable()
            controller.select_mechanism_for_calibration(mechanism)
            if self._config.friction_path is not None:
                # Validate the optional model against the page selection
                # before the gripper starts moving toward a hard stop.
                controller.load_friction(str(self._config.friction_path))
            controller.calibrate_auto(
                stroke_mm=stroke_mm,
                abort_requested=self._abort_action.is_set,
                orientation_resolver=self._resolve_calibration_orientation,
            )
            self._emitter.emit("calibration_phase", phase="saving_mapping")
            controller.save_calibration(str(record_path))
            record = archive.activate(
                record_path,
                calibration_id=calibration_id,
                created_at=created_at,
                mechanism=mechanism,
                can_id=self._config.can_id,
                master_id=self._config.master_id,
                adapter_serial=(
                    self._device.adapter_serial
                    if self._device is not None
                    else self._config.adapter_serial
                ),
            )
            self._active_calibration_path = Path(record.path)
            controller.enable()
        except Exception:
            try:
                controller.disable()
            except Exception:
                pass
            raise
        record_payload = record.to_dict()
        self._emitter.emit(
            "calibration_phase",
            phase="complete",
            record=record_payload,
        )
        result = self._state_snapshot(controller)
        result["calibration_record"] = record_payload
        return result

    def calibration_record(self) -> dict[str, Any] | None:
        """Describe the active record without exposing infrastructure to the UI."""

        path = self._active_calibration_path
        if path is None:
            return None
        from dm_gripper.runtime.maintenance import MechanicalCalibrationArchive

        archive = MechanicalCalibrationArchive(self._calibration_directory)
        archived = archive.describe_active()
        if archived is not None and Path(archived.path) == path:
            return archived.to_dict()
        return {
            "calibration_id": None,
            "created_at": None,
            "path": str(path),
            "mechanism": None,
            "can_id": self._config.can_id,
            "master_id": self._config.master_id,
            "adapter_serial": self._config.adapter_serial,
            "legacy": True,
        }

    def _wait_for_position(self, controller: Any, target: float) -> None:
        deadline = time.monotonic() + max(5.0, controller.move_duration * 4.0)
        while time.monotonic() < deadline:
            if self._abort_action.is_set():
                controller.stop()
                raise RuntimeError("动作已中止")
            state = controller.get_state()
            if state["error"] not in (0, 1) or not state["loop_alive"]:
                raise RuntimeError("定位期间电机控制循环异常")
            if (
                state["traj_done"]
                and abs(state["velocity"]) < 0.1
                and abs(state["opening_pct"] - target) <= 1
            ):
                return
            time.sleep(0.01)
        raise RuntimeError(f"移动到 {target:.1f}% 超时")

    def _measure_speed(self) -> dict[str, Any]:
        controller = self._require_controller()
        if not controller._calibrated:
            raise RuntimeError("请先完成夹爪标定")
        self._abort_action.clear()
        angle_travel = controller._angle_open - controller._angle_close
        self._emitter.emit("speed_test_phase", phase="closing")
        controller.move_to_pct(0.0, duration=controller.move_duration)
        self._wait_for_position(controller, 0.0)
        time.sleep(0.2)
        self._emitter.emit("speed_test_phase", phase="opening")
        samples: list[tuple[float, float, float]] = []
        start = time.monotonic()
        controller.move_to_pct(100.0, duration=controller.move_duration)
        deadline = start + max(5.0, controller.move_duration * 4.0)
        while True:
            if self._abort_action.is_set():
                controller.stop()
                raise RuntimeError("速度测试已中止")
            now = time.monotonic()
            state = controller.get_state()
            if state["error"] not in (0, 1) or not state["loop_alive"]:
                controller.stop()
                raise RuntimeError(f"速度测试期间电机异常：{state['error']}")
            samples.append((now - start, state["opening_pct"], state["velocity"]))
            if (
                state["traj_done"]
                and abs(state["velocity"]) < 0.1
                and state["opening_pct"] >= 95
            ):
                break
            if now >= deadline:
                controller.stop()
                raise RuntimeError("速度测试超时")
            time.sleep(0.005)
        result = summarize_opening_speed(samples, angle_travel, controller._stroke_mm)
        self._emitter.emit("speed_test_phase", phase="complete", result=result)
        return result

    def _execute(self, name: str, arguments: dict[str, Any]) -> Any:
        if name == "connect":
            return self._connect()
        if name == "disconnect":
            return self._disconnect()
        if name == "commission_motor":
            return self._commission_motor()
        controller = self._require_controller()
        if name == "emergency":
            controller.stop()
            controller.disable()
            return None
        if name == "enable":
            return controller.enable()
        if name == "disable":
            return controller.disable()
        if name == "stop":
            self._abort_action.set()
            return controller.stop()
        if name == "move_pct":
            return controller.move_to_pct(arguments["value"], arguments.get("duration"))
        if name == "move_mm":
            return controller.move_to_mm(arguments["value"], arguments.get("duration"))
        if name == "move_angle":
            return controller.move_to_angle(arguments["value"], arguments.get("duration"))
        if name == "open":
            return controller.open_gripper(arguments.get("force_limit"))
        if name == "close":
            return controller.close_gripper(arguments.get("force_limit"))
        if name == "torque":
            return controller.set_torque(arguments["value"])
        if name == "force_limited_position":
            return controller.force_limited_move_to_pct(
                arguments["opening"], arguments["force_limit"]
            )
        if name == "calibrate":
            mechanism = arguments.get("mechanism")
            if mechanism not in {"rack_and_pinion", "lead_screw"}:
                raise ValueError("标定前必须选择齿轮齿条或丝杠机构")
            return self._calibrate(
                mechanism=mechanism,
                stroke_mm=arguments.get("stroke_mm"),
            )
        if name == "measure_speed":
            return self._measure_speed()
        if name == "apply_parameters":
            allowed = {
                "kp_track",
                "kd_track",
                "kp_hold",
                "kd_hold",
                "tau_friction",
                "move_duration",
                "tau_safety",
            }
            unknown = set(arguments) - allowed
            if unknown:
                raise ValueError(f"不支持的参数：{', '.join(sorted(unknown))}")
            if any(
                not math.isfinite(float(value)) or float(value) <= 0
                for value in arguments.values()
            ):
                raise ValueError("控制参数必须为正有限数")
            for key, value in arguments.items():
                setattr(controller, key, float(value))
            return {key: getattr(controller, key) for key in arguments}
        raise ValueError(f"未知夹爪操作：{name}")

    def run(self) -> None:
        next_state = 0.0
        try:
            while not self._stop_event.is_set() or not self._commands.empty():
                now = time.monotonic()
                if self._controller is not None and now >= next_state:
                    try:
                        self._emitter.emit(
                            "motor_state", state=self._state_snapshot(self._controller)
                        )
                    except Exception as exc:
                        self._emitter.log("warning", f"读取夹爪状态失败：{exc}")
                    next_state = now + 0.05
                try:
                    _, _, name, arguments, request_id = self._commands.get(timeout=0.02)
                except queue.Empty:
                    continue
                try:
                    result = self._execute(name, arguments)
                except Exception as exc:
                    self._emitter.emit(
                        "action_result",
                        request_id=request_id,
                        action=name,
                        ok=False,
                        message=str(exc),
                        result=None,
                    )
                    self._emitter.log("error", f"{name}：{exc}")
                else:
                    self._emitter.emit(
                        "action_result",
                        request_id=request_id,
                        action=name,
                        ok=True,
                        message="操作完成",
                        result=result,
                    )
        finally:
            self._disconnect()


class StudioServer:
    def __init__(
        self,
        sources: Sequence[Any],
        config: StudioBackendConfig,
        *,
        shared_stream_path: Path | None = None,
    ) -> None:
        self._config = config
        self._emitter = JsonEmitter()
        self._sources = tuple(sources)
        self._tactile_lock = threading.RLock()
        self._tactile = (
            SharedTactileEngine(shared_stream_path, self._emitter)
            if shared_stream_path is not None
            else TactileEngine(self._sources, config, self._emitter)
        )
        self._motor = MotorEngine(config, self._emitter)
        self._stopping = threading.Event()
        self._force = ForceControlEngine(
            self._sources,
            self._emitter,
            self._motor,
            suspend_direct_tactile=self._suspend_direct_tactile,
            restore_direct_tactile=self._restore_direct_tactile,
            tactile_config_path=self._current_tactile_config_path,
        )

    def _current_tactile_engine(self) -> TactileEngine | SharedTactileEngine:
        with self._tactile_lock:
            return self._tactile

    def _current_tactile_config_path(self) -> Path | None:
        engine = self._current_tactile_engine()
        if isinstance(engine, TactileEngine):
            return engine._active_tactile_config_path
        return self._config.tactile_config_path

    def _suspend_direct_tactile(self) -> None:
        engine = self._current_tactile_engine()
        if not isinstance(engine, TactileEngine):
            raise RuntimeError("触觉力控需要 Studio 主动连接两块传感器")
        engine.request_stop()
        engine.join(timeout=6.0)
        if engine.is_alive():
            raise RuntimeError("等待触觉采集释放传感器超时")

    def _restore_direct_tactile(self) -> None:
        if self._stopping.is_set():
            return
        config = replace(
            self._config,
            tactile_config_path=self._current_tactile_config_path(),
            record_directory=None,
        )
        engine = TactileEngine(self._sources, config, self._emitter)
        with self._tactile_lock:
            self._tactile = engine
        engine.start()

    def _reject_action(
        self,
        action: str,
        request_id: str | None,
        message: str,
    ) -> None:
        self._emitter.emit(
            "action_result",
            request_id=request_id,
            action=action,
            ok=False,
            message=message,
            result=None,
        )

    def dispatch(self, command: dict[str, Any]) -> None:
        action = str(command.get("action", ""))
        arguments = command.get("arguments") or {}
        request_id = command.get("request_id")
        if not isinstance(arguments, dict):
            raise ValueError("arguments must be an object")
        if action == "shutdown":
            self._stopping.set()
            return
        if action in ForceControlEngine.ACTIONS:
            self._force.post(action, arguments, request_id=request_id)
            return
        if action == "pause_tactile":
            paused = bool(arguments.get("paused", True))
            if not self._force.set_paused(paused):
                self._current_tactile_engine().set_paused(paused)
            return
        if action == "set_visual_mode":
            if not self._force.set_visual_mode(arguments.get("mode")):
                self._current_tactile_engine().set_visual_mode(arguments.get("mode"))
            return
        if action == "record_start":
            if self._force.owns_tactile:
                self._reject_action(
                    action,
                    request_id,
                    "恒力控制期间不能切换原始帧记录；先断开触觉力控",
                )
                return
            raw_directory = arguments.get("directory")
            directory = (
                Path(raw_directory).expanduser()
                if raw_directory
                else Path("diag_data/tactile_recordings")
                / f"{time.strftime('%Y%m%d-%H%M%S')}-{time.time_ns() % 1_000_000_000:09d}"
            )
            self._current_tactile_engine().start_recording(directory)
            return
        if action == "record_stop":
            self._current_tactile_engine().stop_recording()
            return
        if action in {"calibrate_tactile", "capture_tactile_calibration"}:
            tactile = self._current_tactile_engine()
            if self._force.owns_tactile or not isinstance(tactile, TactileEngine):
                raise RuntimeError("触觉标定需要 Studio 主动连接两块 Xense 设备")
            tactile.post_calibration(action, arguments, request_id)
            return
        if action == "abort_tactile_calibration":
            tactile = self._current_tactile_engine()
            if isinstance(tactile, TactileEngine):
                tactile.abort_calibration()
            return
        if action == "calibration_orientation":
            self._motor.provide_calibration_orientation(
                bool(arguments.get("limit_b_is_open"))
            )
            return
        if action == "emergency":
            self._force.emergency_stop()
            self._motor.emergency_stop(request_id)
            return
        if self._force.motor_control_locked:
            self._reject_action(
                action,
                request_id,
                "触觉恒力控制正在写入电机；请先停止或释放力控",
            )
            return
        if action == "stop":
            self._motor._abort_action.set()
        self._motor.post(action, arguments, request_id=request_id)

    def run(self) -> int:
        motor_runtime = _motor_runtime_info()
        self._motor.start()
        self._current_tactile_engine().start()
        self._force.start()
        tactile = self._current_tactile_engine()
        self._emitter.emit(
            "backend_ready",
            protocol=1,
            config={
                "can_id": self._config.can_id,
                "master_id": self._config.master_id,
                "adapter_serial": self._config.adapter_serial,
                "calibration_path": (
                    None
                    if self._motor._active_calibration_path is None
                    else str(self._motor._active_calibration_path)
                ),
                "calibration_directory": str(self._motor._calibration_directory),
                "calibration_record": self._motor.calibration_record(),
                "tactile_config_path": (
                    str(tactile._active_tactile_config_path)
                    if isinstance(tactile, TactileEngine)
                    and tactile._active_tactile_config_path is not None
                    else None
                    if self._config.tactile_config_path is None
                    else str(self._config.tactile_config_path)
                ),
                "tactile_calibration_directory": (
                    str(tactile._tactile_calibration_directory)
                    if isinstance(tactile, TactileEngine)
                    else None
                    if self._config.tactile_calibration_directory is None
                    else str(self._config.tactile_calibration_directory)
                ),
                "tactile_calibration_record": (
                    tactile.tactile_calibration_record()
                    if isinstance(tactile, TactileEngine)
                    else _describe_tactile_config_record(
                        self._config.tactile_config_path,
                        self._config.tactile_calibration_directory,
                    )
                ),
                "friction_path": (
                    None
                    if self._config.friction_path is None
                    else str(self._config.friction_path)
                ),
                "tactile_source": (
                    "shared" if isinstance(tactile, SharedTactileEngine) else "direct"
                ),
                "force_control": self._force.capability(),
                "motor_runtime": motor_runtime,
            },
        )
        if not motor_runtime["available"]:
            self._emitter.log(
                "error",
                "DM 电机运行环境不可用：" + str(motor_runtime["error"]),
            )
        try:
            for raw_line in sys.stdin:
                if self._stopping.is_set():
                    break
                try:
                    command = json.loads(raw_line)
                    if not isinstance(command, dict):
                        raise ValueError("command must be an object")
                    self.dispatch(command)
                except Exception as exc:
                    self._emitter.emit(
                        "action_result",
                        request_id=None,
                        action="invalid_command",
                        ok=False,
                        message=str(exc),
                        result=None,
                    )
                if self._stopping.is_set():
                    break
        finally:
            self._stopping.set()
            self._force.request_stop()
            self._force.join(timeout=6.0)
            tactile = self._current_tactile_engine()
            tactile.request_stop()
            self._motor.request_stop()
            tactile.join(timeout=3.0)
            self._motor.join(timeout=3.0)
            self._emitter.emit("backend_stopped")
        return 0


def run_server(sources: Sequence[Any], config: StudioBackendConfig) -> int:
    return StudioServer(sources, config).run()


def run_observer_server(stream_path: Path, config: StudioBackendConfig) -> int:
    return StudioServer((), config, shared_stream_path=stream_path).run()
