"""JSON-lines hardware engine for the Tauri tactile studio.

The process deliberately has no GUI dependency. Tactile acquisition and motor
commands run in their own threads, while stdin/stdout form a small transport
boundary that can also be exercised without a WebView.
"""

from __future__ import annotations

import base64
import json
import math
import queue
import socket
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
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
    calibration_path: Path
    friction_path: Path | None = None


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

    def request_stop(self) -> None:
        self._stop_event.set()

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

        self._emitter.log("info", "正在打开 CAN-FD 1M / 5M")
        device = DmDevice()
        controller = None
        try:
            device.open(
                nom_baud_hz=1_000_000,
                dat_baud_hz=5_000_000,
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
                self._config.calibration_path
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
            if self._config.calibration_path.is_file():
                controller.load_calibration(str(self._config.calibration_path))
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
        self._emitter.emit("motor_connection", connected=True)
        self._emitter.log("success", "夹爪已连接，控制循环运行中")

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
            controller.save_calibration(str(self._config.calibration_path))
            controller.enable()
        except Exception:
            try:
                controller.disable()
            except Exception:
                pass
            raise
        self._emitter.emit("calibration_phase", phase="complete")
        return self._state_snapshot(controller)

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
        self._tactile = (
            SharedTactileEngine(shared_stream_path, self._emitter)
            if shared_stream_path is not None
            else TactileEngine(sources, config, self._emitter)
        )
        self._motor = MotorEngine(config, self._emitter)
        self._stopping = threading.Event()

    def dispatch(self, command: dict[str, Any]) -> None:
        action = str(command.get("action", ""))
        arguments = command.get("arguments") or {}
        request_id = command.get("request_id")
        if not isinstance(arguments, dict):
            raise ValueError("arguments must be an object")
        if action == "shutdown":
            self._stopping.set()
            return
        if action == "pause_tactile":
            self._tactile.set_paused(bool(arguments.get("paused", True)))
            return
        if action == "set_visual_mode":
            self._tactile.set_visual_mode(arguments.get("mode"))
            return
        if action == "record_start":
            raw_directory = arguments.get("directory")
            directory = (
                Path(raw_directory).expanduser()
                if raw_directory
                else Path("diag_data/tactile_recordings")
                / f"{time.strftime('%Y%m%d-%H%M%S')}-{time.time_ns() % 1_000_000_000:09d}"
            )
            self._tactile.start_recording(directory)
            return
        if action == "record_stop":
            self._tactile.stop_recording()
            return
        if action == "calibration_orientation":
            self._motor.provide_calibration_orientation(
                bool(arguments.get("limit_b_is_open"))
            )
            return
        if action == "emergency":
            self._motor.emergency_stop(request_id)
            return
        if action == "stop":
            self._motor._abort_action.set()
        self._motor.post(action, arguments, request_id=request_id)

    def run(self) -> int:
        motor_runtime = _motor_runtime_info()
        self._motor.start()
        self._tactile.start()
        self._emitter.emit(
            "backend_ready",
            protocol=1,
            config={
                "can_id": self._config.can_id,
                "master_id": self._config.master_id,
                "adapter_serial": self._config.adapter_serial,
                "calibration_path": str(self._config.calibration_path),
                "friction_path": (
                    None
                    if self._config.friction_path is None
                    else str(self._config.friction_path)
                ),
                "tactile_source": (
                    "shared" if isinstance(self._tactile, SharedTactileEngine) else "direct"
                ),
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
            self._tactile.request_stop()
            self._motor.request_stop()
            self._tactile.join(timeout=3.0)
            self._motor.join(timeout=3.0)
            self._emitter.emit("backend_stopped")
        return 0


def run_server(sources: Sequence[Any], config: StudioBackendConfig) -> int:
    return StudioServer(sources, config).run()


def run_observer_server(stream_path: Path, config: StudioBackendConfig) -> int:
    return StudioServer((), config, shared_stream_path=stream_path).run()
