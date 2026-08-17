"""OpenCV rendering helpers for tactile samples.

The functions in this module are intentionally independent of live hardware so
the dashboard can be tested with Studio simulation and recorded samples.
"""

from __future__ import annotations

import time
from collections import deque
from collections.abc import Mapping, Sequence

import cv2
import numpy as np

from dm_gripper.core.tactile_models import TactileOutput, TactileSample


_BACKGROUND = (20, 23, 28)
_PANEL = (29, 34, 41)
_BORDER = (62, 70, 82)
_TEXT = (231, 235, 239)
_MUTED = (160, 169, 180)
_ACCENT = (96, 211, 148)
_WARNING = (80, 190, 255)
_CURVE_COLORS = ((255, 190, 80), (100, 220, 130), (90, 110, 255))


class FrameRateMeter:
    """Rolling FPS measurement based on host monotonic time."""

    def __init__(self, window: int = 60) -> None:
        if window < 2:
            raise ValueError("window must be at least 2")
        self._timestamps: deque[int] = deque(maxlen=window)

    def update(self, timestamp_ns: int | None = None) -> float:
        self._timestamps.append(timestamp_ns or time.monotonic_ns())
        return self.fps

    @property
    def fps(self) -> float:
        if len(self._timestamps) < 2:
            return 0.0
        elapsed_s = (self._timestamps[-1] - self._timestamps[0]) / 1_000_000_000.0
        return 0.0 if elapsed_s <= 0 else (len(self._timestamps) - 1) / elapsed_s


class ResultantHistory:
    """Bounded history for six raw resultant-force channels."""

    def __init__(self, duration_s: float = 10.0, max_samples: int = 1200) -> None:
        if duration_s <= 0:
            raise ValueError("duration_s must be positive")
        if max_samples < 2:
            raise ValueError("max_samples must be at least 2")
        self.duration_s = float(duration_s)
        self._points: deque[tuple[float, np.ndarray]] = deque(maxlen=max_samples)

    def update(self, sample: TactileSample) -> bool:
        resultant = sample.force_resultant
        if resultant is None or resultant.size < 6:
            return False
        values = np.asarray(resultant, dtype=np.float64).reshape(-1)[:6]
        if not np.isfinite(values).all():
            return False
        timestamp_s = (
            sample.sensor_timestamp_s
            if sample.sensor_timestamp_s is not None
            else sample.host_timestamp_ns / 1_000_000_000.0
        )
        if self._points and timestamp_s < self._points[-1][0]:
            self._points.clear()
        self._points.append((float(timestamp_s), values.copy()))
        cutoff = timestamp_s - self.duration_s
        while self._points and self._points[0][0] < cutoff:
            self._points.popleft()
        return True

    def clear(self) -> None:
        self._points.clear()

    @property
    def sample_count(self) -> int:
        return len(self._points)

    def arrays(self) -> tuple[np.ndarray, np.ndarray]:
        """Return seconds relative to newest point and an N x 6 value array."""

        if not self._points:
            return np.empty(0, dtype=np.float64), np.empty((0, 6), dtype=np.float64)
        timestamps = np.asarray([point[0] for point in self._points], dtype=np.float64)
        values = np.stack([point[1] for point in self._points])
        return timestamps - timestamps[-1], values


def _put_text(
    image: np.ndarray,
    text: str,
    origin: tuple[int, int],
    *,
    color: tuple[int, int, int] = _TEXT,
    scale: float = 0.48,
    thickness: int = 1,
) -> None:
    cv2.putText(
        image,
        text,
        origin,
        cv2.FONT_HERSHEY_SIMPLEX,
        scale,
        color,
        thickness,
        cv2.LINE_AA,
    )


def _normalize_scalar(data: np.ndarray, *, symmetric: bool = False) -> np.ndarray:
    values = np.asarray(data, dtype=np.float32)
    finite = values[np.isfinite(values)]
    if finite.size == 0:
        return np.zeros(values.shape, dtype=np.uint8)
    if symmetric:
        bound = float(np.percentile(np.abs(finite), 98))
        if bound <= np.finfo(np.float32).eps:
            return np.full(values.shape, 127, dtype=np.uint8)
        normalized = (np.clip(values, -bound, bound) + bound) * (255.0 / (2.0 * bound))
    else:
        lower, upper = (float(item) for item in np.percentile(finite, (2, 98)))
        if upper - lower <= np.finfo(np.float32).eps:
            return np.zeros(values.shape, dtype=np.uint8)
        normalized = (np.clip(values, lower, upper) - lower) * (255.0 / (upper - lower))
    return normalized.astype(np.uint8)


def _as_bgr(image: np.ndarray | None) -> np.ndarray | None:
    if image is None:
        return None
    array = np.asarray(image)
    if array.ndim == 2:
        return cv2.cvtColor(_normalize_scalar(array), cv2.COLOR_GRAY2BGR)
    if array.ndim != 3:
        return None
    if array.shape[2] == 1:
        return cv2.cvtColor(_normalize_scalar(array[..., 0]), cv2.COLOR_GRAY2BGR)
    if array.shape[2] == 4:
        return cv2.cvtColor(array.astype(np.uint8), cv2.COLOR_BGRA2BGR)
    if array.shape[2] == 3:
        if array.dtype == np.uint8:
            return np.array(array, copy=True)
        channels = [_normalize_scalar(array[..., index]) for index in range(3)]
        return np.stack(channels, axis=-1)
    return None


def _fit_image(image: np.ndarray, width: int, height: int) -> np.ndarray:
    canvas = np.full((height, width, 3), _PANEL, dtype=np.uint8)
    if image.size == 0:
        return canvas
    scale = min(width / image.shape[1], height / image.shape[0])
    resized_width = max(1, int(round(image.shape[1] * scale)))
    resized_height = max(1, int(round(image.shape[0] * scale)))
    interpolation = cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR
    resized = cv2.resize(image, (resized_width, resized_height), interpolation=interpolation)
    x = (width - resized_width) // 2
    y = (height - resized_height) // 2
    canvas[y : y + resized_height, x : x + resized_width] = resized
    return canvas


def _placeholder(width: int, height: int, message: str) -> np.ndarray:
    image = np.full((height, width, 3), _PANEL, dtype=np.uint8)
    text_size = cv2.getTextSize(message, cv2.FONT_HERSHEY_SIMPLEX, 0.48, 1)[0]
    _put_text(
        image,
        message,
        ((width - text_size[0]) // 2, (height + text_size[1]) // 2),
        color=_MUTED,
    )
    return image


def _panel(image: np.ndarray | None, width: int, height: int, title: str) -> np.ndarray:
    panel = np.full((height, width, 3), _PANEL, dtype=np.uint8)
    cv2.rectangle(panel, (0, 0), (width - 1, height - 1), _BORDER, 1)
    _put_text(panel, title, (12, 21), color=_MUTED, scale=0.46)
    content_width = max(1, width - 2)
    content_height = max(1, height - 30)
    content = (
        _placeholder(content_width, content_height, "output not requested")
        if image is None
        else _fit_image(image, content_width, content_height)
    )
    panel[29 : 29 + content_height, 1 : 1 + content_width] = content
    return panel


def _depth_image(sample: TactileSample) -> np.ndarray | None:
    if sample.depth is None:
        return None
    normalized = _normalize_scalar(sample.depth)
    return cv2.applyColorMap(normalized, cv2.COLORMAP_TURBO)


def _force_image(sample: TactileSample) -> np.ndarray | None:
    value = sample.get(TactileOutput.FORCE)
    if not isinstance(value, np.ndarray) or value.ndim != 3 or value.shape[-1] < 3:
        return None
    normal_force = value[..., 2]
    normalized = _normalize_scalar(normal_force, symmetric=True)
    return cv2.applyColorMap(normalized, cv2.COLORMAP_TURBO)


def _vector_image(sample: TactileSample) -> np.ndarray | None:
    base = _as_bgr(sample.rectify)
    marker = sample.get(TactileOutput.MARKER_2D)
    force = sample.get(TactileOutput.FORCE)
    if base is None:
        if not isinstance(marker, np.ndarray) and not isinstance(force, np.ndarray):
            return None
        base = np.full((400, 700, 3), _PANEL, dtype=np.uint8)

    height, width = base.shape[:2]
    if isinstance(marker, np.ndarray) and marker.ndim >= 2 and marker.shape[-1] == 2:
        coordinates = marker.reshape(-1, 2).astype(np.float32)
        coordinates = coordinates[np.isfinite(coordinates).all(axis=1)]
        if coordinates.size:
            spread = np.ptp(coordinates, axis=0)
            looks_absolute = (
                coordinates[:, 0].min() >= -1
                and coordinates[:, 1].min() >= -1
                and coordinates[:, 0].max() <= width * 1.5
                and coordinates[:, 1].max() <= height * 1.5
                and spread[0] > width * 0.15
                and spread[1] > height * 0.15
            )
            if looks_absolute:
                for x, y in coordinates:
                    cv2.circle(base, (int(round(x)), int(round(y))), 2, (0, 225, 255), -1)

    if isinstance(force, np.ndarray) and force.ndim == 3 and force.shape[-1] >= 2:
        rows, columns = force.shape[:2]
        stride = max(1, int(np.ceil(max(rows, columns) / 20)))
        vectors = force[::stride, ::stride, :2].astype(np.float32)
        magnitude = np.linalg.norm(vectors, axis=-1)
        finite_magnitude = magnitude[np.isfinite(magnitude)]
        scale_bound = float(np.percentile(finite_magnitude, 95)) if finite_magnitude.size else 0.0
        if scale_bound > np.finfo(np.float32).eps:
            arrow_bound = max(6.0, min(width / max(columns, 1), height / max(rows, 1)) * 0.8)
            for row in range(0, rows, stride):
                for column in range(0, columns, stride):
                    vector = force[row, column, :2]
                    if not np.isfinite(vector).all():
                        continue
                    origin = (
                        int(round((column + 0.5) * width / columns)),
                        int(round((row + 0.5) * height / rows)),
                    )
                    delta = np.clip(vector / scale_bound, -1.0, 1.0) * arrow_bound
                    target = (int(round(origin[0] + delta[0])), int(round(origin[1] + delta[1])))
                    cv2.arrowedLine(base, origin, target, (255, 220, 80), 1, cv2.LINE_AA, tipLength=0.3)
    return base


def _format_timestamp(timestamp_s: float | None) -> str:
    return "n/a" if timestamp_s is None else f"{timestamp_s:.6f} s"


def _format_raw_value(value: float) -> str:
    absolute = abs(float(value))
    return f"{value:+.2e}" if 0 < absolute < 0.001 else f"{value:+.3f}"


def _plot_channels(
    canvas: np.ndarray,
    history: ResultantHistory | None,
    *,
    origin: tuple[int, int],
    size: tuple[int, int],
    channel_offset: int,
    prefix: str,
) -> None:
    x0, y0 = origin
    width, height = size
    cv2.rectangle(canvas, (x0, y0), (x0 + width - 1, y0 + height - 1), _BORDER, 1)
    _put_text(canvas, f"{prefix} resultant (raw)", (x0 + 9, y0 + 18), color=_MUTED, scale=0.42)

    plot_left = x0 + 42
    plot_right = x0 + width - 8
    plot_top = y0 + 54
    plot_bottom = y0 + height - 23
    plot_width = max(1, plot_right - plot_left)
    plot_height = max(1, plot_bottom - plot_top)

    relative_time, values = (
        history.arrays()
        if history is not None
        else (np.empty(0, dtype=np.float64), np.empty((0, 6), dtype=np.float64))
    )
    if values.size:
        selected = values[:, channel_offset : channel_offset + 3]
        finite = selected[np.isfinite(selected)]
        bound = float(np.percentile(np.abs(finite), 98)) if finite.size else 0.0
        bound = max(bound * 1.1, 1e-6)
    else:
        selected = np.empty((0, 3), dtype=np.float64)
        bound = 1.0

    zero_y = int(round(plot_top + plot_height / 2))
    cv2.line(canvas, (plot_left, zero_y), (plot_right, zero_y), (75, 82, 92), 1, cv2.LINE_AA)
    cv2.line(canvas, (plot_left, plot_top), (plot_left, plot_bottom), _BORDER, 1)
    _put_text(canvas, f"+{bound:.2g}", (x0 + 3, plot_top + 5), color=_MUTED, scale=0.31)
    _put_text(canvas, "0", (x0 + 23, zero_y + 4), color=_MUTED, scale=0.31)
    _put_text(canvas, f"-{bound:.2g}", (x0 + 3, plot_bottom + 4), color=_MUTED, scale=0.31)

    duration_s = history.duration_s if history is not None else 10.0
    _put_text(canvas, f"-{duration_s:g}s", (plot_left, y0 + height - 6), color=_MUTED, scale=0.31)
    _put_text(canvas, "now", (plot_right - 24, y0 + height - 6), color=_MUTED, scale=0.31)

    latest = selected[-1] if selected.size else None
    legend_width = max(1, (width - 18) // 3)
    for index, color in enumerate(_CURVE_COLORS):
        label = f"{prefix}{index}"
        if latest is not None:
            label += " " + _format_raw_value(latest[index])
        _put_text(
            canvas,
            label,
            (x0 + 9 + index * legend_width, y0 + 38),
            color=color,
            scale=0.31,
        )

    if selected.shape[0] < 2:
        message = "waiting for ForceResultant" if not selected.size else "collecting history..."
        _put_text(
            canvas,
            message,
            (plot_left + max(4, (plot_width - len(message) * 7) // 2), zero_y - 8),
            color=_MUTED,
            scale=0.4,
        )
        return

    time_x = np.clip((relative_time + duration_s) / duration_s, 0.0, 1.0)
    x_coordinates = plot_left + np.rint(time_x * plot_width).astype(np.int32)
    for channel, color in enumerate(_CURVE_COLORS):
        normalized = np.clip(selected[:, channel] / bound, -1.0, 1.0)
        y_coordinates = zero_y - np.rint(normalized * plot_height / 2).astype(np.int32)
        points = np.column_stack((x_coordinates, y_coordinates)).reshape(-1, 1, 2)
        cv2.polylines(canvas, [points], False, color, 1, cv2.LINE_AA)


def _history_panel(
    history: ResultantHistory | None,
    width: int,
    height: int,
) -> np.ndarray:
    panel = np.full((height, width, 3), _PANEL, dtype=np.uint8)
    cv2.rectangle(panel, (0, 0), (width - 1, height - 1), _BORDER, 1)
    gap = 8
    margin = 7
    subplot_width = (width - 2 * margin - gap) // 2
    _plot_channels(
        panel,
        history,
        origin=(margin, 6),
        size=(subplot_width, height - 12),
        channel_offset=0,
        prefix="F",
    )
    _plot_channels(
        panel,
        history,
        origin=(margin + subplot_width + gap, 6),
        size=(subplot_width, height - 12),
        channel_offset=3,
        prefix="M",
    )
    return panel


def _render_tile(
    sample: TactileSample,
    fps: float,
    *,
    width: int,
    height: int,
    inferred: bool,
    resultant_history: ResultantHistory | None,
) -> np.ndarray:
    tile = np.full((height, width, 3), _BACKGROUND, dtype=np.uint8)
    cv2.rectangle(tile, (0, 0), (width - 1, height - 1), _BORDER, 1)
    cv2.circle(tile, (20, 25), 6, _ACCENT, -1)
    _put_text(tile, sample.sensor_id, (36, 31), scale=0.64, thickness=2)
    _put_text(tile, f"LIVE  {fps:5.1f} FPS", (width - 145, 30), color=_ACCENT, scale=0.48)

    content_top = 48
    footer_height = 134
    history_height = 220
    content_height = height - content_top - footer_height - history_height - 8
    gap = 8
    margin = 12
    content_width = width - 2 * margin

    if inferred:
        panel_width = (content_width - gap) // 2
        panel_height = (content_height - gap) // 2
        panels = (
            (_as_bgr(sample.rectify), "Rectified tactile image"),
            (_depth_image(sample), "Depth (auto-scaled)"),
            (_force_image(sample), "Normal force field (auto-scaled)"),
            (_vector_image(sample), "Markers / tangential vectors"),
        )
        for index, (image, title) in enumerate(panels):
            row, column = divmod(index, 2)
            x = margin + column * (panel_width + gap)
            y = content_top + row * (panel_height + gap)
            rendered = _panel(image, panel_width, panel_height, title)
            tile[y : y + panel_height, x : x + panel_width] = rendered
    else:
        rendered = _panel(
            _as_bgr(sample.rectify),
            content_width,
            content_height,
            "Rectified tactile image",
        )
        tile[content_top : content_top + content_height, margin : margin + content_width] = rendered

    history_top = content_top + content_height + 8
    history_panel = _history_panel(resultant_history, content_width, history_height)
    tile[history_top : history_top + history_height, margin : margin + content_width] = history_panel

    footer_y = height - footer_height + 20
    age_ms = sample.age_ms
    _put_text(
        tile,
        f"Frame {sample.frame_seq}    Sensor time {_format_timestamp(sample.sensor_timestamp_s)}",
        (margin, footer_y),
    )
    _put_text(
        tile,
        f"Host age {age_ms:.1f} ms    Inference {sample.inference_backend.value}",
        (margin, footer_y + 23),
        color=_MUTED,
    )
    output_names = ", ".join(output.value for output in sorted(sample.valid_outputs, key=lambda item: item.value))
    if len(output_names) > 74:
        output_names = output_names[:71] + "..."
    _put_text(tile, f"Outputs: {output_names}", (margin, footer_y + 46), color=_MUTED, scale=0.43)

    resultant = sample.force_resultant
    if resultant is not None and resultant.size >= 6:
        values = np.asarray(resultant).reshape(-1)
        _put_text(
            tile,
            "Resultant raw: " + " ".join(_format_raw_value(value) for value in values[:6]),
            (margin, footer_y + 69),
            color=_WARNING,
            scale=0.43,
        )
    else:
        _put_text(tile, "Resultant raw: not requested", (margin, footer_y + 69), color=_MUTED, scale=0.43)

        _put_text(
            tile,
        "Q/Esc quit   Space pause   S screenshot   F fullscreen   C clear curves",
        (margin, height - 15),
        color=_MUTED,
        scale=0.42,
    )
    return tile


def render_dashboard(
    samples: Sequence[TactileSample],
    *,
    fps_by_sensor: Mapping[str, float] | None = None,
    histories_by_sensor: Mapping[str, ResultantHistory] | None = None,
    tile_size: tuple[int, int] = (680, 940),
) -> np.ndarray:
    """Render one or two samples into a display-ready BGR dashboard."""

    if not 1 <= len(samples) <= 2:
        raise ValueError("dashboard requires one or two tactile samples")
    width, height = tile_size
    if width < 620 or height < 760:
        raise ValueError("tile_size must be at least 620x760")
    rates = fps_by_sensor or {}
    histories = histories_by_sensor or {}
    tiles = [
        _render_tile(
            sample,
            float(rates.get(sample.sensor_id, 0.0)),
            width=width,
            height=height,
            resultant_history=histories.get(sample.sensor_id),
            inferred=bool(sample.valid_outputs.intersection({
                TactileOutput.DEPTH,
                TactileOutput.MARKER_2D,
                TactileOutput.FORCE,
            })),
        )
        for sample in samples
    ]
    return tiles[0] if len(tiles) == 1 else np.concatenate(tiles, axis=1)
