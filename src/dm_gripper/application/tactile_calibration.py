"""Dual-sensor tactile calibration calculations and synchronized capture."""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import asdict
from typing import Any

import numpy as np

from dm_gripper.core.control_models import (
    DirectForceControllerConfig,
    TactileRuntimeConfig,
)

from .synchronization import SynchronizedTactileReader


CalibrationProgress = Callable[[int, int], None]
AbortRequested = Callable[[], bool]


def capture_calibration_samples(
    reader: SynchronizedTactileReader,
    samples: int,
    *,
    progress: CalibrationProgress | None = None,
    abort_requested: AbortRequested | None = None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Capture synchronized force vectors and compact depth statistics."""

    if samples < 30:
        raise ValueError("calibration requires at least 30 synchronized samples")
    left_force: list[np.ndarray] = []
    right_force: list[np.ndarray] = []
    left_depth: list[tuple[float, float, float]] = []
    right_depth: list[tuple[float, float, float]] = []
    for index in range(samples):
        if abort_requested is not None and abort_requested():
            raise RuntimeError("触觉标定已中止")
        pair = reader.read_pair(timeout_s=1.0)
        left_resultant = np.asarray(pair.left.force_resultant, dtype=np.float64)
        right_resultant = np.asarray(pair.right.force_resultant, dtype=np.float64)
        if left_resultant.size < 3 or right_resultant.size < 3:
            raise RuntimeError("ForceResultant 输出少于三个力分量")
        left_force.append(left_resultant.reshape(-1)[:3])
        right_force.append(right_resultant.reshape(-1)[:3])
        for sample, summaries in (
            (pair.left, left_depth),
            (pair.right, right_depth),
        ):
            depth = np.asarray(sample.depth, dtype=np.float64)
            finite = depth[np.isfinite(depth)]
            if finite.size == 0:
                raise RuntimeError(f"{sample.sensor_id}: 深度输出没有有效数据")
            summaries.append(
                (
                    float(np.median(finite)),
                    float(np.percentile(finite, 2)),
                    float(np.percentile(finite, 98)),
                )
            )
        if progress is not None and ((index + 1) % 10 == 0 or index + 1 == samples):
            progress(index + 1, samples)
    return (
        np.asarray(left_force, dtype=np.float64),
        np.asarray(right_force, dtype=np.float64),
        np.asarray(left_depth, dtype=np.float64),
        np.asarray(right_depth, dtype=np.float64),
    )


def calibrate_sensor_response(
    serial: str,
    unloaded_force: np.ndarray,
    loaded_force: np.ndarray,
    unloaded_depth: np.ndarray,
    loaded_depth: np.ndarray,
    known_force_n: float | None = None,
) -> dict[str, Any]:
    """Identify one sensor's compression axis and preserve its factory scale."""

    unloaded_force = _force_matrix(serial, unloaded_force, "空载")
    loaded_force = _force_matrix(serial, loaded_force, "按压")
    unloaded_depth = _depth_summary(serial, unloaded_depth, "空载")
    loaded_depth = _depth_summary(serial, loaded_depth, "按压")
    if known_force_n is not None and (
        not math.isfinite(known_force_n) or known_force_n <= 0
    ):
        raise ValueError("known_force_n must be positive and finite")

    bias = np.mean(unloaded_force, axis=0)
    loaded_mean = np.mean(loaded_force, axis=0)
    delta = loaded_mean - bias
    noise = np.std(unloaded_force, axis=0, ddof=1)
    normal_axis = int(np.argmax(np.abs(delta)))
    response = float(delta[normal_axis])
    minimum_response = max(1e-6, 8.0 * float(noise[normal_axis]))
    if abs(response) <= minimum_response:
        raise RuntimeError(
            f"{serial}: 按压响应不足，变化={response:+.6f} N，"
            f"最低要求={minimum_response:.6f} N；请垂直按压触觉面中心并保持稳定"
        )

    magnitude_scale = (
        1.0 if known_force_n is None else known_force_n / abs(response)
    )
    scale = np.full(3, magnitude_scale, dtype=np.float64)
    scale[normal_axis] = math.copysign(magnitude_scale, response)
    positive_depth_response = float(
        np.mean(loaded_depth[:, 2]) - np.mean(unloaded_depth[:, 2])
    )
    negative_depth_response = float(
        np.mean(unloaded_depth[:, 1]) - np.mean(loaded_depth[:, 1])
    )
    depth_sign = 1.0 if positive_depth_response >= negative_depth_response else -1.0
    depth_column = 2 if depth_sign > 0 else 1
    depth_zero = float(np.mean(unloaded_depth[:, depth_column]))
    snr = abs(response) / max(float(noise[normal_axis]), 1e-12)
    result: dict[str, Any] = {
        "serial_number": serial,
        "validated": True,
        "normal_axis": normal_axis,
        "force_bias_raw": bias.tolist(),
        "force_noise_std_raw": noise.tolist(),
        "force_scale_n_per_raw": scale.tolist(),
        "normal_force_absolute": False,
        "depth_zero_raw": depth_zero,
        "depth_sign": depth_sign,
        "depth_scale_mm_per_raw": 1.0,
        "response_delta_raw": delta.tolist(),
        "response_snr": snr,
        "calibration_method": (
            "xense_no_contact_and_response_test"
            if known_force_n is None
            else "xense_no_contact_and_known_load"
        ),
    }
    if known_force_n is not None:
        result["reference_force_n"] = known_force_n
    return result


def factory_sensor_calibration(
    serial: str,
    unloaded_force: np.ndarray,
    unloaded_depth: np.ndarray,
) -> dict[str, Any]:
    """Use the serial-bound Xense force scale with a measured empty baseline."""

    force = _force_matrix(serial, unloaded_force, "空载")
    depth = _depth_summary(serial, unloaded_depth, "空载")
    bias = np.mean(force, axis=0)
    noise = np.std(force, axis=0, ddof=1)
    return {
        "serial_number": serial,
        "validated": True,
        "normal_axis": 2,
        "force_bias_raw": bias.tolist(),
        "force_noise_std_raw": noise.tolist(),
        "force_scale_n_per_raw": [1.0, 1.0, 1.0],
        "normal_force_absolute": True,
        "depth_zero_raw": float(np.mean(depth[:, 2])),
        "depth_sign": 1.0,
        "depth_scale_mm_per_raw": 1.0,
        "calibration_method": "xense_no_contact_factory_force",
    }


def release_diagnostics(
    unloaded_force: np.ndarray,
    released_force: np.ndarray,
) -> dict[str, Any]:
    """Describe post-press return without inventing a hard calibration gate."""

    unloaded = np.asarray(unloaded_force, dtype=np.float64)
    released = np.asarray(released_force, dtype=np.float64)
    if unloaded.ndim != 2 or released.ndim != 2:
        raise ValueError("release diagnostics require force matrices")
    baseline = np.mean(unloaded, axis=0)
    delta = np.mean(released, axis=0) - baseline
    noise = np.std(unloaded, axis=0, ddof=1)
    magnitude = float(np.linalg.norm(delta))
    warning_limit = max(0.15, 10.0 * float(np.linalg.norm(noise)))
    return {
        "mean_delta_raw": delta.tolist(),
        "magnitude_n": magnitude,
        "warning_limit_n": warning_limit,
        "returned_to_baseline": magnitude <= warning_limit,
    }


def build_tactile_control_config(
    left: dict[str, Any],
    right: dict[str, Any],
    *,
    runtime: TactileRuntimeConfig | None = None,
    direct_force: DirectForceControllerConfig | None = None,
) -> dict[str, Any]:
    """Build one complete configuration directly consumable by force control."""

    return {
        "schema_version": 1,
        "left": dict(left),
        "right": dict(right),
        "runtime": asdict(runtime or TactileRuntimeConfig()),
        "direct_force": asdict(direct_force or DirectForceControllerConfig()),
    }


def _force_matrix(serial: str, values: np.ndarray, stage: str) -> np.ndarray:
    matrix = np.asarray(values, dtype=np.float64)
    if matrix.ndim != 2 or matrix.shape[1] != 3 or matrix.shape[0] < 2:
        raise RuntimeError(f"{serial}: {stage} ForceResultant 数据形状无效")
    if not np.isfinite(matrix).all():
        raise RuntimeError(f"{serial}: {stage} ForceResultant 包含无效数值")
    return matrix


def _depth_summary(serial: str, values: np.ndarray, stage: str) -> np.ndarray:
    matrix = np.asarray(values, dtype=np.float64)
    if matrix.ndim != 2 or matrix.shape[1] != 3 or matrix.shape[0] < 2:
        raise RuntimeError(f"{serial}: {stage}深度摘要形状无效")
    if not np.isfinite(matrix).all():
        raise RuntimeError(f"{serial}: {stage}深度摘要包含无效数值")
    return matrix


__all__ = [
    "build_tactile_control_config",
    "calibrate_sensor_response",
    "capture_calibration_samples",
    "factory_sensor_calibration",
    "release_diagnostics",
]
