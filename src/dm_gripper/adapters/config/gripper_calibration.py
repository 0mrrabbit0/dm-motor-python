"""Persistence adapter for the legacy and device-profile calibration schema."""

from __future__ import annotations

import json
import math


def read_gripper_calibration(path: str) -> tuple[float, float, float | None]:
    """Read and validate the motor-independent calibration values."""

    try:
        with open(path, encoding="utf-8") as stream:
            data = json.load(stream)
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"invalid gripper calibration {path}: {exc}") from exc
    if not isinstance(data, dict):
        raise ValueError(f"invalid gripper calibration {path}: expected a JSON object")

    angles = []
    for name in ("angle_close", "angle_open"):
        value = data.get(name)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(
                f"invalid gripper calibration {path}: {name} must be numeric"
            )
        value = float(value)
        if not math.isfinite(value):
            raise ValueError(
                f"invalid gripper calibration {path}: {name} must be finite"
            )
        angles.append(value)

    angle_close, angle_open = angles
    if angle_open == angle_close:
        raise ValueError(
            f"invalid gripper calibration {path}: calibrated travel must be non-zero"
        )

    stroke_mm = data.get("stroke_mm")
    if stroke_mm is not None:
        if isinstance(stroke_mm, bool) or not isinstance(stroke_mm, (int, float)):
            raise ValueError(
                f"invalid gripper calibration {path}: stroke_mm must be numeric or null"
            )
        stroke_mm = float(stroke_mm)
        if not math.isfinite(stroke_mm) or stroke_mm <= 0:
            raise ValueError(
                f"invalid gripper calibration {path}: stroke_mm must be positive and finite"
            )
    return angle_close, angle_open, stroke_mm


__all__ = ["read_gripper_calibration"]
