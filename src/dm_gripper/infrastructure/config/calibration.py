"""Persistence adapter for per-device mechanical calibration."""

from __future__ import annotations

import json

from dm_gripper.core.kinematics import GripperCalibration, MechanismType


def read_gripper_calibration(path: str) -> GripperCalibration:
    """Read and validate a mechanism-bound calibration."""

    try:
        with open(path, encoding="utf-8") as stream:
            data = json.load(stream)
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"invalid gripper calibration {path}: {exc}") from exc
    if not isinstance(data, dict):
        raise ValueError(f"invalid gripper calibration {path}: expected a JSON object")

    try:
        if data.get("schema_version") != 1:
            raise ValueError("schema_version must be 1")
        mechanism = MechanismType(data["mechanism"])
        angle_close = float(data["angle_close"])
        angle_open = float(data["angle_open"])
        stroke_mm = None if data.get("stroke_mm") is None else float(data["stroke_mm"])
        return GripperCalibration(
            mechanism=mechanism,
            angle_close=angle_close,
            angle_open=angle_open,
            stroke_mm=stroke_mm,
        )
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"invalid gripper calibration {path}: {exc}") from exc


def write_gripper_calibration(
    path: str,
    *,
    mechanism: MechanismType | str,
    angle_close: float,
    angle_open: float,
    stroke_mm: float | None,
) -> None:
    """Persist the external mechanical calibration in its stable JSON schema."""

    calibration = GripperCalibration(
        mechanism=MechanismType(mechanism),
        angle_close=angle_close,
        angle_open=angle_open,
        stroke_mm=stroke_mm,
    )

    data: dict[str, object] = {}
    try:
        with open(path, encoding="utf-8") as stream:
            existing = json.load(stream)
    except FileNotFoundError:
        pass
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"invalid existing gripper calibration {path}: {exc}") from exc
    else:
        if not isinstance(existing, dict):
            raise ValueError(
                f"invalid existing gripper calibration {path}: expected a JSON object"
            )
        data.update(existing)

    data.update(
        {
            "schema_version": 1,
            "mechanism": calibration.mechanism.value,
            "angle_close": calibration.angle_close,
            "angle_open": calibration.angle_open,
            "stroke_mm": calibration.stroke_mm,
        }
    )

    with open(path, "w", encoding="utf-8") as stream:
        json.dump(data, stream, indent=2)


__all__ = ["read_gripper_calibration", "write_gripper_calibration"]
