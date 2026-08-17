"""Persistence adapter for an optional LuGre friction model."""

from __future__ import annotations

import json

from dm_gripper.core.control.friction import LuGreModel
from dm_gripper.core.kinematics import MechanismType


def load_lugre_model(
    path: str,
    *,
    expected_mechanism: MechanismType | str,
) -> LuGreModel:
    """Load a mechanism-bound model without coupling the core to JSON files."""

    try:
        with open(path, encoding="utf-8") as stream:
            data = json.load(stream)
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"invalid friction model {path}: {exc}") from exc
    if not isinstance(data, dict):
        raise ValueError(f"invalid friction model {path}: expected a JSON object")
    try:
        if data.get("schema_version") != 1:
            raise ValueError("schema_version must be 1")
        mechanism = MechanismType(data["mechanism"])
        expected = MechanismType(expected_mechanism)
        if mechanism is not expected:
            raise ValueError(
                f"friction model is for {mechanism.value}, expected {expected.value}"
            )
        if data.get("model") != "lugre":
            raise ValueError("friction model must declare model='lugre'")
        parameters = data["parameters"]
        if not isinstance(parameters, dict):
            raise ValueError("friction model parameters must be an object")
        return LuGreModel(**parameters)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"invalid friction model {path}: {exc}") from exc


__all__ = ["load_lugre_model"]
