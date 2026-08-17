"""Resolve mutable per-device JSON configuration outside the SDK package."""

from __future__ import annotations

import json
import os
from pathlib import Path


CALIBRATION_ENV = "DM_GRIPPER_CALIBRATION"
CONFIG_DIR_ENV = "DM_GRIPPER_CONFIG_DIR"
CALIBRATION_NAME = "gripper_calibration.json"


def _validate_device_identity(path: Path, expected_device_id: str | None) -> None:
    """Reject a profile that explicitly belongs to a different gripper."""

    if expected_device_id is None:
        return
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"invalid gripper calibration {path}: {exc}") from exc
    actual = data.get("device_id") if isinstance(data, dict) else None
    # Device identity metadata is optional, while calibration schema and
    # mechanism validation are enforced by the calibration reader.
    if actual is not None and actual != expected_device_id:
        raise ValueError(
            f"calibration {path} belongs to device {actual!r}, "
            f"not {expected_device_id!r}"
        )


def _active_device(root: Path) -> str | None:
    manifest = root / "active-device.json"
    if not manifest.is_file():
        return None
    try:
        data = json.loads(manifest.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"invalid active device manifest {manifest}: {exc}") from exc
    value = data.get("device_id") if isinstance(data, dict) else None
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{manifest} must contain a non-empty device_id")
    return value.strip()


def _from_root(root: Path, device_id: str | None) -> Path | None:
    selected = device_id or _active_device(root)
    candidates = []
    if selected:
        candidates.append(root / "devices" / selected / CALIBRATION_NAME)
    candidates.append(root / CALIBRATION_NAME)
    return next((path for path in candidates if path.is_file()), None)


def resolve_gripper_calibration(
    explicit_path: str | os.PathLike[str] | None = None,
    *,
    device_id: str | None = None,
    source_checkout_path: str | os.PathLike[str] | None = None,
) -> str:
    """Resolve one external per-device calibration by stable priority."""

    if explicit_path is not None:
        path = Path(explicit_path).expanduser().resolve()
        if not os.path.isfile(str(path)):
            raise FileNotFoundError(f"No calibration file at {path}")
        _validate_device_identity(path, device_id)
        return str(path)

    configured_file = os.environ.get(CALIBRATION_ENV)
    if configured_file:
        path = Path(configured_file).expanduser().resolve()
        if not os.path.isfile(str(path)):
            raise FileNotFoundError(
                f"{CALIBRATION_ENV} points to a missing calibration file: {path}"
            )
        _validate_device_identity(path, device_id)
        return str(path)

    configured_root = os.environ.get(CONFIG_DIR_ENV)
    if configured_root:
        root = Path(configured_root).expanduser().resolve()
        selected_device = device_id or _active_device(root)
        selected = _from_root(root, selected_device)
        if selected is None:
            raise FileNotFoundError(
                f"{CONFIG_DIR_ENV} contains no calibration for "
                f"{device_id or 'the active device'}: {root}"
            )
        _validate_device_identity(selected, selected_device)
        return str(selected.resolve())

    # Source checkout support is explicit and is never used by installed SDKs.
    if source_checkout_path is not None:
        source = Path(source_checkout_path).expanduser().resolve()
        if os.path.isfile(str(source)):
            _validate_device_identity(source, device_id)
            return str(source)

    xdg_home = Path(
        os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")
    ).expanduser()
    for root in (xdg_home / "dm-gripper", Path("/etc/dm-gripper")):
        selected_device = device_id or _active_device(root)
        selected = _from_root(root, selected_device)
        if selected is not None:
            _validate_device_identity(selected, selected_device)
            return str(selected.resolve())

    raise FileNotFoundError(
        "No gripper calibration was configured. Pass calib_path=..., set "
        f"{CALIBRATION_ENV}, or configure a device under {CONFIG_DIR_ENV}/XDG//etc."
    )
