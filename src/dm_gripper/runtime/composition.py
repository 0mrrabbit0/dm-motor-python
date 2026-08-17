"""Construct concrete hardware services behind the stable public API."""

from __future__ import annotations

import os
from pathlib import Path
from typing import Any

from dm_gripper.adapters.config.json_store import resolve_gripper_calibration
from dm_gripper.adapters.dm_motor.controller import GripperController
from dm_gripper.adapters.dm_motor.sdk import DmDevice


def resolve_calibration(
    explicit_path: str | os.PathLike[str] | None,
    *,
    device_id: str | None,
    source_checkout_path: str | os.PathLike[str] | None,
) -> str:
    """Resolve deployment data at the runtime boundary."""

    return resolve_gripper_calibration(
        explicit_path,
        device_id=device_id,
        source_checkout_path=source_checkout_path,
    )


def open_motor_session(
    *,
    can_id: int,
    master_id: int,
    adapter_serial: str | None,
    calibration_path: str,
    friction_path: str | None,
    auto_enable: bool,
) -> tuple[DmDevice, GripperController]:
    """Open and configure the concrete DM motor session."""

    device = DmDevice()
    open_kwargs: dict[str, Any] = {
        "nom_baud_hz": 1_000_000,
        "dat_baud_hz": 5_000_000,
    }
    if adapter_serial:
        open_kwargs["sn"] = adapter_serial
    device.open(**open_kwargs)

    controller = GripperController(device, can_id, master_id)
    controller.load_calibration(calibration_path)
    if friction_path is not None:
        friction = Path(friction_path).expanduser().resolve()
        if not friction.is_file():
            raise FileNotFoundError(f"No friction model at {friction}")
        controller.load_friction(str(friction))
    if auto_enable:
        controller.enable()
    return device, controller


def open_tactile_service(
    motor_controller: Any,
    left_serial: str,
    right_serial: str,
    *,
    config_path: str,
    publish_stream: bool,
    stream_path: str | None,
) -> Any:
    """Build, validate, and open the concrete dual-Xense grasp service."""

    from dm_gripper.adapters.xense.sensor import XenseSensor
    from dm_gripper.application.grasp_service import TactileGraspService
    from dm_gripper.application.live_stream import TactileStreamPublisher
    from dm_gripper.domain.control_models import TactileSystemConfig
    from dm_gripper.domain.tactile_models import TactileOutput

    config = TactileSystemConfig.load(config_path)
    config.require_validated()
    if config.left.serial_number != left_serial:
        raise ValueError(
            f"left serial {left_serial} does not match configuration "
            f"{config.left.serial_number}"
        )
    if config.right.serial_number != right_serial:
        raise ValueError(
            f"right serial {right_serial} does not match configuration "
            f"{config.right.serial_number}"
        )

    control_outputs = (
        TactileOutput.DEPTH,
        TactileOutput.MARKER_2D,
        TactileOutput.FORCE_RESULTANT,
    )
    left = XenseSensor(left_serial, outputs=control_outputs, disable_infer=False)
    right = XenseSensor(right_serial, outputs=control_outputs, disable_infer=False)

    def select_viewer_outputs(modes: frozenset[str]) -> None:
        outputs = list(control_outputs)
        if modes.intersection(("rectify", "vectors")):
            outputs.append(TactileOutput.RECTIFY)
        if modes.intersection(("force", "vectors")):
            outputs.append(TactileOutput.FORCE)
        left.set_outputs(outputs)
        right.set_outputs(outputs)

    publisher = (
        TactileStreamPublisher(
            stream_path,
            on_visual_modes_changed=select_viewer_outputs,
        )
        if publish_stream
        else None
    )
    service = TactileGraspService(
        motor_controller,
        left,
        right,
        config,
        stream_publisher=publisher,
    )
    try:
        service.connect()
    except Exception:
        service.close()
        raise
    return service


__all__ = ["open_motor_session", "open_tactile_service", "resolve_calibration"]
