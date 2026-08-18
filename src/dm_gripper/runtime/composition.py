"""Construct concrete hardware services behind the stable public API."""

from __future__ import annotations

import os
from collections.abc import Mapping

from dm_gripper.core.kinematics import MechanismType
from dm_gripper.hal.interfaces.gripper_actuator import GripperActuatorPort
from dm_gripper.hal.interfaces.tactile_sensor import TactileSensorPort
from dm_gripper.hal.registry import (
    MotorDriverRequest,
    MotorSession,
    TactileDriverRequest,
    motor_driver_factory,
    tactile_driver_factory,
)
from dm_gripper.infrastructure.config.calibration import read_gripper_calibration
from dm_gripper.infrastructure.config.json_store import resolve_gripper_calibration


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
    driver: str,
    can_id: int,
    master_id: int,
    adapter_serial: str | None,
    calibration_path: str,
    mechanism: MechanismType | None,
    friction_path: str | None,
    auto_enable: bool,
    driver_options: Mapping[str, object] | None = None,
) -> MotorSession:
    """Open a motor session through the selected registered driver."""

    calibrated_mechanism = read_gripper_calibration(calibration_path).mechanism
    if mechanism is not None and mechanism is not calibrated_mechanism:
        raise ValueError(
            f"hardware mechanism is {mechanism.value}, but calibration is "
            f"{calibrated_mechanism.value}"
        )
    request = MotorDriverRequest(
        can_id=can_id,
        master_id=master_id,
        adapter_serial=adapter_serial,
        calibration_path=calibration_path,
        mechanism=calibrated_mechanism,
        friction_path=friction_path,
        auto_enable=auto_enable,
        options={} if driver_options is None else dict(driver_options),
    )
    return motor_driver_factory(driver)(request)


def open_tactile_service(
    motor_controller: GripperActuatorPort,
    left_sensor_id: str,
    right_sensor_id: str,
    *,
    driver: str,
    config_path: str,
    publish_stream: bool,
    stream_path: str | None,
    driver_options: Mapping[str, object] | None = None,
):
    """Build and open a dual-sensor service through a registered driver."""

    from dm_gripper.core.control_models import TactileSystemConfig
    from dm_gripper.core.tactile_models import TactileOutput

    config = TactileSystemConfig.load(config_path)
    config.require_validated()
    if config.left.serial_number != left_sensor_id:
        raise ValueError(
            f"left sensor ID {left_sensor_id} does not match configuration "
            f"{config.left.serial_number}"
        )
    if config.right.serial_number != right_sensor_id:
        raise ValueError(
            f"right sensor ID {right_sensor_id} does not match configuration "
            f"{config.right.serial_number}"
        )

    control_outputs = (
        TactileOutput.DEPTH,
        TactileOutput.MARKER_2D,
        TactileOutput.FORCE_RESULTANT,
    )
    left, right = tactile_driver_factory(driver)(
        TactileDriverRequest(
            left_id=left_sensor_id,
            right_id=right_sensor_id,
            outputs=control_outputs,
            options={} if driver_options is None else dict(driver_options),
        )
    )

    return _connect_tactile_service_from_sources(
        motor_controller,
        left,
        right,
        config=config,
        publish_stream=publish_stream,
        stream_path=stream_path,
    )


def open_tactile_service_from_sources(
    motor_controller: GripperActuatorPort,
    left_source: TactileSensorPort,
    right_source: TactileSensorPort,
    *,
    config_path: str,
    publish_stream: bool = False,
    stream_path: str | None = None,
):
    """Open force control with tactile sources already selected by an application.

    This preserves one hardware owner when Studio hands its directly connected
    Xense pair to the production force-control service.
    """

    from dm_gripper.core.control_models import TactileSystemConfig

    config = TactileSystemConfig.load(config_path)
    config.require_validated()
    return _connect_tactile_service_from_sources(
        motor_controller,
        left_source,
        right_source,
        config=config,
        publish_stream=publish_stream,
        stream_path=stream_path,
    )


def _connect_tactile_service_from_sources(
    motor_controller: GripperActuatorPort,
    left_source: TactileSensorPort,
    right_source: TactileSensorPort,
    *,
    config,
    publish_stream: bool,
    stream_path: str | None,
):
    from dm_gripper.application.grasp_service import TactileGraspService
    from dm_gripper.core.tactile_models import TactileOutput
    from dm_gripper.presentation.live_stream import TactileStreamPublisher

    if config.left.serial_number != left_source.sensor_id:
        raise ValueError(
            f"left sensor ID {left_source.sensor_id} does not match configuration "
            f"{config.left.serial_number}"
        )
    if config.right.serial_number != right_source.sensor_id:
        raise ValueError(
            f"right sensor ID {right_source.sensor_id} does not match configuration "
            f"{config.right.serial_number}"
        )

    control_outputs = (
        TactileOutput.DEPTH,
        TactileOutput.MARKER_2D,
        TactileOutput.FORCE_RESULTANT,
    )
    left_source.set_outputs(control_outputs)
    right_source.set_outputs(control_outputs)

    def select_studio_outputs(modes: frozenset[str]) -> None:
        outputs = list(control_outputs)
        if modes.intersection(("rectify", "vectors")):
            outputs.append(TactileOutput.RECTIFY)
        if modes.intersection(("force", "vectors")):
            outputs.append(TactileOutput.FORCE)
        left_source.set_outputs(outputs)
        right_source.set_outputs(outputs)

    publisher = (
        TactileStreamPublisher(
            stream_path,
            on_visual_modes_changed=select_studio_outputs,
        )
        if publish_stream
        else None
    )
    service = TactileGraspService(
        motor_controller,
        left_source,
        right_source,
        config,
        stream_publisher=publisher,
    )
    try:
        service.connect()
    except Exception:
        service.close()
        raise
    return service


__all__ = [
    "open_motor_session",
    "open_tactile_service",
    "open_tactile_service_from_sources",
    "resolve_calibration",
]
