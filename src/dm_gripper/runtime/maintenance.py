"""Explicit engineering boundary for Studio calibration and diagnostics."""

from pathlib import Path

from dm_gripper.application import (
    SynchronizedTactileReader,
    build_tactile_control_config,
    calibrate_sensor_response,
    capture_calibration_samples,
    release_diagnostics,
)
from dm_gripper.core.control_models import (
    AdmittanceConfig,
    DirectForceGraspCommand,
    DirectForceControllerConfig,
    TactileRuntimeConfig,
    TactileSystemConfig,
)
from dm_gripper.core.kinematics import MechanismType
from dm_gripper.hal.motor.damiao import (
    DmDevice,
    GripperController,
    MotorCommissioningResult,
    commission_damiao_motor,
)
from dm_gripper.infrastructure.config.calibration import read_gripper_calibration
from dm_gripper.infrastructure.config.calibration_archive import (
    MechanicalCalibrationArchive,
    MechanicalCalibrationRecord,
    TactileCalibrationArchive,
    TactileCalibrationRecord,
    default_mechanical_calibration_directory,
    default_tactile_calibration_directory,
)
from dm_gripper.runtime.composition import open_tactile_service_from_sources


def read_commissioning_mechanism(
    calibration_path: str | Path | None,
) -> MechanismType | None:
    """Return the mechanism of an existing calibration, if one exists."""

    if calibration_path is None:
        return None
    path = Path(calibration_path).expanduser().resolve()
    if not path.is_file():
        return None
    return read_gripper_calibration(str(path)).mechanism


__all__ = [
    "AdmittanceConfig",
    "DmDevice",
    "DirectForceControllerConfig",
    "DirectForceGraspCommand",
    "GripperController",
    "MechanicalCalibrationArchive",
    "MechanicalCalibrationRecord",
    "MechanismType",
    "MotorCommissioningResult",
    "SynchronizedTactileReader",
    "TactileCalibrationArchive",
    "TactileCalibrationRecord",
    "TactileRuntimeConfig",
    "TactileSystemConfig",
    "build_tactile_control_config",
    "calibrate_sensor_response",
    "capture_calibration_samples",
    "commission_damiao_motor",
    "default_mechanical_calibration_directory",
    "default_tactile_calibration_directory",
    "open_tactile_service_from_sources",
    "read_commissioning_mechanism",
    "release_diagnostics",
]
