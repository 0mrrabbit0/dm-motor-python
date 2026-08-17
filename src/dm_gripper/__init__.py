"""Public API for DM rack-and-pinion and lead-screw parallel grippers."""

from importlib import import_module

from dm_gripper.api import (
    AdmittanceConfig,
    AdmittanceProfile,
    DirectForcePhase,
    ForceGraspResult,
    Gripper,
    HardwareConfig,
    MechanismType,
    SlipControlConfig,
    TactileControlError,
    TactileControlErrorCode,
    TactileControlState,
    TactileFailurePolicy,
)

from ._version import __version__

_LAZY_TACTILE_EXPORTS = {
    "DualXenseReader": ("dm_gripper.hal.tactile.xense.sensor", "DualXenseReader"),
    "SynchronizedTactileReader": (
        "dm_gripper.application.synchronization",
        "SynchronizedTactileReader",
    ),
    "TactileOutput": ("dm_gripper.core.tactile_models", "TactileOutput"),
    "TactileError": ("dm_gripper.core.errors", "TactileError"),
    "TactileRecorder": ("dm_gripper.application.recording", "TactileRecorder"),
    "TactileReplay": ("dm_gripper.application.recording", "TactileReplay"),
    "TactileSystemConfig": (
        "dm_gripper.core.control_models",
        "TactileSystemConfig",
    ),
    "XenseSensor": ("dm_gripper.hal.tactile.xense.sensor", "XenseSensor"),
}


def __getattr__(name: str):
    """Load NumPy/Xense-facing public types only when explicitly requested."""

    target = _LAZY_TACTILE_EXPORTS.get(name)
    if target is None:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    module_name, attribute = target
    value = getattr(import_module(module_name), attribute)
    globals()[name] = value
    return value

__all__ = [
    "Gripper",
    "AdmittanceConfig",
    "AdmittanceProfile",
    "DirectForcePhase",
    "ForceGraspResult",
    "HardwareConfig",
    "MechanismType",
    "SlipControlConfig",
    "TactileFailurePolicy",
    "TactileControlError",
    "TactileControlErrorCode",
    "TactileControlState",
    "DualXenseReader",
    "SynchronizedTactileReader",
    "TactileOutput",
    "TactileError",
    "TactileRecorder",
    "TactileReplay",
    "TactileSystemConfig",
    "XenseSensor",
    "__version__",
]
