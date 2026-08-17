"""Public API for the DM rack-and-pinion gripper SDK."""

from importlib import import_module

from dm_gripper.api import (
    AdmittanceConfig,
    AdmittanceProfile,
    DirectForcePhase,
    ForceGraspResult,
    Gripper,
    SlipControlConfig,
    TactileControlError,
    TactileControlErrorCode,
    TactileControlState,
    TactileFailurePolicy,
    TactileGraspResult,
)

from ._version import __version__

_LAZY_TACTILE_EXPORTS = {
    "DualXenseReader": ("dm_gripper.adapters.xense.sensor", "DualXenseReader"),
    "MockTactileSensor": ("dm_gripper.adapters.tactile.mock", "MockTactileSensor"),
    "SynchronizedTactileReader": (
        "dm_gripper.application.synchronization",
        "SynchronizedTactileReader",
    ),
    "TactileOutput": ("dm_gripper.domain.tactile_models", "TactileOutput"),
    "TactileError": ("dm_gripper.domain.errors", "TactileError"),
    "TactileRecorder": ("dm_gripper.application.recording", "TactileRecorder"),
    "TactileReplay": ("dm_gripper.application.recording", "TactileReplay"),
    "TactileSystemConfig": (
        "dm_gripper.domain.control_models",
        "TactileSystemConfig",
    ),
    "XenseSensor": ("dm_gripper.adapters.xense.sensor", "XenseSensor"),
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
    "SlipControlConfig",
    "TactileFailurePolicy",
    "TactileControlError",
    "TactileControlErrorCode",
    "TactileControlState",
    "TactileGraspResult",
    "DualXenseReader",
    "MockTactileSensor",
    "SynchronizedTactileReader",
    "TactileOutput",
    "TactileError",
    "TactileRecorder",
    "TactileReplay",
    "TactileSystemConfig",
    "XenseSensor",
    "__version__",
]
