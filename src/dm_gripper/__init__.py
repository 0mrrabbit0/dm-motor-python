from dm_gripper.gripper import Gripper

try:
    from dm_tactile import (
        DirectForcePhase,
        ForceGraspResult,
        TactileFailurePolicy,
        TactileControlError,
        TactileControlErrorCode,
        TactileControlState,
        TactileGraspResult,
    )
except ImportError:  # Keep the original motor-only import usable without tactile extras.
    TactileControlError = None
    TactileControlErrorCode = None
    TactileControlState = None
    TactileGraspResult = None
    DirectForcePhase = None
    ForceGraspResult = None
    TactileFailurePolicy = None

__version__ = "0.2.0"

__all__ = [
    "Gripper",
    "DirectForcePhase",
    "ForceGraspResult",
    "TactileFailurePolicy",
    "TactileControlError",
    "TactileControlErrorCode",
    "TactileControlState",
    "TactileGraspResult",
    "__version__",
]
