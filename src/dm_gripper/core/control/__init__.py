"""Pure tactile control laws, loaded only when tactile control is requested."""

from importlib import import_module


_LAZY_EXPORTS = {
    "DirectForceController": (
        "dm_gripper.core.control.direct_force",
        "DirectForceController",
    ),
    "TactileObservationFilter": (
        "dm_gripper.core.control.perception",
        "TactileObservationFilter",
    ),
    "smoothstep01": ("dm_gripper.core.control.perception", "smoothstep01"),
}


def __getattr__(name: str):
    """Avoid importing NumPy-backed tactile code on the motor-only path."""

    target = _LAZY_EXPORTS.get(name)
    if target is None:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    module_name, attribute = target
    value = getattr(import_module(module_name), attribute)
    globals()[name] = value
    return value

__all__ = [
    "DirectForceController",
    "TactileObservationFilter",
    "smoothstep01",
]
