"""Typed public configuration objects."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field

from dm_gripper.core.control_models import (
    AdmittanceConfig,
    AdmittanceProfile,
    SlipControlConfig,
)
from dm_gripper.core.kinematics import MechanismType


@dataclass(frozen=True)
class HardwareConfig:
    """Select concrete hardware drivers without coupling control use cases.

    Driver-specific options are passed only to the selected driver factory.
    ``mechanism=None`` selects the mechanism declared by the device
    calibration; an explicit value acts as a consistency check.
    The built-in DaMiao driver accepts ``adapter_type`` (``auto``,
    ``usb2fdcan`` or ``usb2can``), ``nom_baud_hz``, ``dat_baud_hz``,
    ``serial_port``, ``serial_baud_hz`` and ``motor_type``. The built-in Xense
    driver accepts XenseSensor constructor options except for outputs and
    inference mode, which the force-control runtime owns.
    """

    motor_driver: str = "damiao"
    tactile_driver: str = "xense"
    mechanism: MechanismType | str | None = None
    motor_options: Mapping[str, object] = field(default_factory=dict, repr=False)
    tactile_options: Mapping[str, object] = field(default_factory=dict, repr=False)

    def __post_init__(self) -> None:
        for field_name in ("motor_driver", "tactile_driver"):
            value = getattr(self, field_name)
            if not isinstance(value, str) or not value.strip():
                raise ValueError(f"{field_name} must be a non-empty string")
            object.__setattr__(self, field_name, value.strip().lower())
        if self.mechanism is not None:
            object.__setattr__(self, "mechanism", MechanismType(self.mechanism))
        for field_name in ("motor_options", "tactile_options"):
            value = getattr(self, field_name)
            if not isinstance(value, Mapping):
                raise TypeError(f"{field_name} must be a mapping")
            object.__setattr__(self, field_name, dict(value))


__all__ = [
    "AdmittanceConfig",
    "AdmittanceProfile",
    "HardwareConfig",
    "MechanismType",
    "SlipControlConfig",
]
