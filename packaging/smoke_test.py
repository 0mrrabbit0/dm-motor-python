"""Hardware-free validation for an installed binary SDK wheel."""

from __future__ import annotations

from importlib import import_module
from importlib.util import find_spec
import os
from pathlib import Path

from dm_gripper import (
    AdmittanceConfig,
    AdmittanceProfile,
    Gripper,
    HardwareConfig,
    MechanismType,
    SlipControlConfig,
    __version__,
)
from dm_gripper.hal.motor.damiao import device as motor_device


try:
    import numpy  # noqa: F401
except ImportError:
    TACTILE_RUNTIME_AVAILABLE = False
else:
    TACTILE_RUNTIME_AVAILABLE = True


class _FakeUsbClass:
    calls = []

    def __init__(self, nom_baud, dat_baud, sn):
        self.calls.append((nom_baud, dat_baud, sn))

    def setFrameCallback(self, callback):
        self.callback = callback

    def close(self):
        pass


def main():
    expected_version = os.environ.get("DM_GRIPPER_EXPECTED_VERSION")
    if expected_version is not None:
        assert __version__ == expected_version
    compiled_modules = [
        "dm_gripper.api.client",
        "dm_gripper.api.config",
        "dm_gripper.api.errors",
        "dm_gripper.api.models",
        "dm_gripper.core.kinematics",
        "dm_gripper.hal.motor.damiao.controller",
        "dm_gripper.hal.motor.damiao.commissioning",
        "dm_gripper.hal.motor.damiao.device",
        "dm_gripper.infrastructure.config.calibration",
        "dm_gripper.infrastructure.config.calibration_archive",
        "dm_gripper.infrastructure.config.friction_model",
        "dm_gripper.infrastructure.config.json_store",
        "dm_gripper.core.control.friction",
        "dm_gripper.runtime.composition",
        "dm_gripper.hal.registry",
    ]
    if TACTILE_RUNTIME_AVAILABLE:
        compiled_modules.extend(
            [
                "dm_gripper.core.control.direct_force",
                "dm_gripper.core.control_models",
                "dm_gripper.application.grasp_service",
                "dm_gripper.presentation.live_stream",
                "dm_gripper.core.control.perception",
                "dm_gripper.presentation.stream_payload",
                "dm_gripper.application.synchronization",
                "dm_gripper.application.tactile_calibration",
            ]
        )
    for module_name in compiled_modules:
        module_path = Path(import_module(module_name).__file__)
        assert module_path.suffix == ".so", (module_name, module_path)
    package_dir = Path(import_module("dm_gripper").__file__).parent
    assert not (package_dir / "calibration.json").exists()
    assert find_spec("dm_motor") is None
    assert find_spec("dm_tactile") is None

    required_api = {
        "set_position",
        "set_torque",
        "stop",
        "get_state",
        "wait_until_reached",
        "calibrate",
        "close",
        "connect_tactile",
        "grasp_force",
        "set_grasp_force",
        "configure_admittance",
        "get_admittance_config",
        "configure_slip_control",
        "get_slip_control_config",
        "get_force_state",
        "release_force",
        "stop_tactile",
        "disconnect_tactile",
    }
    assert required_api.issubset(set(dir(Gripper)))
    assert AdmittanceConfig.from_profile(AdmittanceProfile.DEFAULT).force_gain > 0
    assert AdmittanceConfig.from_profile(AdmittanceProfile.DELICATE).max_close_speed > 0
    assert AdmittanceConfig.from_profile(AdmittanceProfile.TWEEZER).contact_damping > 0
    assert SlipControlConfig().target_multiplier >= 1.0
    assert HardwareConfig().motor_driver == "damiao"
    assert HardwareConfig().tactile_driver == "xense"
    assert HardwareConfig().mechanism is None
    assert MechanismType.LEAD_SCREW.value == "lead_screw"
    assert not hasattr(Gripper, "grasp_tactile")
    assert not hasattr(Gripper, "get_tactile_state")
    assert not hasattr(Gripper, "release_tactile")

    # Verify that adapter auto-discovery is delegated to the vendor
    # constructor. This guards against treating usb_class.dm_device (an
    # internal list) as a callable class.
    original_usb_class = motor_device._UsbClass
    original_discovery = motor_device._find_dm_adapter_serial
    original_sleep = motor_device.time.sleep
    try:
        motor_device._UsbClass = _FakeUsbClass
        motor_device._find_dm_adapter_serial = lambda: "AUTO-SN"
        motor_device.time.sleep = lambda _seconds: None
        device = motor_device.DmDevice()
        device.open()
        assert _FakeUsbClass.calls == [(1_000_000, 5_000_000, "AUTO-SN")]
        device.close()
    finally:
        motor_device._UsbClass = original_usb_class
        motor_device._find_dm_adapter_serial = original_discovery
        motor_device.time.sleep = original_sleep

    print("binary SDK smoke test: OK")


if __name__ == "__main__":
    main()
