"""Hardware-free validation for an installed binary SDK wheel."""

from __future__ import annotations

from importlib import import_module
import os
from pathlib import Path

from dm_gripper import (
    AdmittanceConfig,
    AdmittanceProfile,
    Gripper,
    SlipControlConfig,
    __version__,
)
import dm_motor.sdk as motor_sdk
from dm_gripper.adapters.dm_motor import sdk as canonical_motor_sdk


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
        "dm_gripper.adapters.dm_motor.controller",
        "dm_gripper.adapters.dm_motor.friction",
        "dm_gripper.adapters.dm_motor.sdk",
        "dm_gripper.runtime.composition",
    ]
    if TACTILE_RUNTIME_AVAILABLE:
        compiled_modules.extend(
            [
                "dm_gripper.domain.control.continuous",
                "dm_gripper.domain.control.direct_force",
                "dm_gripper.domain.control_models",
                "dm_gripper.application.grasp_service",
                "dm_gripper.application.live_stream",
                "dm_gripper.domain.control.perception",
                "dm_gripper.presentation.stream_payload",
                "dm_gripper.application.synchronization",
            ]
        )
    for module_name in compiled_modules:
        module_path = Path(import_module(module_name).__file__)
        assert module_path.suffix == ".so", (module_name, module_path)
    assert motor_sdk is canonical_motor_sdk

    package_dir = Path(import_module("dm_gripper").__file__).parent
    assert not (package_dir / "calibration.json").exists()

    required_api = {
        "set_position",
        "set_torque",
        "stop",
        "get_state",
        "wait_until_reached",
        "calibrate",
        "close",
        "connect_tactile",
        "grasp_tactile",
        "grasp_force",
        "set_grasp_force",
        "configure_admittance",
        "get_admittance_config",
        "configure_slip_control",
        "get_slip_control_config",
        "get_tactile_state",
        "get_force_state",
        "release_tactile",
        "release_force",
        "stop_tactile",
        "disconnect_tactile",
    }
    assert required_api.issubset(set(dir(Gripper)))
    assert AdmittanceConfig.from_profile(AdmittanceProfile.DEFAULT).force_gain > 0
    assert AdmittanceConfig.from_profile(AdmittanceProfile.DELICATE).max_close_speed > 0
    assert AdmittanceConfig.from_profile(AdmittanceProfile.TWEEZER).contact_damping > 0
    assert SlipControlConfig().target_multiplier >= 1.0

    # Verify that adapter auto-discovery is delegated to the vendor
    # constructor. This guards against treating usb_class.dm_device (an
    # internal list) as a callable class.
    original_usb_class = motor_sdk._UsbClass
    original_discovery = motor_sdk._find_dm_adapter_serial
    original_sleep = motor_sdk.time.sleep
    try:
        motor_sdk._UsbClass = _FakeUsbClass
        motor_sdk._find_dm_adapter_serial = lambda: "AUTO-SN"
        motor_sdk.time.sleep = lambda _seconds: None
        device = motor_sdk.DmDevice()
        device.open()
        assert _FakeUsbClass.calls == [(1_000_000, 5_000_000, "AUTO-SN")]
        device.close()
    finally:
        motor_sdk._UsbClass = original_usb_class
        motor_sdk._find_dm_adapter_serial = original_discovery
        motor_sdk.time.sleep = original_sleep

    print("binary SDK smoke test: OK")


if __name__ == "__main__":
    main()
