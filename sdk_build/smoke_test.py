"""Hardware-free validation for an installed binary SDK wheel."""

from __future__ import annotations

import json
from importlib import import_module, resources
from pathlib import Path

from dm_gripper import Gripper, __version__
import dm_motor.sdk as motor_sdk


try:
    import numpy  # noqa: F401
except ImportError:
    TACTILE_RUNTIME_AVAILABLE = False
else:
    TACTILE_RUNTIME_AVAILABLE = True


EXPECTED_CALIBRATION = {
    "angle_close": 0.0,
    "angle_open": 4.452964065003432,
    "stroke_mm": 51.0,
}


class _FakeUsbClass:
    calls = []

    def __init__(self, nom_baud, dat_baud, sn):
        self.calls.append((nom_baud, dat_baud, sn))

    def setFrameCallback(self, callback):
        self.callback = callback

    def close(self):
        pass


def main():
    assert __version__ == "0.2.0"
    compiled_modules = [
        "dm_gripper.gripper",
        "dm_motor.gripper",
        "dm_motor.lugre",
        "dm_motor.sdk",
    ]
    if TACTILE_RUNTIME_AVAILABLE:
        compiled_modules.extend(
            [
                "dm_tactile.controller",
                "dm_tactile.direct_force",
                "dm_tactile.control_models",
                "dm_tactile.grasp_service",
                "dm_tactile.perception",
                "dm_tactile.synchronization",
            ]
        )
    for module_name in compiled_modules:
        module_path = Path(import_module(module_name).__file__)
        assert module_path.suffix == ".so", (module_name, module_path)

    calibration = json.loads(
        resources.files("dm_gripper").joinpath("calibration.json").read_text()
    )
    assert calibration == EXPECTED_CALIBRATION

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
        "get_tactile_state",
        "get_force_state",
        "release_tactile",
        "release_force",
        "stop_tactile",
        "disconnect_tactile",
    }
    assert required_api.issubset(set(dir(Gripper)))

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
