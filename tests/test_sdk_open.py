import unittest
import time
import os
from unittest.mock import patch

import dm_motor.sdk as sdk
import dm_gripper.gripper as gripper_sdk


class _FakeUsbClass:
    calls = []

    def __init__(self, nom_baud, dat_baud, sn):
        self.calls.append((nom_baud, dat_baud, sn))

    def setFrameCallback(self, callback):
        self.callback = callback

    def close(self):
        pass


class _TransientWriteFailure:
    def __init__(self):
        self.calls = 0

    def fdcanFrameSend(self, payload, can_id):
        self.calls += 1
        if self.calls == 1:
            raise UnboundLocalError(
                "local variable 'bytes_written' referenced before assignment"
            )


class _PermanentWriteFailure:
    def __init__(self):
        self.calls = 0

    def fdcanFrameSend(self, payload, can_id):
        self.calls += 1
        raise UnboundLocalError(
            "local variable 'bytes_written' referenced before assignment"
        )


class DmDeviceOpenTests(unittest.TestCase):
    def setUp(self):
        _FakeUsbClass.calls.clear()

    def test_none_serial_is_resolved_before_vendor_open(self):
        device = sdk.DmDevice()
        with (
            patch.object(sdk, "_UsbClass", _FakeUsbClass),
            patch.object(sdk, "_find_dm_adapter_serial", return_value="AUTO-SN"),
            patch.object(sdk.time, "sleep"),
        ):
            device.open()

        self.assertEqual(
            _FakeUsbClass.calls,
            [(1_000_000, 5_000_000, "AUTO-SN")],
        )

    def test_explicit_serial_is_forwarded_unchanged(self):
        device = sdk.DmDevice()
        with (
            patch.object(sdk, "_UsbClass", _FakeUsbClass),
            patch.object(sdk, "_find_dm_adapter_serial") as auto_discovery,
            patch.object(sdk.time, "sleep"),
        ):
            device.open(sn="TEST-SN")

        self.assertEqual(
            _FakeUsbClass.calls,
            [(1_000_000, 5_000_000, "TEST-SN")],
        )
        auto_discovery.assert_not_called()

    def test_vendor_timeout_path_is_retried_once(self):
        device = sdk.DmDevice()
        hardware = _TransientWriteFailure()
        device._hw = hardware

        with patch.object(sdk.time, "sleep"):
            device.send(0x01, [0] * 8)

        self.assertEqual(hardware.calls, 2)
        self.assertEqual(device.err_count, 1)
        self.assertEqual(device.sent_count, 1)

    def test_repeated_vendor_timeout_becomes_communication_error(self):
        device = sdk.DmDevice()
        hardware = _PermanentWriteFailure()
        device._hw = hardware

        with (
            patch.object(sdk.time, "sleep"),
            self.assertRaisesRegex(sdk.DmCommunicationError, "after 2 attempt"),
        ):
            device.send(0x01, [0] * 8)

        self.assertEqual(hardware.calls, 2)
        self.assertEqual(device.err_count, 2)

    def test_pyusb_clear_halt_compat_delegates_to_device(self):
        class UsbDevice:
            def __init__(self):
                self.endpoint = None

            def clear_halt(self, endpoint):
                self.endpoint = endpoint

        usb_device = UsbDevice()
        sdk._install_pyusb_clear_halt_compat()

        import usb.util

        usb.util.clear_halt(usb_device, 0x02)
        self.assertEqual(usb_device.endpoint, 0x02)

    def test_feedback_snapshot_records_receive_time(self):
        class Head:
            id = 0x11

        class Frame:
            head = Head()
            data = bytes([0x10, 0x80, 0x00, 0x80, 0x08, 0x00, 25, 25])

        device = sdk.DmDevice()
        before = time.monotonic()
        device._on_rx(Frame())
        feedback, received_s = device.get_feedback_snapshot(0x11)

        self.assertIsNotNone(feedback)
        self.assertIsNotNone(received_s)
        self.assertGreaterEqual(received_s, before)

    def test_environment_calibration_has_priority(self):
        with (
            patch.dict(os.environ, {"DM_GRIPPER_CALIBRATION": "~/motor-a.json"}),
            patch.object(gripper_sdk.os.path, "isfile", return_value=True),
        ):
            selected = gripper_sdk._default_calibration_path()

        self.assertEqual(selected, os.path.abspath(os.path.expanduser("~/motor-a.json")))

    def test_source_checkout_prefers_live_gripper_calibration(self):
        existing = {gripper_sdk._SOURCE_CALIB}
        with (
            patch.dict(os.environ, {}, clear=True),
            patch.object(
                gripper_sdk.os.path,
                "isfile",
                side_effect=lambda path: path in existing,
            ),
        ):
            selected = gripper_sdk._default_calibration_path()

        self.assertEqual(selected, gripper_sdk._SOURCE_CALIB)

    def test_installed_package_requires_external_calibration(self):
        with (
            patch.dict(os.environ, {}, clear=True),
            patch.object(gripper_sdk.os.path, "isfile", return_value=False),
            self.assertRaisesRegex(FileNotFoundError, "DM_GRIPPER_CALIBRATION"),
        ):
            gripper_sdk._default_calibration_path()


if __name__ == "__main__":
    unittest.main()
