import os
import time
import unittest
from unittest.mock import patch

import dm_gripper.api.client as gripper_sdk
from dm_gripper.hal.motor.damiao import device as motor_device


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
        device = motor_device.DmDevice()
        with (
            patch.object(motor_device, "_UsbClass", _FakeUsbClass),
            patch.object(motor_device, "_find_dm_adapter_serial", return_value="AUTO-SN"),
            patch.object(motor_device.time, "sleep"),
        ):
            device.open()

        self.assertEqual(
            _FakeUsbClass.calls,
            [(1_000_000, 5_000_000, "AUTO-SN")],
        )

    def test_explicit_serial_is_forwarded_unchanged(self):
        device = motor_device.DmDevice()
        with (
            patch.object(motor_device, "_UsbClass", _FakeUsbClass),
            patch.object(motor_device, "_find_dm_adapter_serial") as auto_discovery,
            patch.object(motor_device.time, "sleep"),
        ):
            device.open(sn="TEST-SN")

        self.assertEqual(
            _FakeUsbClass.calls,
            [(1_000_000, 5_000_000, "TEST-SN")],
        )
        auto_discovery.assert_not_called()

    def test_vendor_timeout_path_is_retried_once(self):
        device = motor_device.DmDevice()
        hardware = _TransientWriteFailure()
        device._hw = hardware

        with patch.object(motor_device.time, "sleep"):
            device.send(0x01, [0] * 8)

        self.assertEqual(hardware.calls, 2)
        self.assertEqual(device.err_count, 1)
        self.assertEqual(device.sent_count, 1)

    def test_repeated_vendor_timeout_becomes_communication_error(self):
        device = motor_device.DmDevice()
        hardware = _PermanentWriteFailure()
        device._hw = hardware

        with (
            patch.object(motor_device.time, "sleep"),
            self.assertRaisesRegex(motor_device.DmCommunicationError, "after 2 attempt"),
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
        motor_device._install_pyusb_clear_halt_compat()

        import usb.util

        usb.util.clear_halt(usb_device, 0x02)
        self.assertEqual(usb_device.endpoint, 0x02)

    def test_feedback_snapshot_records_receive_time(self):
        class Head:
            id = 0x11

        class Frame:
            head = Head()
            data = bytes([0x10, 0x80, 0x00, 0x80, 0x08, 0x00, 25, 25])

        device = motor_device.DmDevice()
        before = time.monotonic()
        device._on_rx(Frame())
        feedback, received_s = device.get_feedback_snapshot(0x11)

        self.assertIsNotNone(feedback)
        self.assertIsNotNone(received_s)
        self.assertGreaterEqual(received_s, before)


if __name__ == "__main__":
    unittest.main()
