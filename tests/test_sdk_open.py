import unittest
from unittest.mock import patch

import dm_motor.sdk as sdk


class _FakeUsbClass:
    calls = []

    def __init__(self, nom_baud, dat_baud, sn):
        self.calls.append((nom_baud, dat_baud, sn))

    def setFrameCallback(self, callback):
        self.callback = callback

    def close(self):
        pass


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


if __name__ == "__main__":
    unittest.main()
