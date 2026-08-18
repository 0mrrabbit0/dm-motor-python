import os
import pty
import select
import threading
import unittest
from unittest.mock import patch

from dm_gripper.hal.motor.damiao import device as motor_device
from dm_gripper.hal.motor.damiao.usb2can import (
    Usb2CanPort,
    Usb2CanSerialAdapter,
    encode_usb2can_frame,
    extract_usb2can_frames,
)


class _FakeSerialAdapter:
    instances = []

    def __init__(self, port, baud_hz):
        self.port = port
        self.baud_hz = baud_hz
        self.callback = None
        self.sent = []
        self.closed = False
        self.instances.append(self)

    def setFrameCallback(self, callback):
        self.callback = callback

    def send_frame(self, payload, can_id):
        self.sent.append((bytes(payload), can_id))

    def close(self):
        self.closed = True


class Usb2CanProtocolTests(unittest.TestCase):
    def test_encode_standard_can_frame(self):
        raw = encode_usb2can_frame(0x123, bytes(range(8)))

        self.assertEqual(len(raw), 30)
        self.assertEqual(raw[:4], b"\x55\xAA\x1E\x03")
        self.assertEqual(int.from_bytes(raw[4:8], "little"), 1)
        self.assertEqual(int.from_bytes(raw[8:12], "little"), 10)
        self.assertEqual(int.from_bytes(raw[13:17], "little"), 0x123)
        self.assertEqual(raw[18], 8)
        self.assertEqual(raw[21:29], bytes(range(8)))

    def test_parser_resynchronizes_and_keeps_partial_tail(self):
        response = bytearray(16)
        response[0:2] = b"\xAA\x11"
        response[2] = 8
        response[3:7] = (0x11).to_bytes(4, "little")
        response[7:15] = bytes(range(8))
        response[15] = 0x55
        buffer = bytearray(b"noise") + response + response[:7]

        frames = extract_usb2can_frames(buffer)

        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].head.id, 0x11)
        self.assertEqual(frames[0].data, bytes(range(8)))
        self.assertEqual(buffer, response[:7])

    def test_invalid_payload_and_extended_id_are_rejected(self):
        with self.assertRaisesRegex(ValueError, "<= 8"):
            encode_usb2can_frame(1, bytes(9))
        with self.assertRaisesRegex(ValueError, "11-bit"):
            encode_usb2can_frame(0x800, bytes(8))

    def test_serial_adapter_transmits_and_receives_complete_frames(self):
        master_fd, slave_fd = pty.openpty()
        slave_path = os.ttyname(slave_fd)
        os.close(slave_fd)
        adapter = Usb2CanSerialAdapter(slave_path)
        received = []
        received_event = threading.Event()
        adapter.setFrameCallback(
            lambda frame: (received.append(frame), received_event.set())
        )
        response = bytearray(16)
        response[0:2] = b"\xAA\x11"
        response[2] = 8
        response[3:7] = (0x11).to_bytes(4, "little")
        response[7:15] = bytes(range(8))
        response[15] = 0x55
        try:
            os.write(master_fd, response)
            self.assertTrue(received_event.wait(0.5))
            self.assertEqual(received[0].head.id, 0x11)
            adapter.send_frame(bytes(range(8)), 0x123)
            readable, _, _ = select.select([master_fd], [], [], 0.5)
            self.assertTrue(readable)
            self.assertEqual(
                os.read(master_fd, 30),
                encode_usb2can_frame(0x123, bytes(range(8))),
            )
        finally:
            adapter.close()
            os.close(master_fd)


class Usb2CanDeviceTests(unittest.TestCase):
    def setUp(self):
        _FakeSerialAdapter.instances.clear()

    def test_auto_detection_falls_back_to_usb2can(self):
        port = Usb2CanPort("/dev/ttyACM0", "SERIAL-1", 0x1A86, 0x55D3)
        device = motor_device.DmDevice()
        with (
            patch.object(
                motor_device,
                "_find_dm_adapter_serial",
                side_effect=RuntimeError("no fd adapter"),
            ),
            patch.object(motor_device, "find_usb2can_port", return_value=port),
            patch.object(motor_device, "Usb2CanSerialAdapter", _FakeSerialAdapter),
            patch.object(motor_device.time, "sleep"),
        ):
            device.open()
            device.send(0x01, bytes(range(8)))

        adapter = _FakeSerialAdapter.instances[0]
        self.assertEqual(device.adapter_type, "usb2can")
        self.assertEqual(device.adapter_serial, "SERIAL-1")
        self.assertEqual(device.serial_port, "/dev/ttyACM0")
        self.assertEqual(adapter.sent, [(bytes(range(8)), 0x01)])
        device.close()
        self.assertTrue(adapter.closed)

    def test_usb2can_rejects_can_fd_data_rate(self):
        port = Usb2CanPort("/dev/ttyACM0", "SERIAL-1", 0x1A86, 0x55D3)
        device = motor_device.DmDevice()
        with (
            patch.object(motor_device, "find_usb2can_port", return_value=port),
            self.assertRaisesRegex(ValueError, "classic CAN 1M only"),
        ):
            device.open(adapter_type="usb2can", dat_baud_hz=5_000_000)


if __name__ == "__main__":
    unittest.main()
