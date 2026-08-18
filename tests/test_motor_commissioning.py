import time
import unittest

from dm_gripper.hal.motor.damiao.commissioning import (
    RID_CAN_BAUD,
    RID_CAN_ID,
    RID_CONTROL_MODE,
    RID_MASTER_ID,
    commission_damiao_motor,
)
from dm_gripper.hal.motor.damiao.device import DmCommunicationError, DmDevice


class _MotorState:
    def __init__(self, *, profile="classic", can_id=1, master_id=0, mode=3, baud=4):
        self.profile = profile
        self.values = {
            RID_MASTER_ID: master_id,
            RID_CAN_ID: can_id,
            RID_CONTROL_MODE: mode,
            RID_CAN_BAUD: baud,
        }
        self.pending = dict(self.values)
        self.saved = 0
        self.mit_commands = []


class _FakeDevice:
    MIT_OFFSET = DmDevice.MIT_OFFSET
    POS_VEL_OFFSET = DmDevice.POS_VEL_OFFSET
    VEL_OFFSET = DmDevice.VEL_OFFSET
    POS_FORCE_OFFSET = DmDevice.POS_FORCE_OFFSET

    def __init__(
        self,
        state: _MotorState,
        *,
        available=True,
        adapter_type="usb2fdcan",
    ):
        self.state = state
        self.available = available
        self.adapter_type = adapter_type
        self.profile = None
        self.opened = False
        self.feedback = None
        self.feedback_time = None

    def open(
        self,
        *,
        nom_baud_hz,
        dat_baud_hz,
        sn=None,
        adapter_type="auto",
        serial_port=None,
        serial_baud_hz=921_600,
    ):
        del nom_baud_hz, sn, serial_port, serial_baud_hz
        if adapter_type != "auto" and adapter_type != self.adapter_type:
            raise DmCommunicationError("wrong adapter")
        if self.adapter_type == "usb2can" and dat_baud_hz != 1_000_000:
            raise DmCommunicationError("USB2CAN is classic CAN only")
        self.profile = "fd" if dat_baud_hz == 5_000_000 else "classic"
        self.opened = True

    def close(self):
        self.opened = False

    def _check(self, can_id):
        if (
            not self.available
            or not self.opened
            or self.profile != self.state.profile
            or can_id != self.state.values[RID_CAN_ID]
        ):
            raise DmCommunicationError("no response")

    def read_param_value(self, can_id, register_id, *, timeout_s):
        del timeout_s
        self._check(can_id)
        return self.state.values[register_id]

    def write_param_verified(
        self,
        can_id,
        register_id,
        value,
        *,
        timeout_s,
        acknowledgement_can_ids=None,
    ):
        del timeout_s, acknowledgement_can_ids
        self._check(can_id)
        self.state.pending[register_id] = value
        return value

    def save_params(self, can_id):
        self._check(can_id)
        self.state.values = dict(self.state.pending)
        self.state.profile = (
            "fd" if self.state.pending[RID_CAN_BAUD] == 9 else "classic"
        )
        self.state.saved += 1

    def disable(self, can_id, mode_offset=0):
        del mode_offset
        if self.opened and can_id not in {
            self.state.values[RID_CAN_ID],
            self.state.pending[RID_CAN_ID],
        }:
            raise DmCommunicationError("wrong address")

    def enable(self, can_id, mode_offset=0):
        del mode_offset
        self._check(can_id)

    def control_mit(self, can_id, kp, kd, q, dq, tau):
        self._check(can_id)
        self.state.mit_commands.append((kp, kd, q, dq, tau))
        self.feedback = {"err": 1}
        self.feedback_time = time.monotonic()

    def get_feedback_snapshot(self, master_id):
        if master_id != self.state.values[RID_MASTER_ID]:
            return None, None
        return self.feedback, self.feedback_time


class MotorCommissioningTests(unittest.TestCase):
    def test_factory_motor_is_written_saved_and_verified(self):
        state = _MotorState()

        result = commission_damiao_motor(
            target_can_id=3,
            target_master_id=19,
            device_factory=lambda: _FakeDevice(state),
            sleep_fn=lambda _seconds: None,
        )

        self.assertTrue(result.changed)
        self.assertTrue(result.verified)
        self.assertEqual(result.source_profile, "CAN 1M")
        self.assertEqual(result.adapter_type, "usb2fdcan")
        self.assertEqual(result.target_profile, "CAN-FD 1M/5M")
        self.assertEqual(
            state.values,
            {
                RID_MASTER_ID: 19,
                RID_CAN_ID: 3,
                RID_CONTROL_MODE: 1,
                RID_CAN_BAUD: 9,
            },
        )
        self.assertEqual(state.saved, 1)
        self.assertTrue(state.mit_commands)
        for kp, _kd, q, dq, tau in state.mit_commands:
            self.assertEqual((kp, q, dq, tau), (0.0, 0.0, 0.0, 0.0))

    def test_already_configured_motor_is_idempotent(self):
        state = _MotorState(profile="fd", can_id=3, master_id=19, mode=1, baud=9)

        result = commission_damiao_motor(
            target_can_id=3,
            target_master_id=19,
            device_factory=lambda: _FakeDevice(state),
            sleep_fn=lambda _seconds: None,
        )

        self.assertFalse(result.changed)
        self.assertTrue(result.verified)
        self.assertEqual(state.saved, 0)

    def test_missing_motor_returns_actionable_error(self):
        state = _MotorState()

        with self.assertRaisesRegex(DmCommunicationError, "未找到可初始化"):
            commission_damiao_motor(
                target_can_id=3,
                target_master_id=19,
                device_factory=lambda: _FakeDevice(state, available=False),
                sleep_fn=lambda _seconds: None,
            )

    def test_usb2can_keeps_motor_on_classic_can_1m(self):
        state = _MotorState(profile="classic", baud=4)

        result = commission_damiao_motor(
            target_can_id=3,
            target_master_id=19,
            adapter_type="usb2can",
            device_factory=lambda: _FakeDevice(
                state,
                adapter_type="usb2can",
            ),
            sleep_fn=lambda _seconds: None,
        )

        self.assertEqual(result.adapter_type, "usb2can")
        self.assertEqual(result.target_profile, "CAN 1M")
        self.assertEqual(result.can_baud_code, 4)
        self.assertEqual(state.profile, "classic")
        self.assertEqual(state.values[RID_CAN_BAUD], 4)


if __name__ == "__main__":
    unittest.main()
