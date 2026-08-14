import unittest

from dm_tactile import (
    DirectForceController,
    DirectForceControllerConfig,
    DirectForceGraspCommand,
    DirectForcePhase,
    TactileControlError,
    TactileControllerConfig,
    TactileObservation,
)


def _observation(
    sensor_id: str,
    force_n: float,
    *,
    slip_probability: float = 0.0,
) -> TactileObservation:
    return TactileObservation(
        sensor_id=sensor_id,
        frame_seq=0,
        host_timestamp_ns=0,
        sensor_timestamp_s=None,
        normal_force_n=force_n,
        shear_force_n=0.0,
        penetration_mm=None,
        contact_confidence=1.0 if force_n > 0.0 else 0.0,
        slip_probability=slip_probability,
        instant_normal_force_n=force_n,
    )


class ContinuousForceAdmittanceTests(unittest.TestCase):
    def setUp(self) -> None:
        self.force_config = DirectForceControllerConfig(
            admittance_mass=0.05,
            force_gain_pct_s2_per_n=400.0,
            free_damping_s_inv=1.0,
            contact_damping_s_inv=10.0,
            force_rate_damping_per_n=0.25,
            force_rate_filter_time_constant_s=0.04,
            max_close_speed_pct_s=60.0,
            max_open_speed_pct_s=30.0,
            motor_kp=2.48,
            motor_kd=0.4,
            motor_torque_limit_nm=0.25,
            slip_target_multiplier=2.0,
        )
        self.safety = TactileControllerConfig(
            max_tactile_age_ms=100.0,
            force_tolerance_n=0.03,
            force_stable_time_s=0.02,
            max_acceleration_pct_s2=300.0,
            max_safety_deceleration_pct_s2=1200.0,
        )
        self.command = DirectForceGraspCommand(
            target_force_n=0.3,
            timeout_s=5.0,
        )

    def _new_controller(self, opening: float = 80.0) -> DirectForceController:
        controller = DirectForceController(self.force_config, self.safety)
        controller.start(
            self.command,
            actual_opening_pct=opening,
            now_s=0.0,
        )
        return controller

    def _step(
        self,
        controller: DirectForceController,
        time_s: float,
        left_force_n: float,
        right_force_n: float | None = None,
        *,
        opening: float = 80.0,
        slip_probability: float = 0.0,
    ):
        if right_force_n is None:
            right_force_n = left_force_n
        return controller.update(
            _observation(
                "LEFT", left_force_n, slip_probability=slip_probability
            ),
            _observation(
                "RIGHT", right_force_n, slip_probability=slip_probability
            ),
            actual_opening_pct=opening,
            now_s=time_s,
        )

    def test_no_r0_verified_gate_is_required(self):
        controller = self._new_controller()

        output = self._step(controller, 0.01, 0.0)

        self.assertTrue(controller.active)
        self.assertEqual(output.phase, DirectForcePhase.CONTINUOUS)

    def test_zero_force_immediately_commands_closing(self):
        controller = self._new_controller()

        output = self._step(controller, 0.01, 0.0)

        self.assertGreater(output.close_speed_pct_s, 0.0)
        self.assertLess(output.reference_opening_pct, 80.0)
        self.assertEqual(
            output.motor_torque_limit_nm,
            self.force_config.motor_torque_limit_nm,
        )

    def test_rising_force_continuously_brakes_without_phase_change(self):
        controller = self._new_controller()
        free = self._step(controller, 0.01, 0.0)
        faster = self._step(controller, 0.02, 0.0, opening=79.9)
        touching = self._step(controller, 0.03, 0.15, opening=79.7)

        self.assertGreater(faster.close_speed_pct_s, free.close_speed_pct_s)
        self.assertLess(touching.close_speed_pct_s, faster.close_speed_pct_s)
        self.assertEqual(touching.phase, DirectForcePhase.CONTINUOUS)

    def test_force_above_target_commands_opening_without_failure(self):
        controller = self._new_controller()

        output = self._step(controller, 0.01, 0.6)

        self.assertLess(output.close_speed_pct_s, 0.0)
        self.assertGreater(output.reference_opening_pct, 80.0)
        self.assertTrue(controller.active)

    def test_removed_object_resumes_closing_on_next_frame(self):
        controller = self._new_controller()
        opening = self._step(controller, 0.01, 0.6)
        removed = self._step(controller, 0.02, 0.0, opening=80.1)

        self.assertLess(opening.close_speed_pct_s, 0.0)
        self.assertGreater(removed.close_speed_pct_s, 0.0)
        self.assertEqual(removed.phase, DirectForcePhase.CONTINUOUS)

    def test_asymmetric_contact_is_diagnostic_not_an_abort_gate(self):
        controller = self._new_controller()
        self._step(controller, 0.01, 0.6, 0.0)
        self._step(controller, 0.02, 0.6, 0.0)
        output = self._step(controller, 0.04, 0.6, 0.0)

        self.assertAlmostEqual(output.control_force_n, 0.3)
        self.assertTrue(output.force_reached)

    def test_force_reached_only_affects_result_reporting(self):
        controller = self._new_controller()
        self._step(controller, 0.01, 0.3)
        self._step(controller, 0.02, 0.3)
        reached = self._step(controller, 0.04, 0.3)

        self.assertTrue(reached.force_reached)
        self.assertEqual(reached.contact_cycle, 1)
        after = self._step(controller, 0.05, 0.5)
        self.assertTrue(controller.active)
        self.assertLess(after.close_speed_pct_s, 0.0)

    def test_target_can_change_without_restarting_controller(self):
        controller = self._new_controller()
        controller.set_force(0.5)

        output = self._step(controller, 0.01, 0.3)

        self.assertEqual(controller.command.target_force_n, 0.5)
        self.assertGreater(output.close_speed_pct_s, 0.0)

    def test_slip_continuously_raises_target_with_configured_multiplier(self):
        controller = DirectForceController(self.force_config, self.safety)
        controller.start(
            DirectForceGraspCommand(
                target_force_n=0.3,
                timeout_s=5.0,
                adaptive_slip=True,
            ),
            actual_opening_pct=80.0,
            now_s=0.0,
        )

        output = self._step(
            controller,
            0.1,
            0.3,
            slip_probability=1.0,
        )

        self.assertGreater(output.adaptive_force_n, 0.3)
        self.assertLessEqual(output.adaptive_force_n, 0.6)

    def test_calibrated_mechanical_limits_block_outward_or_inward_motion(self):
        at_closed = self._new_controller(opening=0.0)
        close_output = self._step(at_closed, 0.01, 0.0, opening=0.0)
        self.assertEqual(close_output.close_speed_pct_s, 0.0)
        self.assertEqual(close_output.reference_opening_pct, 0.0)

        at_open = self._new_controller(opening=100.0)
        open_output = self._step(at_open, 0.01, 0.6, opening=100.0)
        self.assertEqual(open_output.close_speed_pct_s, 0.0)
        self.assertEqual(open_output.reference_opening_pct, 100.0)

    def test_large_frame_gap_fails_through_sensor_watchdog(self):
        controller = self._new_controller()

        with self.assertRaisesRegex(TactileControlError, "interval is too large"):
            self._step(controller, 0.21, 0.0)

    def test_command_requires_only_positive_target_and_timeout(self):
        with self.assertRaisesRegex(ValueError, "target_force_n"):
            DirectForceGraspCommand(target_force_n=0.0, timeout_s=1.0)
        with self.assertRaisesRegex(ValueError, "timeout_s"):
            DirectForceGraspCommand(target_force_n=0.3, timeout_s=0.0)

    def test_configuration_rejects_only_invalid_continuous_parameters(self):
        with self.assertRaisesRegex(ValueError, "max_close_speed_pct_s"):
            DirectForceControllerConfig(max_close_speed_pct_s=101.0)
        with self.assertRaisesRegex(ValueError, "slip_target_multiplier"):
            DirectForceControllerConfig(slip_target_multiplier=0.9)


if __name__ == "__main__":
    unittest.main()
