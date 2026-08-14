import unittest

from dm_tactile import (
    ContinuousTactileController,
    TactileControlError,
    TactileControllerConfig,
    TactileGraspCommand,
    TactileObservation,
)


def observation(
    sensor_id: str,
    force_n: float,
    contact: float,
    *,
    slip: float = 0.0,
    penetration_mm: float | None = None,
    instant_force_n: float | None = None,
) -> TactileObservation:
    return TactileObservation(
        sensor_id=sensor_id,
        frame_seq=0,
        host_timestamp_ns=1,
        sensor_timestamp_s=1.0,
        normal_force_n=force_n,
        shear_force_n=0.0,
        penetration_mm=penetration_mm,
        contact_confidence=contact,
        slip_probability=slip,
        instant_normal_force_n=instant_force_n,
    )


class ContinuousTactileControllerTests(unittest.TestCase):
    def setUp(self):
        self.config = TactileControllerConfig(
            force_stable_time_s=0.03,
            force_tolerance_n=0.1,
            minimum_opening_pct=2.0,
            verified_max_close_speed_pct_s=60.0,
        )
        self.command = TactileGraspCommand(
            target_opening_pct=20.0,
            target_force_n=2.0,
            max_force_n=4.0,
            max_close_speed_pct_s=60.0,
            timeout_s=5.0,
        )

    def make_controller(self):
        controller = ContinuousTactileController(self.config)
        controller.start(self.command, actual_opening_pct=100.0, now_s=0.0)
        return controller

    def test_free_space_accelerates_continuously_toward_position_target(self):
        controller = self.make_controller()

        first = controller.update(
            observation("LEFT", 0.0, 0.0),
            observation("RIGHT", 0.0, 0.0),
            actual_opening_pct=100.0,
            now_s=0.01,
        )
        second = controller.update(
            observation("LEFT", 0.0, 0.0),
            observation("RIGHT", 0.0, 0.0),
            actual_opening_pct=99.97,
            now_s=0.02,
        )

        self.assertGreater(first.close_speed_pct_s, 0)
        self.assertGreater(second.close_speed_pct_s, first.close_speed_pct_s)
        self.assertLessEqual(
            second.close_speed_pct_s - first.close_speed_pct_s,
            self.config.max_acceleration_pct_s2 * 0.01 + 1e-9,
        )
        self.assertLess(second.reference_opening_pct, first.reference_opening_pct)

    def test_contact_weight_continuously_reduces_speed_envelope(self):
        controller = self.make_controller()
        now = 0.0
        opening = 100.0
        speeds = []
        for contact in (0.0, 0.25, 0.5, 0.75, 1.0):
            now += 0.05
            output = controller.update(
                observation("LEFT", contact * 0.2, contact),
                observation("RIGHT", contact * 0.2, contact),
                actual_opening_pct=opening,
                now_s=now,
            )
            speeds.append(output.close_speed_pct_s)
            opening -= max(0.0, output.close_speed_pct_s) * 0.05

        self.assertLessEqual(speeds[-1], self.config.contact_speed_max_pct_s + 1e-9)
        self.assertTrue(
            all(
                -self.config.max_safety_deceleration_pct_s2 * 0.05 - 1e-9
                <= b - a
                <= self.config.max_acceleration_pct_s2 * 0.05 + 1e-9
                for a, b in zip(speeds, speeds[1:])
            )
        )

    def test_one_sided_contact_uses_safe_force_not_average(self):
        controller = self.make_controller()

        output = controller.update(
            observation("LEFT", 3.0, 1.0),
            observation("RIGHT", 0.0, 0.0),
            actual_opening_pct=50.0,
            now_s=0.02,
        )

        self.assertAlmostEqual(output.control_force_n, 3.0)
        self.assertLessEqual(output.close_speed_pct_s, 0.0)

    def test_overforce_forces_opening_retreat(self):
        controller = self.make_controller()

        output = controller.update(
            observation("LEFT", 4.5, 1.0),
            observation("RIGHT", 4.4, 1.0),
            actual_opening_pct=45.0,
            now_s=0.02,
        )

        self.assertLess(output.close_speed_pct_s, 0.0)
        self.assertTrue(output.constraint_active)

    def test_complete_admittance_has_fast_spring_and_slow_integral_branches(self):
        config = TactileControllerConfig(
            admittance_mass=0.005,
            admittance_damping=0.07,
            admittance_stiffness_n_per_pct=0.25,
            force_integral_gain_pct_s_per_n=6.0,
            force_integral_max_speed_pct_s=6.0,
            verified_max_close_speed_pct_s=20.0,
        )
        controller = ContinuousTactileController(config)
        command = TactileGraspCommand(
            target_opening_pct=20.0,
            target_force_n=2.0,
            max_force_n=4.0,
            max_close_speed_pct_s=20.0,
            timeout_s=5.0,
        )
        controller.start(command, actual_opening_pct=45.0, now_s=0.0)

        output = controller.update(
            observation("LEFT", 3.0, 1.0),
            observation("RIGHT", 3.0, 1.0),
            actual_opening_pct=45.0,
            now_s=0.01,
        )

        self.assertLess(output.elastic_displacement_pct, 0.0)
        self.assertLess(output.elastic_velocity_pct_s, 0.0)
        self.assertLess(output.force_integral_velocity_pct_s, 0.0)
        self.assertLess(output.close_speed_pct_s, 0.0)

    def test_virtual_spring_returns_after_external_force_is_removed(self):
        config = TactileControllerConfig(
            admittance_mass=0.005,
            admittance_damping=0.07,
            admittance_stiffness_n_per_pct=0.25,
            force_integral_gain_pct_s_per_n=6.0,
            verified_max_close_speed_pct_s=20.0,
        )
        controller = ContinuousTactileController(config)
        command = TactileGraspCommand(
            target_opening_pct=20.0,
            target_force_n=2.0,
            max_force_n=4.0,
            max_close_speed_pct_s=20.0,
            timeout_s=5.0,
        )
        controller.start(command, actual_opening_pct=45.0, now_s=0.0)
        opening = 45.0
        for index in range(30):
            output = controller.update(
                observation("LEFT", 3.0, 1.0),
                observation("RIGHT", 3.0, 1.0),
                actual_opening_pct=opening,
                now_s=(index + 1) * 0.01,
            )
            opening -= output.close_speed_pct_s * 0.01
        displaced = output.elastic_displacement_pct

        returning = False
        for index in range(30, 100):
            output = controller.update(
                observation("LEFT", 2.0, 1.0),
                observation("RIGHT", 2.0, 1.0),
                actual_opening_pct=opening,
                now_s=(index + 1) * 0.01,
            )
            opening -= output.close_speed_pct_s * 0.01
            returning = returning or output.elastic_velocity_pct_s > 0.0

        self.assertTrue(returning)
        self.assertGreater(output.elastic_displacement_pct, displaced)

    def test_force_integral_branch_does_not_wind_up_without_contact(self):
        controller = self.make_controller()

        output = controller.update(
            observation("LEFT", 0.0, 0.0),
            observation("RIGHT", 0.0, 0.0),
            actual_opening_pct=100.0,
            now_s=0.01,
        )

        self.assertEqual(output.elastic_displacement_pct, 0.0)
        self.assertEqual(output.force_integral_velocity_pct_s, 0.0)

    def test_instant_force_bypasses_tracking_filter_for_hard_limit(self):
        controller = self.make_controller()

        output = controller.update(
            observation("LEFT", 1.0, 1.0, instant_force_n=4.5),
            observation("RIGHT", 1.0, 1.0, instant_force_n=4.4),
            actual_opening_pct=45.0,
            now_s=0.02,
        )

        self.assertLess(output.close_speed_pct_s, 0.0)
        self.assertTrue(output.constraint_active)

    def test_force_reached_requires_both_contact_and_stable_time(self):
        controller = self.make_controller()
        outputs = []
        for now in (0.01, 0.03, 0.05):
            outputs.append(
                controller.update(
                    observation("LEFT", 2.0, 1.0),
                    observation("RIGHT", 2.0, 1.0),
                    actual_opening_pct=45.0,
                    now_s=now,
                )
            )

        self.assertFalse(outputs[0].force_reached)
        self.assertTrue(outputs[-1].force_reached)

    def test_position_target_without_contact_reports_position_reached(self):
        controller = self.make_controller()

        output = controller.update(
            observation("LEFT", 0.0, 0.0),
            observation("RIGHT", 0.0, 0.0),
            actual_opening_pct=20.2,
            now_s=0.02,
        )

        self.assertTrue(output.position_reached)
        self.assertFalse(output.force_reached)

    def test_slip_increases_force_target_continuously(self):
        controller = self.make_controller()

        output = controller.update(
            observation("LEFT", 2.0, 1.0, slip=0.5),
            observation("RIGHT", 2.0, 1.0, slip=0.5),
            actual_opening_pct=45.0,
            now_s=0.1,
        )

        self.assertGreater(output.adaptive_force_n, 2.0)
        self.assertLess(output.adaptive_force_n, 4.0)

    def test_stale_update_is_rejected(self):
        controller = self.make_controller()

        with self.assertRaises(TactileControlError):
            controller.update(
                observation("LEFT", 0.0, 0.0),
                observation("RIGHT", 0.0, 0.0),
                actual_opening_pct=100.0,
                now_s=1.0,
            )

    def test_target_below_tactile_soft_limit_is_rejected(self):
        controller = ContinuousTactileController(self.config)
        command = TactileGraspCommand(
            target_opening_pct=1.0,
            target_force_n=2.0,
            max_force_n=4.0,
            max_close_speed_pct_s=60.0,
            timeout_s=5.0,
        )

        with self.assertRaises(TactileControlError):
            controller.start(command, actual_opening_pct=100.0, now_s=0.0)

    def test_unverified_close_speed_is_rejected(self):
        config = TactileControllerConfig(verified_max_close_speed_pct_s=20.0)
        controller = ContinuousTactileController(config)

        with self.assertRaises(TactileControlError):
            controller.start(
                self.command,
                actual_opening_pct=100.0,
                now_s=0.0,
            )

    def test_unverified_force_limit_is_rejected(self):
        controller = ContinuousTactileController(
            TactileControllerConfig(verified_max_force_n=3.0)
        )
        command = TactileGraspCommand(
            target_opening_pct=20.0,
            target_force_n=2.0,
            max_force_n=4.0,
            max_close_speed_pct_s=20.0,
            timeout_s=5.0,
        )

        with self.assertRaises(TactileControlError):
            controller.start(command, actual_opening_pct=100.0, now_s=0.0)

    def test_offline_contact_plants_converge_without_force_limit_violation(self):
        for stiffness_n_per_pct in (0.5, 5.0, 20.0):
            with self.subTest(stiffness=stiffness_n_per_pct):
                config = TactileControllerConfig(
                    verified_max_close_speed_pct_s=20.0,
                    force_stable_time_s=0.10,
                    force_tolerance_n=0.10,
                )
                controller = ContinuousTactileController(config)
                command = TactileGraspCommand(
                    target_opening_pct=20.0,
                    target_force_n=2.0,
                    max_force_n=4.0,
                    max_close_speed_pct_s=20.0,
                    timeout_s=5.0,
                )
                opening = 100.0
                now_s = 0.0
                peak_force_n = 0.0
                controller.start(command, actual_opening_pct=opening, now_s=now_s)

                for frame_seq in range(500):
                    now_s += 0.01
                    force_n = stiffness_n_per_pct * max(0.0, 50.0 - opening)
                    peak_force_n = max(peak_force_n, force_n)
                    contact = max(0.0, min(1.0, (force_n - 0.03) / 0.12))
                    output = controller.update(
                        observation("LEFT", force_n, contact),
                        observation("RIGHT", force_n, contact),
                        actual_opening_pct=opening,
                        now_s=now_s,
                    )
                    opening -= output.close_speed_pct_s * 0.01
                    if output.force_reached:
                        break

                self.assertTrue(output.force_reached)
                self.assertLess(peak_force_n, command.max_force_n)


if __name__ == "__main__":
    unittest.main()
