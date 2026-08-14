import math
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from dm_tactile.r0_identification import (
    FirstOrderDeadTimeFit,
    adapt_search_torque,
    advance_closing_reference,
    bilateral_contact_frame,
    bilateral_force_ratio,
    bilateral_preload_reached,
    calculate_bounded_probe_kp,
    calculate_contact_search_kp,
    calculate_force_plant_excitation_nm,
    calculate_safe_contact_speed,
    calculate_search_braking_kd,
    choose_motor_kd,
    closing_torque_from_state,
    contact_search_speed,
    estimate_contact_stiffness,
    estimate_noise,
    estimate_resolution,
    fit_first_order_dead_time,
    fit_transmission,
    imc_pi_gains,
    quantize_closing_torque,
    quantize_symmetric,
    score_kd_response,
    torque_lsb_nm,
)
from scripts.identify_rack_pinion_r0 import (
    contact_search_overspeed_requires_abort,
    load_resume_report,
    load_static_samples_for_resume,
    resolve_gripper_calibration,
)


class R0IdentificationTests(unittest.TestCase):
    def test_contact_search_allows_short_backlash_overspeed(self):
        self.assertFalse(
            contact_search_overspeed_requires_abort(3.11, 3.0, 0.05, 0.15)
        )

    def test_contact_search_stops_sustained_or_large_overspeed(self):
        self.assertTrue(
            contact_search_overspeed_requires_abort(3.11, 3.0, 0.15, 0.20)
        )
        self.assertTrue(
            contact_search_overspeed_requires_abort(55.0, 3.0, 0.02, 0.75)
        )
        self.assertFalse(
            contact_search_overspeed_requires_abort(2.99, 3.0, 1.0, 10.0)
        )

    def test_explicit_gripper_calibration_is_validated(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "gripper_calibration.json"
            path.write_text(
                json.dumps(
                    {
                        "angle_close": 0.0,
                        "angle_open": 7.77,
                        "stroke_mm": 51.0,
                    }
                ),
                encoding="utf-8",
            )
            selected, values = resolve_gripper_calibration(path)

        self.assertEqual(selected, path.resolve())
        self.assertEqual(values["angle_open"], 7.77)
        self.assertEqual(values["stroke_mm"], 51.0)

    def test_gripper_calibration_allows_missing_stroke(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "gripper_calibration.json"
            path.write_text(
                json.dumps(
                    {
                        "angle_close": 0.0,
                        "angle_open": 7.77,
                        "stroke_mm": None,
                    }
                ),
                encoding="utf-8",
            )
            selected, values = resolve_gripper_calibration(path)

        self.assertEqual(selected, path.resolve())
        self.assertIsNone(values["stroke_mm"])

    def test_resume_report_requires_serials_results_and_passed_gates(self):
        with tempfile.TemporaryDirectory() as directory:
            report = Path(directory) / "report.json"
            report.write_text(
                json.dumps(
                    {
                        "hardware": {
                            "left_xense_serial": "LEFT",
                            "right_xense_serial": "RIGHT",
                        },
                        "gates": {
                            "unloaded_noise": True,
                            "bidirectional_breakaway": True,
                        },
                        "results": {
                            "left_noise": {"sigma_n": 0.001},
                            "right_noise": {"sigma_n": 0.001},
                            "breakaway": {
                                "close_nm": [0.1],
                                "open_nm": [0.1],
                            },
                        },
                    }
                ),
                encoding="utf-8",
            )

            selected, loaded = load_resume_report(
                report,
                start_step=3,
                left_serial="LEFT",
                right_serial="RIGHT",
            )

        self.assertEqual(selected, report.resolve())
        self.assertEqual(loaded["results"]["breakaway"]["close_nm"], [0.1])

    def test_step5_resume_recovers_static_loading_cycles(self):
        with tempfile.TemporaryDirectory() as directory:
            report_path = Path(directory) / "report.json"
            report_path.write_text("{}", encoding="utf-8")
            rows = [
                "stage,cycle,opening_pct,peak_normal_force_n,left_force_n,right_force_n,mean_force_n,command_applied_nm",
                "static_contact_capture,0,35.0,0.1,0.1,0.1,0.1,0.2",
                "static_loading,0,34.9,0.2,0.2,0.2,0.2,0.22",
                "static_loading,0,34.8,0.3,0.3,0.3,0.3,0.22",
                "static_contact_capture,1,35.2,0.1,0.1,0.1,0.1,0.2",
                "static_loading,1,35.1,0.2,0.2,0.2,0.2,0.22",
                "static_loading,1,35.0,0.3,0.3,0.3,0.3,0.22",
            ]
            (Path(directory) / "samples.csv").write_text(
                "\n".join(rows) + "\n",
                encoding="utf-8",
            )

            stable, openings = load_static_samples_for_resume(
                report_path,
                contact_on_n=0.005,
            )

        self.assertEqual(len(stable), 2)
        self.assertEqual(openings, [35.0, 35.2])

    def test_contact_reference_advances_at_requested_rate(self):
        reference = 94.0
        for _ in range(50):
            reference = advance_closing_reference(
                reference,
                close_speed_pct_s=2.0,
                elapsed_s=0.02,
                minimum_opening_pct=2.0,
            )

        self.assertAlmostEqual(reference, 92.0)
        self.assertEqual(
            advance_closing_reference(
                2.01,
                close_speed_pct_s=2.0,
                elapsed_s=1.0,
                minimum_opening_pct=2.0,
            ),
            2.0,
        )

    def test_bilateral_force_ratio_detects_bad_alignment(self):
        self.assertAlmostEqual(bilateral_force_ratio(0.03, 0.18), 1.0 / 6.0)
        self.assertAlmostEqual(bilateral_force_ratio(0.15, 0.18), 5.0 / 6.0)

    def test_bilateral_contact_requires_both_sensors_in_same_frame(self):
        thresholds = {"left_on_n": 0.001, "right_on_n": 0.002}
        self.assertFalse(bilateral_contact_frame(0.01, 0.0019, **thresholds))
        self.assertFalse(bilateral_contact_frame(0.0009, 0.02, **thresholds))
        self.assertTrue(bilateral_contact_frame(0.001, 0.002, **thresholds))

    def test_single_contact_does_not_reduce_search_speed(self):
        self.assertEqual(
            contact_search_speed(
                20.0,
                0.25,
                bilateral_contact_seen=False,
                bilateral_contact_now=False,
            ),
            20.0,
        )
        self.assertEqual(
            contact_search_speed(
                20.0,
                0.25,
                bilateral_contact_seen=False,
                bilateral_contact_now=True,
            ),
            0.25,
        )
        self.assertEqual(
            contact_search_speed(
                20.0,
                0.25,
                bilateral_contact_seen=True,
                bilateral_contact_now=False,
            ),
            0.25,
        )

    def test_preload_requires_each_pad_to_reach_target(self):
        self.assertFalse(
            bilateral_preload_reached(0.19, 0.01, target_per_pad_n=0.10)
        )
        self.assertTrue(
            bilateral_preload_reached(0.11, 0.10, target_per_pad_n=0.10)
        )

    def test_contact_search_gain_overcomes_measured_breakaway(self):
        kp, torque = calculate_contact_search_kp(
            maximum_close_breakaway_nm=0.18,
            calibrated_travel_rad=4.45,
        )

        self.assertAlmostEqual(kp, 1.35 * 0.18 / (0.02 * 4.45))
        self.assertGreater(torque, 0.18)
        self.assertLessEqual(kp, 5.0)

    def test_search_braking_kd_reverses_torque_at_speed_limit(self):
        torque_cap = 0.25
        travel = 4.45
        speed_limit = 6.0
        kd = calculate_search_braking_kd(
            contact_torque_cap_nm=torque_cap,
            calibrated_travel_rad=travel,
            speed_limit_pct_s=speed_limit,
        )

        limit_velocity = travel * speed_limit / 100.0
        self.assertGreater(kd * limit_velocity, torque_cap)
        self.assertLessEqual(kd, 5.0)

    def test_position_probe_gain_respects_contact_torque_cap(self):
        torque_cap = 0.25
        travel = 4.45
        speed = 2.0
        kd = calculate_search_braking_kd(
            contact_torque_cap_nm=torque_cap,
            calibrated_travel_rad=travel,
            speed_limit_pct_s=3.0 * speed,
        )
        kp, velocity_assist = calculate_bounded_probe_kp(
            contact_torque_cap_nm=torque_cap,
            calibrated_travel_rad=travel,
            kd=kd,
            close_speed_pct_s=speed,
        )

        full_lead_effort = kp * 0.02 * travel + velocity_assist
        self.assertAlmostEqual(full_lead_effort, 0.98 * torque_cap)
        self.assertLess(full_lead_effort, torque_cap)
        self.assertGreater(full_lead_effort, 0.20)

    def test_search_torque_rises_when_stuck_and_falls_when_too_fast(self):
        common = {
            "target_close_speed_pct_s": 2.0,
            "elapsed_s": 0.02,
            "maximum_torque_nm": 0.20,
            "rise_rate_nm_s": 0.08,
            "fall_rate_nm_s": 0.50,
        }
        rising = adapt_search_torque(
            0.10,
            measured_close_speed_pct_s=0.0,
            **common,
        )
        holding = adapt_search_torque(
            0.10,
            measured_close_speed_pct_s=2.0,
            **common,
        )
        falling = adapt_search_torque(
            0.10,
            measured_close_speed_pct_s=7.0,
            **common,
        )

        self.assertAlmostEqual(rising, 0.1016)
        self.assertAlmostEqual(holding, 0.10)
        self.assertAlmostEqual(falling, 0.09)

    def test_closing_torque_accepts_new_and_legacy_motor_state(self):
        self.assertEqual(
            closing_torque_from_state(
                {"closing_torque": 0.25, "torque": -9.0},
                open_direction=1.0,
            ),
            0.25,
        )
        self.assertEqual(
            closing_torque_from_state(
                {"torque": -0.25},
                open_direction=1.0,
            ),
            0.25,
        )
        self.assertEqual(
            closing_torque_from_state(
                {"torque": 0.25},
                open_direction=-1.0,
            ),
            0.25,
        )

    def test_dm4310_torque_quantization_matches_12_bit_range(self):
        lsb = torque_lsb_nm(10.0)

        self.assertAlmostEqual(lsb, 20.0 / 4095.0)
        self.assertAlmostEqual(quantize_symmetric(0.0, 10.0), -0.5 * lsb)
        self.assertAlmostEqual(
            quantize_closing_torque(0.0, tmax_nm=10.0, open_direction=1.0),
            0.5 * lsb,
        )

    def test_noise_thresholds_use_robust_spread_and_upper_percentiles(self):
        rng = np.random.default_rng(7)
        values = rng.normal(0.0, 0.01, 500)
        values[0] = 0.20

        estimate = estimate_noise(values)

        self.assertGreater(estimate.contact_on_n, estimate.contact_off_n)
        self.assertLess(estimate.sigma_n, 0.02)
        self.assertGreaterEqual(
            estimate.contact_on_n - estimate.baseline_n,
            estimate.p999_n,
        )

    def test_transmission_fit_recovers_offset_and_slope_with_outlier(self):
        force = np.linspace(0.05, 1.5, 80)
        torque = 0.012 + 0.018 * force
        torque += np.random.default_rng(3).normal(0.0, 0.0003, force.size)
        torque[10] += 0.04

        fit = fit_transmission(force, torque, minimum_force_n=0.05)

        self.assertAlmostEqual(fit.offset_nm, 0.012, delta=0.001)
        self.assertAlmostEqual(fit.slope_nm_per_n, 0.018, delta=0.001)
        self.assertGreater(fit.r_squared, 0.95)

    def test_resolution_normalizes_observed_step_to_one_torque_code(self):
        levels = {
            0.01: [0.20, 0.21, 0.19, 0.20],
            0.02: [0.59, 0.61, 0.60, 0.60],
            0.03: [1.00, 0.99, 1.01, 1.00],
        }

        result = estimate_resolution(
            levels,
            torque_lsb=0.005,
            slope_nm_per_n=0.0125,
            baseline_sigma_n=0.005,
        )

        self.assertAlmostEqual(result.theoretical_force_lsb_n, 0.4)
        self.assertAlmostEqual(result.observed_step_n, 0.2, delta=0.01)
        self.assertGreaterEqual(result.minimum_target_force_n, result.observed_step_n)

    def test_resolution_separates_cycle_offset_from_short_term_noise(self):
        levels = {
            0.01: [0.19, 0.20, 0.21, 0.49, 0.50, 0.51],
            0.02: [0.29, 0.30, 0.31, 0.59, 0.60, 0.61],
        }
        plateaus = [
            [0.19, 0.20, 0.21],
            [0.49, 0.50, 0.51],
            [0.29, 0.30, 0.31],
            [0.59, 0.60, 0.61],
        ]

        result = estimate_resolution(
            levels,
            torque_lsb=0.001,
            slope_nm_per_n=0.01,
            baseline_sigma_n=0.001,
            individual_plateaus=plateaus,
        )

        self.assertAlmostEqual(result.plateau_noise_n, 0.01)
        self.assertGreater(result.open_loop_cycle_variation_n, 0.25)
        self.assertLess(result.minimum_target_force_n, 0.15)

    def test_selects_lowest_passing_motor_kd(self):
        rng = np.random.default_rng(8)
        bad = score_kd_response(
            0.0,
            0.8 + 0.12 * np.sin(np.linspace(0, 12 * math.pi, 120)),
            0.2 * np.sin(np.linspace(0, 12 * math.pi, 120)),
            target_force_n=0.8,
            noise_sigma_n=0.005,
        )
        good_force = 0.8 + rng.normal(0.0, 0.003, 120)
        good_velocity = rng.normal(0.0, 0.003, 120)
        good_low = score_kd_response(
            0.05,
            good_force,
            good_velocity,
            target_force_n=0.8,
            noise_sigma_n=0.005,
        )
        good_high = score_kd_response(
            0.10,
            good_force,
            good_velocity,
            target_force_n=0.8,
            noise_sigma_n=0.005,
        )

        selected = choose_motor_kd([good_high, bad, good_low])

        self.assertFalse(bad.passed)
        self.assertTrue(good_low.passed)
        self.assertEqual(selected.kd, 0.05)

    def test_kd_score_ignores_one_code_zero_speed_dither(self):
        force = np.full(120, 0.2)
        quantized_zero = np.resize(np.array([-0.007326, 0.007326]), 120)

        score = score_kd_response(
            0.05,
            force,
            quantized_zero,
            target_force_n=0.2,
            noise_sigma_n=0.001,
        )

        self.assertEqual(score.velocity_sign_changes, 0)
        self.assertTrue(score.passed)

    def test_fopdt_and_imc_gain_estimation(self):
        sample_period = 0.01
        time_values = np.arange(0.0, 2.5, sample_period)
        step_time = 0.5
        delay = 0.08
        time_constant = 0.25
        baseline = 0.4
        delta_force = 0.5
        force = np.full_like(time_values, baseline)
        active = time_values >= step_time + delay
        force[active] += delta_force * (
            1.0
            - np.exp(
                -(time_values[active] - step_time - delay) / time_constant
            )
        )

        model = fit_first_order_dead_time(
            time_values,
            force,
            step_time_s=step_time,
            torque_before_nm=0.02,
            torque_after_nm=0.03,
            noise_sigma_n=0.001,
        )
        gains = imc_pi_gains(
            model,
            sample_period_s=sample_period,
            integral_torque_fraction=0.3,
            max_close_torque_nm=0.1,
        )

        self.assertAlmostEqual(model.gain_n_per_nm, 50.0, delta=1.0)
        self.assertAlmostEqual(model.delay_s, delay, delta=0.03)
        self.assertAlmostEqual(model.time_constant_s, time_constant, delta=0.04)
        self.assertGreater(gains.kp_nm_per_n, 0.0)
        self.assertGreater(gains.ki_nm_per_ns, 0.0)
        self.assertGreater(gains.integral_limit_ns, 0.0)

    def test_force_plant_excitation_exceeds_one_noisy_torque_code(self):
        excitation = calculate_force_plant_excitation_nm(
            slope_nm_per_n=0.4535,
            verified_force_range_n=0.8,
            minimum_target_force_n=0.049,
            noise_sigma_n=0.00002,
            torque_lsb_nm=0.004884,
        )

        self.assertAlmostEqual(excitation, 0.4535 * 0.098, places=6)
        self.assertGreater(excitation, 4.0 * 0.004884)

    def test_fopdt_rejects_force_response_opposite_to_torque_step(self):
        time_values = np.arange(0.0, 2.5, 0.01)
        force = np.full_like(time_values, 0.5)
        force[time_values >= 0.5] = 0.45

        with self.assertRaisesRegex(ValueError, "direction"):
            fit_first_order_dead_time(
                time_values,
                force,
                step_time_s=0.5,
                torque_before_nm=0.2,
                torque_after_nm=0.25,
                noise_sigma_n=0.001,
            )

    def test_contact_stiffness_and_safe_speed_are_conservative(self):
        opening = np.linspace(20.0, 19.8, 30)
        force = 10.0 * (20.0 - opening)
        stiffness = estimate_contact_stiffness(
            opening,
            force,
            contact_opening_position=20.0,
            minimum_force_n=0.05,
        )
        speed = calculate_safe_contact_speed(
            stiffness_n_per_pct=stiffness,
            delay_p99_s=0.08,
            braking_deceleration_pct_s2=100.0,
            touch_force_n=0.1,
            peak_force_limit_n=1.0,
            empirical_passing_speed_pct_s=2.0,
        )

        self.assertAlmostEqual(stiffness, 10.0, delta=0.01)
        self.assertGreater(speed.calculated_pct_s, 0.0)
        self.assertLessEqual(speed.verified_pct_s, 0.8 * speed.empirical_pct_s)

    def test_imc_rejects_negative_plant_gain(self):
        model = FirstOrderDeadTimeFit(
            gain_n_per_nm=-1.0,
            delay_s=0.1,
            time_constant_s=0.2,
            baseline_force_n=0.5,
            final_force_n=0.4,
            torque_step_nm=0.01,
        )

        with self.assertRaisesRegex(ValueError, "gain"):
            imc_pi_gains(
                model,
                sample_period_s=0.02,
                integral_torque_fraction=0.3,
                max_close_torque_nm=0.1,
            )


if __name__ == "__main__":
    unittest.main()
