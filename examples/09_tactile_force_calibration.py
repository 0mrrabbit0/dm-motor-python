#!/usr/bin/env python3
"""Self-calibrate two Xense sensors without driving the DM motor."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

from dm_gripper import (
    SynchronizedTactileReader,
    TactileOutput,
    XenseSensor,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Run Xense no-contact calibration and record the unloaded baseline. "
            "An optional response test can check the normal axis/direction. This "
            "tool never opens the DM motor."
        )
    )
    parser.add_argument("--left", required=True, help="left Xense serial number")
    parser.add_argument("--right", required=True, help="right Xense serial number")
    parser.add_argument(
        "--response-test",
        action="store_true",
        help="add a guided light-press axis/direction check",
    )
    parser.add_argument(
        "--known-force",
        type=float,
        default=None,
        help=(
            "optional measured normal load in N for metrology refinement; "
            "omit to use the factory-calibrated Xense force scale"
        ),
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("tactile_control.json"),
        help="output JSON path",
    )
    parser.add_argument("--samples", type=int, default=120, help="frames per stage")
    parser.add_argument(
        "--verified-max-speed",
        type=float,
        default=5.0,
        help="initial allowed closing speed in %%/s; keep conservative",
    )
    parser.add_argument(
        "--max-force",
        type=float,
        default=4.0,
        help="initial tactile controller force limit in N (default: 4.0)",
    )
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="replace an existing output file",
    )
    return parser.parse_args()


def _capture(reader: SynchronizedTactileReader, samples: int):
    left_force = []
    right_force = []
    left_depth_summary = []
    right_depth_summary = []
    for index in range(samples):
        pair = reader.read_pair(timeout_s=1.0)
        left_force.append(np.asarray(pair.left.force_resultant, dtype=np.float64)[:3])
        right_force.append(np.asarray(pair.right.force_resultant, dtype=np.float64)[:3])
        for sample, summaries in (
            (pair.left, left_depth_summary),
            (pair.right, right_depth_summary),
        ):
            depth = np.asarray(sample.depth, dtype=np.float64)
            # Only these three scalar statistics are used during calibration.
            # Keeping full 700x400 depth frames for every sample would consume
            # more than a gigabyte at the default sample count.
            summaries.append(
                (
                    float(np.median(depth)),
                    float(np.percentile(depth, 2)),
                    float(np.percentile(depth, 98)),
                )
            )
        if (index + 1) % 20 == 0 or index + 1 == samples:
            print(f"  captured {index + 1}/{samples}", end="\r", flush=True)
    print()
    return (
        np.stack(left_force),
        np.stack(right_force),
        np.asarray(left_depth_summary, dtype=np.float64),
        np.asarray(right_depth_summary, dtype=np.float64),
    )


def _calibration(
    serial: str,
    unloaded_force: np.ndarray,
    loaded_force: np.ndarray,
    unloaded_depth: np.ndarray,
    loaded_depth: np.ndarray,
    known_force_n: float | None,
) -> dict:
    bias = np.mean(unloaded_force, axis=0)
    loaded_mean = np.mean(loaded_force, axis=0)
    delta = loaded_mean - bias
    noise = np.std(unloaded_force, axis=0, ddof=1)
    normal_axis = int(np.argmax(np.abs(delta)))
    response = float(delta[normal_axis])
    minimum_response = max(1e-6, 8.0 * float(noise[normal_axis]))
    if abs(response) <= minimum_response:
        raise RuntimeError(
            f"{serial}: press response is too small on every axis "
            f"(delta={delta.tolist()}, noise={noise.tolist()}); press the centre "
            "of this sensor normally, hold it steady, and retry"
        )

    # ForceResultant is already reconstructed with the calibration bundled for
    # this Xense serial number. The normal press is therefore used to identify
    # the compression axis and sign, not to invent a second force scale. A
    # measured reference force remains available as an optional scale check.
    magnitude_scale = (
        1.0 if known_force_n is None else known_force_n / abs(response)
    )
    scale = np.full(3, magnitude_scale, dtype=np.float64)
    scale[normal_axis] = math.copysign(magnitude_scale, response)

    positive_depth_response = float(
        np.mean(loaded_depth[:, 2]) - np.mean(unloaded_depth[:, 2])
    )
    negative_depth_response = float(
        np.mean(unloaded_depth[:, 1]) - np.mean(loaded_depth[:, 1])
    )
    depth_sign = 1.0 if positive_depth_response >= negative_depth_response else -1.0
    percentile_column = 2 if depth_sign > 0 else 1
    depth_zero = float(np.mean(unloaded_depth[:, percentile_column]))

    snr = abs(response) / max(float(noise[normal_axis]), 1e-12)
    compression = response * scale[normal_axis]
    scale_source = "factory" if known_force_n is None else "known_load"
    print(
        f"{serial}: normal_axis={normal_axis}, response={response:+.6f}, "
        f"sign={'+' if scale[normal_axis] > 0 else '-'}, SNR={snr:.1f}, "
        f"compression={compression:.3f} N, scale={scale_source}"
    )
    result = {
        "serial_number": serial,
        "validated": True,
        "normal_axis": normal_axis,
        "force_bias_raw": bias.tolist(),
        "force_scale_n_per_raw": scale.tolist(),
        "normal_force_absolute": False,
        "depth_zero_raw": depth_zero,
        "depth_sign": depth_sign,
        "depth_scale_mm_per_raw": 1.0,
        "calibration_method": (
            "xense_no_contact_and_response_test"
            if known_force_n is None
            else "xense_no_contact_and_known_load"
        ),
    }
    if known_force_n is not None:
        result["reference_force_n"] = known_force_n
    return result


def _factory_calibration(
    serial: str,
    unloaded_force: np.ndarray,
    unloaded_depth: np.ndarray,
) -> dict:
    """Build control mapping from Xense's serial-bound factory force result."""
    if unloaded_force.ndim != 2 or unloaded_force.shape[1] != 3:
        raise RuntimeError(f"{serial}: invalid ForceResultant baseline shape")
    if unloaded_depth.ndim != 2 or unloaded_depth.shape[1] != 3:
        raise RuntimeError(f"{serial}: invalid depth baseline shape")
    if not np.isfinite(unloaded_force).all() or not np.isfinite(unloaded_depth).all():
        raise RuntimeError(f"{serial}: non-finite values in no-contact baseline")

    bias = np.mean(unloaded_force, axis=0)
    noise = np.std(unloaded_force, axis=0, ddof=1)
    depth_zero = float(np.mean(unloaded_depth[:, 2]))
    print(
        f"{serial}: Xense no-contact calibration OK; normal_axis=2, "
        f"bias={bias.tolist()}, noise={noise.tolist()}"
    )
    return {
        "serial_number": serial,
        "validated": True,
        "normal_axis": 2,
        "force_bias_raw": bias.tolist(),
        "force_scale_n_per_raw": [1.0, 1.0, 1.0],
        # Compression direction can differ when the two locally calibrated
        # sensors are mounted face-to-face. Use magnitude after subtracting
        # the no-contact bias; tactile contact cannot generate tensile force.
        "normal_force_absolute": True,
        "depth_zero_raw": depth_zero,
        "depth_sign": 1.0,
        "depth_scale_mm_per_raw": 1.0,
        "calibration_method": "xense_no_contact_factory_force",
    }


def _confirm(prompt: str) -> None:
    if input(f"\n{prompt}\nPress Enter when ready, or type q to abort: ").strip().lower() == "q":
        raise SystemExit("calibration aborted")


def _warm_up(left: XenseSensor, right: XenseSensor, frames: int = 5) -> None:
    """Discard startup frames before taking the no-contact reference."""
    for _ in range(frames):
        left.read()
        right.read()


def main() -> None:
    args = parse_args()
    if args.known_force is not None:
        if not math.isfinite(args.known_force) or args.known_force <= 0:
            raise SystemExit("--known-force must be positive and finite")
        if args.known_force > 100:
            raise SystemExit(
                "--known-force is measured in newtons, not grams. For example, "
                "4 N is approximately 408 gf. If your reference is 4000 gf, "
                "convert it to approximately 39.2 N before passing it."
            )
    if not math.isfinite(args.max_force) or args.max_force <= 0:
        raise SystemExit("--max-force must be positive and finite")
    if args.known_force is not None and args.max_force > args.known_force:
        raise SystemExit(
            "--max-force must not exceed --known-force when a measured load is used"
        )
    if args.samples < 30:
        raise SystemExit("--samples must be at least 30")
    if not 0 < args.verified_max_speed <= 20:
        raise SystemExit("--verified-max-speed must be in (0, 20] for initial calibration")
    output = args.output.expanduser().resolve()
    if output.exists() and not args.overwrite:
        raise SystemExit(f"output already exists: {output}; pass --overwrite to replace it")

    print("SAFETY: this program opens only the two Xense sensors; it never opens the DM motor.")
    response_test = args.response_test or args.known_force is not None
    print("No external load or gripper motion is required for normal self-calibration.")
    if args.known_force is not None:
        print(
            f"Metrology refinement enabled: apply exactly {args.known_force:.3f} N "
            "during each response test."
        )
    outputs = (TactileOutput.DEPTH, TactileOutput.FORCE_RESULTANT)
    left = XenseSensor(args.left, outputs=outputs, disable_infer=False)
    right = XenseSensor(args.right, outputs=outputs, disable_infer=False)
    reader = SynchronizedTactileReader(left, right, max_pair_delta_ms=35.0)
    left.open()
    try:
        right.open()
        stage_count = 3 if response_test else 1
        _confirm(
            f"Stage 1/{stage_count}: remove all contact from BOTH sensor surfaces. "
            "The Xense no-contact calibration will run now."
        )
        _warm_up(left, right)
        left.calibrate_no_contact()
        right.calibrate_no_contact()
        _warm_up(left, right)
        # Start the two acquisition workers only after calibrateSensor(). The
        # Xense device must not be read concurrently while its reference image
        # is being replaced.
        reader.start()
        base_left, base_right, base_depth_left, base_depth_right = _capture(
            reader, args.samples
        )
        if response_test:
            press_description = (
                "a steady light normal press"
                if args.known_force is None
                else f"a steady {args.known_force:.3f} N normal load"
            )
            _confirm(
                f"Stage 2/3: apply {press_description} to LEFT only; "
                "keep RIGHT unloaded."
            )
            loaded_left, _, loaded_depth_left, _ = _capture(reader, args.samples)
            _confirm(
                f"Stage 3/3: remove the left load, then apply {press_description} "
                "to RIGHT only."
            )
            _, loaded_right, _, loaded_depth_right = _capture(reader, args.samples)
    finally:
        reader.stop()
        right.close()
        left.close()

    if response_test:
        left_calibration = _calibration(
            args.left,
            base_left,
            loaded_left,
            base_depth_left,
            loaded_depth_left,
            args.known_force,
        )
        right_calibration = _calibration(
            args.right,
            base_right,
            loaded_right,
            base_depth_right,
            loaded_depth_right,
            args.known_force,
        )
    else:
        left_calibration = _factory_calibration(
            args.left, base_left, base_depth_left
        )
        right_calibration = _factory_calibration(
            args.right, base_right, base_depth_right
        )
    config = {
        "schema_version": 1,
        "left": left_calibration,
        "right": right_calibration,
        "controller": {
            "verified_max_close_speed_pct_s": args.verified_max_speed,
            "verified_max_force_n": args.max_force,
            "minimum_opening_pct": 2.0,
            "max_tactile_age_ms": 100.0,
            "max_pair_delta_ms": 35.0,
            "max_penetration_mm": 3.0,
        },
        # The continuous force controller needs only calibrated tactile force;
        # R0 identification is optional and is not a runtime gate.
        "direct_force": {
            "admittance_mass": 0.05,
            "force_gain_pct_s2_per_n": 400.0,
            "free_damping_s_inv": 1.0,
            "contact_damping_s_inv": 10.0,
            "force_rate_damping_per_n": 0.25,
            "force_rate_filter_time_constant_s": 0.04,
            "max_close_speed_pct_s": 60.0,
            "max_open_speed_pct_s": 30.0,
            "motor_kp": 2.48,
            "motor_kd": 0.4,
            "motor_torque_limit_nm": 0.25,
            "slip_target_multiplier": 2.0,
            "slip_motion_gate_pct_s": 1.0,
            "slip_persistence_s": 0.25,
            "slip_probability_threshold": 0.7,
        },
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(config, indent=2) + "\n", encoding="utf-8")
    print(f"Tactile self-calibration written to: {output}")
    if args.known_force is None:
        print(
            "Force magnitude uses the factory Xense ForceResultant scale. "
            "Use --known-force later only if traceable absolute-force accuracy is required."
        )
    print("Continuous admittance force control is ready after this calibration.")


if __name__ == "__main__":
    main()
