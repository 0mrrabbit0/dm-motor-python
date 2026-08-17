#!/usr/bin/env python3
"""Unknown-width grasp with continuous variable-damping force admittance."""

from __future__ import annotations

import argparse
import signal
import sys
import time
from pathlib import Path

# When this example is run from a source checkout, prefer the checkout over an
# older per-user SDK installation that may precede the conda environment on
# sys.path. Installed/delivered copies without a sibling ``src`` directory keep
# using the normally installed package.
_SOURCE_ROOT = Path(__file__).resolve().parents[1] / "src"
_LIVE_CALIBRATION = Path(__file__).resolve().parents[1] / "gripper_calibration.json"
if _SOURCE_ROOT.is_dir():
    _source_root_text = str(_SOURCE_ROOT)
    sys.path[:] = [entry for entry in sys.path if entry != _source_root_text]
    sys.path.insert(0, _source_root_text)

from dm_gripper import Gripper, TactileControlError, TactileSystemConfig


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Continuously regulate tactile force without an object-width "
            "target, contact state machine, or per-call maximum-force gate."
        )
    )
    parser.add_argument(
        "--left",
        default=None,
        help="left Xense serial number; defaults to the validated config",
    )
    parser.add_argument(
        "--right",
        default=None,
        help="right Xense serial number; defaults to the validated config",
    )
    parser.add_argument("--config", required=True, help="validated tactile JSON config")
    parser.add_argument(
        "--calibration",
        default=str(_LIVE_CALIBRATION) if _LIVE_CALIBRATION.is_file() else None,
        help=(
            "gripper calibration JSON; a source checkout defaults to the live "
            "file written by Tactile Studio mechanical calibration"
        ),
    )
    parser.add_argument("--force", type=float, default=0.3, help="mean force per finger, N")
    parser.add_argument("--timeout", type=float, default=60.0, help="first acquisition timeout, s")
    parser.add_argument(
        "--tactile-failure-policy",
        choices=("release", "hold"),
        default="release",
    )
    parser.add_argument(
        "--slip-control",
        action="store_true",
        help="enable continuous slip-driven target-force adaptation",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    config_path = Path(args.config).expanduser().resolve()
    if not config_path.is_file():
        raise SystemExit(f"tactile configuration not found: {config_path}")
    calibration_path = (
        None
        if args.calibration is None
        else Path(args.calibration).expanduser().resolve()
    )
    if calibration_path is not None and not calibration_path.is_file():
        raise SystemExit(f"gripper calibration not found: {calibration_path}")

    config = TactileSystemConfig.load(config_path)
    config.require_validated()
    left_serial = args.left or config.left.serial_number
    right_serial = args.right or config.right.serial_number
    if (
        config.left.serial_number != left_serial
        or config.right.serial_number != right_serial
    ):
        raise SystemExit("sensor serial numbers do not match the tactile configuration")

    print("Safety: clear the closing path and keep an emergency stop within reach.")
    if calibration_path is not None:
        print(f"Gripper calibration: {calibration_path}")
    print(
        "The same continuous law handles free closing, contact, force holding "
        "and immediate closing after the object is removed."
    )
    print(
        f"Admittance speed range: close <= "
        f"{config.direct_force.max_close_speed_pct_s:.1f}%/s, open <= "
        f"{config.direct_force.max_open_speed_pct_s:.1f}%/s."
    )
    try:
        with Gripper(
            calib_path=None if calibration_path is None else str(calibration_path)
        ) as gripper:
            gripper.connect_tactile(
                left_serial,
                right_serial,
                config_path=str(config_path),
            )
            # XenseSDK may replace SIGINT while opening cameras. This CLI owns
            # the main thread, so restore Python's KeyboardInterrupt behavior.
            signal.signal(signal.SIGINT, signal.default_int_handler)
            try:
                result = gripper.grasp_force(
                    target_force_n=args.force,
                    slip_control=args.slip_control,
                    tactile_failure_policy=args.tactile_failure_policy,
                    timeout_s=args.timeout,
                )
            except KeyboardInterrupt:
                print("\nStop requested.")
                gripper.stop_tactile()
                return
            print(f"first acquisition: {result}")
            # Also cover a late Xense inference initialization during the
            # blocking first-acquisition call.
            signal.signal(signal.SIGINT, signal.default_int_handler)
            if not result.success:
                imbalance_n = abs(result.left_force_n - result.right_force_n)
                force_error_n = args.force - result.actual_force_n
                if result.actual_force_n < (
                    args.force - config.runtime.force_tolerance_n
                ):
                    diagnosis = "target_force_not_reached"
                else:
                    diagnosis = "target_force_not_stable"
                raise SystemExit(
                    f"force grasp failed: {result.reason}; "
                    f"diagnosis={diagnosis} "
                    f"force={result.actual_force_n:.3f}N "
                    f"target={args.force:.3f}N "
                    f"error={force_error_n:+.3f}N "
                    f"L/R={result.left_force_n:.3f}/{result.right_force_n:.3f}N "
                    f"imbalance={imbalance_n:.3f}N "
                    f"opening={result.actual_opening_pct:.2f}%"
                )

            try:
                while True:
                    state = gripper.get_force_state()
                    opening = (
                        "n/a"
                        if state.actual_opening_mm is None
                        else f"{state.actual_opening_mm:5.2f}mm"
                    )
                    print(
                        f"phase={state.direct_force_phase.value:22s} "
                        f"cycle={state.contact_cycle:2d} opening={opening} "
                        f"force={state.control_force_n:5.2f}N "
                        f"L/R={state.left_force_n:5.2f}/{state.right_force_n:5.2f}N "
                        f"v={state.close_speed_pct_s:+6.2f}%/s "
                        f"motor_cap={state.motor_torque_limit_nm:.3f}Nm "
                        f"slip={state.slip_probability:.2f} "
                        f"age={state.tactile_age_ms:4.1f}ms",
                        end="\r",
                        flush=True,
                    )
                    if state.fault or state.terminal_reason not in (None, "released"):
                        print()
                        raise SystemExit(state.fault or state.terminal_reason)
                    time.sleep(0.05)
            except KeyboardInterrupt:
                print("\nStop requested.")
                gripper.stop_tactile()
    except TactileControlError as exc:
        raise SystemExit(f"tactile control error [{exc.code.value}]: {exc}") from exc


if __name__ == "__main__":
    main()
