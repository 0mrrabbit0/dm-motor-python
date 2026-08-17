#!/usr/bin/env python3
"""Select and customize direct tactile-force admittance parameters."""

from __future__ import annotations

import argparse
import signal
import sys
import time
from dataclasses import asdict
from pathlib import Path

_SOURCE_ROOT = Path(__file__).resolve().parents[1] / "src"
_LIVE_CALIBRATION = Path(__file__).resolve().parents[1] / "gripper_calibration.json"
if _SOURCE_ROOT.is_dir():
    _source_root_text = str(_SOURCE_ROOT)
    sys.path[:] = [entry for entry in sys.path if entry != _source_root_text]
    sys.path.insert(0, _source_root_text)

from dm_gripper import (
    AdmittanceProfile,
    Gripper,
    TactileControlError,
    TactileSystemConfig,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Apply an idle-only admittance profile, optionally override individual "
            "parameters, and run one unknown-width force grasp."
        )
    )
    parser.add_argument("--left", default=None, help="left Xense serial number")
    parser.add_argument("--right", default=None, help="right Xense serial number")
    parser.add_argument("--config", required=True, help="validated tactile JSON config")
    parser.add_argument(
        "--calibration",
        default=str(_LIVE_CALIBRATION) if _LIVE_CALIBRATION.is_file() else None,
        help="gripper calibration JSON",
    )
    parser.add_argument(
        "--profile",
        choices=tuple(profile.value for profile in AdmittanceProfile),
        default=None,
        help="optional starting profile; otherwise retain values loaded from JSON",
    )
    parser.add_argument("--mass", type=float)
    parser.add_argument("--force-gain", type=float)
    parser.add_argument("--free-damping", type=float)
    parser.add_argument("--contact-damping", type=float)
    parser.add_argument("--force-rate-damping", type=float)
    parser.add_argument("--force-rate-filter-time", type=float)
    parser.add_argument("--max-close-speed", type=float)
    parser.add_argument("--max-open-speed", type=float)
    parser.add_argument("--force", type=float, default=0.30, help="mean force per finger, N")
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--slip-control", action="store_true")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    config_path = Path(args.config).expanduser().resolve()
    if not config_path.is_file():
        raise SystemExit(f"tactile configuration not found: {config_path}")
    calibration_path = (
        None if args.calibration is None else Path(args.calibration).expanduser().resolve()
    )
    if calibration_path is not None and not calibration_path.is_file():
        raise SystemExit(f"gripper calibration not found: {calibration_path}")

    system_config = TactileSystemConfig.load(config_path)
    system_config.require_validated()
    left_serial = args.left or system_config.left.serial_number
    right_serial = args.right or system_config.right.serial_number

    print("Safety: clear the closing path and keep an emergency stop within reach.")
    try:
        with Gripper(
            calib_path=None if calibration_path is None else str(calibration_path)
        ) as gripper:
            gripper.connect_tactile(
                left_serial,
                right_serial,
                config_path=str(config_path),
            )
            signal.signal(signal.SIGINT, signal.default_int_handler)

            before = gripper.get_admittance_config()
            configured = gripper.configure_admittance(
                args.profile,
                mass=args.mass,
                force_gain=args.force_gain,
                free_damping=args.free_damping,
                contact_damping=args.contact_damping,
                force_rate_damping=args.force_rate_damping,
                force_rate_filter_time=args.force_rate_filter_time,
                max_close_speed=args.max_close_speed,
                max_open_speed=args.max_open_speed,
            )
            print(f"Loaded:  {asdict(before)}")
            print(f"Applied: {asdict(configured)}")
            print("The change applies to this connection only; the JSON file is unchanged.")

            result = gripper.grasp_force(
                target_force_n=args.force,
                slip_control=args.slip_control,
                timeout_s=args.timeout,
            )
            print(f"First acquisition: {result}")
            if not result.success:
                raise SystemExit(f"force grasp failed: {result.reason}")

            print("Holding force. Press Ctrl+C to stop and release.")
            while True:
                state = gripper.get_force_state()
                print(
                    f"\rforce={state.control_force_n:5.3f}N "
                    f"opening={state.actual_opening_pct:6.2f}% "
                    f"speed={state.close_speed_pct_s:+6.2f}%/s",
                    end="",
                    flush=True,
                )
                time.sleep(0.10)
    except KeyboardInterrupt:
        print("\nStop requested.")
    except TactileControlError as exc:
        raise SystemExit(f"tactile control error [{exc.code.value}]: {exc}") from exc


if __name__ == "__main__":
    main()
