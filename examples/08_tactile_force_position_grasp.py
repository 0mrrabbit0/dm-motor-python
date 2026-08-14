#!/usr/bin/env python3
"""Continuous Xense tactile force-position grasp using the public SDK."""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

_SOURCE_ROOT = Path(__file__).resolve().parents[1] / "src"
if _SOURCE_ROOT.is_dir():
    _source_root_text = str(_SOURCE_ROOT)
    sys.path[:] = [entry for entry in sys.path if entry != _source_root_text]
    sys.path.insert(0, _source_root_text)

from dm_gripper import Gripper, TactileControlError
from dm_tactile import TactileSystemConfig


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Run a calibrated continuous tactile force-position grasp."
    )
    parser.add_argument("--left", required=True, help="left Xense serial number")
    parser.add_argument("--right", required=True, help="right Xense serial number")
    parser.add_argument("--config", required=True, help="validated tactile JSON config")
    parser.add_argument("--opening", type=float, default=20.0, help="minimum opening, %%")
    parser.add_argument("--force", type=float, default=2.0, help="target force, N")
    parser.add_argument("--max-force", type=float, default=4.0, help="hard force limit, N")
    parser.add_argument("--speed", type=float, default=20.0, help="maximum closing speed, %%/s")
    parser.add_argument("--timeout", type=float, default=5.0, help="grasp timeout, s")
    parser.add_argument(
        "--hold-seconds",
        type=float,
        default=15.0,
        help="compliant hold duration; 0 waits until Ctrl-C",
    )
    parser.add_argument("--release-to", type=float, default=100.0, help="release opening, %%")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    config_path = Path(args.config).expanduser().resolve()
    if not config_path.is_file():
        raise SystemExit(
            f"tactile configuration not found: {config_path}\n"
            "Run the independent Xense self-calibration first, for example:\n"
            f"  python3 examples/09_tactile_force_calibration.py --left {args.left} "
            f"--right {args.right} --output {args.config}"
        )
    try:
        # Validate everything that can be checked before opening or enabling
        # the DM motor. A bad path/config must never move the gripper.
        config = TactileSystemConfig.load(config_path)
        config.require_validated()
        if config.left.serial_number != args.left:
            raise SystemExit(
                f"left serial mismatch: command={args.left}, "
                f"config={config.left.serial_number}"
            )
        if config.right.serial_number != args.right:
            raise SystemExit(
                f"right serial mismatch: command={args.right}, "
                f"config={config.right.serial_number}"
            )
        with Gripper() as gripper:
            gripper.connect_tactile(
                args.left,
                args.right,
                config_path=str(config_path),
            )
            result = gripper.grasp_tactile(
                target_opening_pct=args.opening,
                target_force_n=args.force,
                max_force_n=args.max_force,
                max_close_speed_pct_s=args.speed,
                timeout_s=args.timeout,
                adaptive_slip=True,
            )
            print(result)
            if not result.success:
                raise SystemExit(f"grasp failed: {result.reason}")

            hold_description = (
                "until Ctrl-C"
                if args.hold_seconds == 0
                else f"for {args.hold_seconds:g} seconds"
            )
            print(f"Compliant hold {hold_description}; press between the jaws to test.")
            deadline = (
                None
                if args.hold_seconds == 0
                else time.monotonic() + max(0.0, args.hold_seconds)
            )
            try:
                while deadline is None or time.monotonic() < deadline:
                    state = gripper.get_tactile_state()
                    print(
                        f"opening={state.actual_opening_pct:.2f}% "
                        f"force={state.control_force_n:.2f}N "
                        f"left={state.left_force_n:.2f}N "
                        f"right={state.right_force_n:.2f}N "
                        f"v={state.close_speed_pct_s:+.1f}%/s "
                        f"spring={state.elastic_displacement_pct:+.2f}% "
                        f"v_fast={state.elastic_velocity_pct_s:+.1f}%/s "
                        f"v_slow={state.force_integral_velocity_pct_s:+.1f}%/s "
                        f"slip={state.slip_probability:.2f}",
                        end="\r",
                    )
                    time.sleep(0.1)
            except KeyboardInterrupt:
                print("\nHold interrupted; releasing safely.")
            print()
            gripper.release_tactile(open_to_pct=args.release_to)
            while gripper.get_tactile_state().lifecycle.value == "releasing":
                time.sleep(0.02)
    except TactileControlError as exc:
        raise SystemExit(f"tactile control error [{exc.code.value}]: {exc}") from exc


if __name__ == "__main__":
    main()
