#!/usr/bin/env python3
"""Adjust a continuous tactile grasp target without restarting the controller.

Keys:
    + / =: increase the target force
    -:     decrease the target force
    r:     restore the initial target
    q:     stop tactile control and quit
"""

from __future__ import annotations

import argparse
import select
import signal
import sys
import termios
import time
import tty
from pathlib import Path


_SOURCE_ROOT = Path(__file__).resolve().parents[1] / "src"
_LIVE_CALIBRATION = Path(__file__).resolve().parents[1] / "gripper_calibration.json"
if _SOURCE_ROOT.is_dir():
    source_root_text = str(_SOURCE_ROOT)
    sys.path[:] = [entry for entry in sys.path if entry != source_root_text]
    sys.path.insert(0, source_root_text)

from dm_gripper import Gripper, TactileControlError, TactileSystemConfig


class KeyReader:
    """Read one key at a time while preserving Ctrl+C and terminal settings."""

    def __init__(self) -> None:
        if not sys.stdin.isatty():
            raise RuntimeError("this example must run in an interactive terminal")
        self._fd = sys.stdin.fileno()
        self._settings = termios.tcgetattr(self._fd)

    def __enter__(self) -> "KeyReader":
        tty.setcbreak(self._fd)
        return self

    def poll(self, timeout_s: float) -> str | None:
        readable, _, _ = select.select([sys.stdin], [], [], timeout_s)
        return sys.stdin.read(1).lower() if readable else None

    def __exit__(self, *exc: object) -> None:
        termios.tcsetattr(self._fd, termios.TCSADRAIN, self._settings)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Interactively update a running tactile force target."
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
        help="optional gripper calibration JSON",
    )
    parser.add_argument("--force", type=float, default=0.30, help="initial N/finger")
    parser.add_argument("--step", type=float, default=0.05, help="target step, N/finger")
    parser.add_argument("--minimum", type=float, default=0.05, help="minimum target, N/finger")
    parser.add_argument("--maximum", type=float, default=1.50, help="maximum target, N/finger")
    parser.add_argument("--timeout", type=float, default=60.0, help="first acquisition timeout, s")
    parser.add_argument("--slip-control", action="store_true")
    return parser.parse_args()


def _validate_args(args: argparse.Namespace) -> None:
    if args.minimum <= 0.0:
        raise SystemExit("--minimum must be positive")
    if args.maximum <= args.minimum:
        raise SystemExit("--maximum must exceed --minimum")
    if args.step <= 0.0:
        raise SystemExit("--step must be positive")
    if not args.minimum <= args.force <= args.maximum:
        raise SystemExit("--force must be between --minimum and --maximum")


def main() -> None:
    args = parse_args()
    _validate_args(args)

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

    print("Place an object between the tactile pads and keep the closing path clear.")
    print("[+/-] change force  [r] reset target  [q]/Ctrl+C stop")
    target_force_n = float(args.force)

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
            result = gripper.grasp_force(
                target_force_n,
                slip_control=args.slip_control,
                timeout_s=args.timeout,
            )
            signal.signal(signal.SIGINT, signal.default_int_handler)
            if not result.success:
                raise SystemExit(f"force grasp failed: {result.reason}")

            print(f"Ready. Initial force target: {target_force_n:.3f} N/finger")
            with KeyReader() as keys:
                while True:
                    key = keys.poll(0.05)
                    if key in ("+", "="):
                        target_force_n = min(args.maximum, target_force_n + args.step)
                        gripper.set_grasp_force(target_force_n)
                    elif key == "-":
                        target_force_n = max(args.minimum, target_force_n - args.step)
                        gripper.set_grasp_force(target_force_n)
                    elif key == "r":
                        target_force_n = float(args.force)
                        gripper.set_grasp_force(target_force_n)
                    elif key == "q":
                        break

                    state = gripper.get_force_state()
                    opening = (
                        "n/a"
                        if state.actual_opening_pct is None
                        else f"{state.actual_opening_pct:6.2f}%"
                    )
                    print(
                        f"target={target_force_n:5.3f}N "
                        f"force={state.control_force_n:5.3f}N "
                        f"L/R={state.left_force_n:5.3f}/{state.right_force_n:5.3f}N "
                        f"opening={opening} "
                        f"speed={state.close_speed_pct_s:+6.2f}%/s "
                        f"slip={state.slip_probability:.2f}",
                        end="\r",
                        flush=True,
                    )
            print("\nStopping tactile control.")
            gripper.stop_tactile()
    except KeyboardInterrupt:
        print("\nStop requested.")
    except TactileControlError as exc:
        raise SystemExit(f"tactile control error [{exc.code.value}]: {exc}") from exc


if __name__ == "__main__":
    main()
