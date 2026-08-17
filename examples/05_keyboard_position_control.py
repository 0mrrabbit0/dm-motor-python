"""Simulate SpaceMouse gripper buttons with single-key keyboard input.

Controls:
    o: fully open (100%)
    c: fully close (0%)
    s: stop and hold the current position
    p: print the current SDK state
    q: quit

Only the SDK's pure position-control API is used for opening and closing.
"""

from __future__ import annotations

import argparse
import sys
import termios
import tty
from pathlib import Path

from dm_gripper import Gripper


_EXAMPLE_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CALIBRATION = _EXAMPLE_ROOT / "configs/gripper_calibration.json"
if not DEFAULT_CALIBRATION.is_file():
    DEFAULT_CALIBRATION = _EXAMPLE_ROOT / "gripper_calibration.json"


class KeyReader:
    """Read one terminal key at a time and always restore terminal settings."""

    def __init__(self) -> None:
        if not sys.stdin.isatty():
            raise RuntimeError("This example must be run from an interactive terminal")
        self._fd = sys.stdin.fileno()
        self._settings = termios.tcgetattr(self._fd)

    def __enter__(self) -> KeyReader:
        tty.setcbreak(self._fd)
        return self

    def read(self) -> str:
        return sys.stdin.read(1).lower()

    def __exit__(self, *exc: object) -> None:
        termios.tcsetattr(self._fd, termios.TCSADRAIN, self._settings)


def print_state(gripper: Gripper) -> None:
    state = gripper.get_state()
    print(
        f"position={state['position']}%  "
        f"mode={state['mode']}  "
        f"moving={state['is_moving']}  "
        f"torque={state['torque']:+.3f} Nm"
    )


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Control the DM gripper with O/C keys in pure position mode."
    )
    parser.add_argument(
        "--speed",
        type=float,
        default=0.6,
        help="Position speed multiplier in [0.1, 1.0] (default: 0.6).",
    )
    parser.add_argument(
        "--adapter-sn",
        default=None,
        help="DM-USB2FDCAN serial number; omit to auto-detect.",
    )
    parser.add_argument(
        "--calibration",
        type=Path,
        default=DEFAULT_CALIBRATION,
        help="Calibration JSON for this motor/gripper pair.",
    )
    args = parser.parse_args()
    if not 0.1 <= args.speed <= 1.0:
        parser.error("--speed must be between 0.1 and 1.0")

    print("Connecting to DM gripper...")
    with Gripper(
        adapter_sn=args.adapter_sn,
        calib_path=str(args.calibration),
    ) as gripper:
        print("Connected: [o] open  [c] close  [s] stop  [p] state  [q] quit")
        print_state(gripper)

        with KeyReader() as keyboard:
            while True:
                key = keyboard.read()
                if key == "o":
                    # No force_limit: this is pure position control.
                    gripper.set_position(100.0, speed=args.speed)
                    print("OPEN  -> target=100% (position mode)")
                elif key == "c":
                    # Repeated C/O events are intentionally forwarded to the
                    # SDK to match SpaceMouse button behaviour.
                    gripper.set_position(0.0, speed=args.speed)
                    print("CLOSE -> target=0% (position mode)")
                elif key == "s":
                    gripper.stop()
                    print("STOP  -> holding current position")
                elif key == "p":
                    print_state(gripper)
                elif key == "q":
                    print("Exiting...")
                    break


if __name__ == "__main__":
    main()
