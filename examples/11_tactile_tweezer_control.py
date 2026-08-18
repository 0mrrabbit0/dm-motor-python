#!/usr/bin/env python3
"""Hold and actuate spring-loaded tweezers with tactile force control.

Controls:
    c: increase grasp force so the tweezers close
    o: return to the small anti-slip holding force so the tweezers open
    q: stop tactile control and quit

The gripper never releases the tweezers when switching between ``c`` and ``o``.
The tweezers reopen through their own spring force while the gripper continues
to regulate a small tactile holding force with slip adaptation enabled.
"""

from __future__ import annotations

import argparse
import csv
import html
import math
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
    _source_root_text = str(_SOURCE_ROOT)
    sys.path[:] = [entry for entry in sys.path if entry != _source_root_text]
    sys.path.insert(0, _source_root_text)

from dm_gripper import Gripper, TactileControlError, TactileSystemConfig


class KeyReader:
    """Poll single keys without Enter and always restore the terminal."""

    def __init__(self) -> None:
        if not sys.stdin.isatty():
            raise RuntimeError("this example must run in an interactive terminal")
        self._fd = sys.stdin.fileno()
        self._settings = termios.tcgetattr(self._fd)

    def __enter__(self) -> "KeyReader":
        # cbreak keeps ISIG enabled, so Ctrl+C still raises KeyboardInterrupt.
        tty.setcbreak(self._fd)
        return self

    def poll(self, timeout_s: float) -> str | None:
        readable, _, _ = select.select([sys.stdin], [], [], timeout_s)
        if not readable:
            return None
        return sys.stdin.read(1).lower()

    def __exit__(self, *exc: object) -> None:
        termios.tcsetattr(self._fd, termios.TCSADRAIN, self._settings)


def _validate_force_targets(open_force_n: float, close_force_n: float) -> None:
    if open_force_n <= 0.0:
        raise ValueError("--open-force must be positive")
    if close_force_n <= open_force_n:
        raise ValueError("--close-force must be greater than --open-force")


class ForceTargetRamp:
    """Generate a bounded continuous force target after O/C key presses."""

    def __init__(
        self,
        initial_force_n: float,
        *,
        rise_rate_n_s: float,
        fall_rate_n_s: float,
        now_s: float,
    ) -> None:
        if rise_rate_n_s <= 0.0 or fall_rate_n_s <= 0.0:
            raise ValueError("force ramp rates must be positive")
        self.current_force_n = float(initial_force_n)
        self.desired_force_n = float(initial_force_n)
        self.rise_rate_n_s = float(rise_rate_n_s)
        self.fall_rate_n_s = float(fall_rate_n_s)
        self._last_update_s = float(now_s)

    def select(self, target_force_n: float) -> None:
        self.desired_force_n = float(target_force_n)

    def update(self, gripper: Gripper, now_s: float) -> float:
        dt_s = max(0.0, float(now_s) - self._last_update_s)
        self._last_update_s = float(now_s)
        error_n = self.desired_force_n - self.current_force_n
        if abs(error_n) <= 1e-6:
            return self.current_force_n
        rate_n_s = self.rise_rate_n_s if error_n > 0.0 else self.fall_rate_n_s
        step_n = min(abs(error_n), rate_n_s * dt_s)
        self.current_force_n += step_n if error_n > 0.0 else -step_n
        gripper.set_grasp_force(self.current_force_n)
        return self.current_force_n


class TweezerDebugRecorder:
    """Record a run and render dependency-free CSV/SVG diagnostic plots."""

    _CSV_FIELDS = (
        "elapsed_s",
        "mode",
        "desired_force_n",
        "command_force_n",
        "adaptive_force_n",
        "control_force_n",
        "left_force_n",
        "right_force_n",
        "opening_pct",
        "close_speed_pct_s",
        "actual_motor_torque_nm",
        "motor_torque_limit_nm",
        "slip_probability",
        "constraint_active",
        "tactile_age_ms",
    )

    def __init__(self, output_root: Path, *, started_s: float) -> None:
        stamp = time.strftime("%Y%m%d-%H%M%S")
        milliseconds = int(time.time() * 1000.0) % 1000
        self.output_dir = output_root / f"{stamp}-{milliseconds:03d}"
        self.started_s = float(started_s)
        self.samples: list[dict[str, object]] = []
        self.events: list[tuple[float, str]] = []

    @staticmethod
    def _number(value: object, default: float = 0.0) -> float:
        try:
            number = float(value)
        except (TypeError, ValueError):
            return default
        return number if math.isfinite(number) else default

    def event(self, label: str, now_s: float) -> None:
        self.events.append((max(0.0, float(now_s) - self.started_s), label))

    def record(
        self,
        state: object,
        *,
        mode: str,
        desired_force_n: float,
        command_force_n: float,
        now_s: float,
    ) -> None:
        self.samples.append(
            {
                "elapsed_s": max(0.0, float(now_s) - self.started_s),
                "mode": mode,
                "desired_force_n": float(desired_force_n),
                "command_force_n": float(command_force_n),
                "adaptive_force_n": self._number(
                    getattr(state, "adaptive_force_n", None)
                ),
                "control_force_n": self._number(
                    getattr(state, "control_force_n", None)
                ),
                "left_force_n": self._number(getattr(state, "left_force_n", None)),
                "right_force_n": self._number(
                    getattr(state, "right_force_n", None)
                ),
                "opening_pct": self._number(
                    getattr(state, "actual_opening_pct", None)
                ),
                "close_speed_pct_s": self._number(
                    getattr(state, "close_speed_pct_s", None)
                ),
                "actual_motor_torque_nm": self._number(
                    getattr(state, "actual_motor_torque_nm", None)
                ),
                "motor_torque_limit_nm": self._number(
                    getattr(state, "motor_torque_limit_nm", None)
                ),
                "slip_probability": self._number(
                    getattr(state, "slip_probability", None)
                ),
                "constraint_active": bool(
                    getattr(state, "constraint_active", False)
                ),
                "tactile_age_ms": self._number(
                    getattr(state, "tactile_age_ms", None)
                ),
            }
        )

    def save(self) -> tuple[Path, Path]:
        self.output_dir.mkdir(parents=True, exist_ok=True)
        csv_path = self.output_dir / "tweezer_trace.csv"
        svg_path = self.output_dir / "tweezer_trace.svg"
        with csv_path.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=self._CSV_FIELDS)
            writer.writeheader()
            writer.writerows(self.samples)
        svg_path.write_text(self._render_svg(), encoding="utf-8")
        return csv_path, svg_path

    def _render_svg(self) -> str:
        width = 1500
        left_margin = 105
        right_margin = 35
        top_margin = 80
        panel_height = 150
        panel_gap = 34
        panels = (
            (
                "Force (N / finger)",
                (
                    ("desired", "desired_force_n", "#ef4444", "6 5"),
                    ("command", "command_force_n", "#f59e0b", ""),
                    ("adaptive", "adaptive_force_n", "#8b5cf6", "4 4"),
                    ("control", "control_force_n", "#111827", ""),
                    ("left", "left_force_n", "#2563eb", ""),
                    ("right", "right_force_n", "#16a34a", ""),
                ),
                True,
            ),
            (
                "Opening (%)",
                (("opening", "opening_pct", "#0891b2", ""),),
                False,
            ),
            (
                "Closing speed (%/s, + = closing)",
                (("speed", "close_speed_pct_s", "#db2777", ""),),
                True,
            ),
            (
                "Motor closing torque (Nm)",
                (
                    ("actual", "actual_motor_torque_nm", "#7c3aed", ""),
                    ("limit", "motor_torque_limit_nm", "#dc2626", "6 5"),
                ),
                True,
            ),
            (
                "Slip probability",
                (("slip", "slip_probability", "#ea580c", ""),),
                True,
            ),
        )
        height = top_margin + len(panels) * (panel_height + panel_gap) + 55
        plot_width = width - left_margin - right_margin
        sampled = self.samples
        if len(sampled) > 6000:
            stride = math.ceil(len(sampled) / 6000)
            sampled = sampled[::stride]
            if sampled[-1] is not self.samples[-1]:
                sampled = [*sampled, self.samples[-1]]
        duration_s = max(
            1.0,
            max((self._number(row["elapsed_s"]) for row in sampled), default=0.0),
        )

        def x_position(seconds: float) -> float:
            return left_margin + plot_width * seconds / duration_s

        lines = [
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
            '<rect width="100%" height="100%" fill="#f8fafc"/>',
            '<style>text{font-family:DejaVu Sans,Arial,sans-serif;fill:#1f2937}.axis{font-size:12px}.label{font-size:14px;font-weight:600}.legend{font-size:12px}</style>',
            '<text x="24" y="32" font-size="22" font-weight="700">Tactile tweezer oscillation trace</text>',
            f'<text x="24" y="56" font-size="13">samples={len(self.samples)}  duration={duration_s:.2f}s  c/o markers show operator commands</text>',
        ]
        for panel_index, (title, series, include_zero) in enumerate(panels):
            panel_top = top_margin + panel_index * (panel_height + panel_gap)
            values = [
                self._number(row[key])
                for row in sampled
                for _, key, _, _ in series
            ]
            if include_zero:
                values.append(0.0)
            if title == "Slip probability":
                y_min, y_max = 0.0, 1.0
            elif values:
                y_min, y_max = min(values), max(values)
                span = y_max - y_min
                padding = max(0.02, span * 0.12)
                if span < 1e-9:
                    padding = max(0.1, abs(y_max) * 0.1)
                y_min -= padding
                y_max += padding
            else:
                y_min, y_max = 0.0, 1.0

            def y_position(value: float) -> float:
                return panel_top + panel_height * (y_max - value) / (y_max - y_min)

            lines.extend(
                [
                    f'<rect x="{left_margin}" y="{panel_top}" width="{plot_width}" height="{panel_height}" fill="#ffffff" stroke="#cbd5e1"/>',
                    f'<text class="label" x="18" y="{panel_top + 18}">{html.escape(title)}</text>',
                    f'<text class="axis" x="{left_margin - 8}" y="{panel_top + 5}" text-anchor="end">{y_max:.3g}</text>',
                    f'<text class="axis" x="{left_margin - 8}" y="{panel_top + panel_height}" text-anchor="end">{y_min:.3g}</text>',
                ]
            )
            for fraction in (0.25, 0.5, 0.75):
                grid_y = panel_top + panel_height * fraction
                lines.append(
                    f'<line x1="{left_margin}" y1="{grid_y:.2f}" x2="{width - right_margin}" y2="{grid_y:.2f}" stroke="#e2e8f0"/>'
                )
            if y_min <= 0.0 <= y_max:
                zero_y = y_position(0.0)
                lines.append(
                    f'<line x1="{left_margin}" y1="{zero_y:.2f}" x2="{width - right_margin}" y2="{zero_y:.2f}" stroke="#94a3b8"/>'
                )
            legend_x = left_margin + 8
            for legend_index, (name, key, color, dash) in enumerate(series):
                points = " ".join(
                    f'{x_position(self._number(row["elapsed_s"])):.2f},{y_position(self._number(row[key])):.2f}'
                    for row in sampled
                )
                dash_attribute = f' stroke-dasharray="{dash}"' if dash else ""
                lines.append(
                    f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="2"{dash_attribute}/>'
                )
                item_x = legend_x + legend_index * 105
                lines.extend(
                    [
                        f'<line x1="{item_x}" y1="{panel_top + 14}" x2="{item_x + 22}" y2="{panel_top + 14}" stroke="{color}" stroke-width="3"{dash_attribute}/>',
                        f'<text class="legend" x="{item_x + 27}" y="{panel_top + 18}">{html.escape(name)}</text>',
                    ]
                )
            for event_s, label in self.events:
                event_x = x_position(event_s)
                lines.append(
                    f'<line x1="{event_x:.2f}" y1="{panel_top}" x2="{event_x:.2f}" y2="{panel_top + panel_height}" stroke="#0f172a" stroke-width="1" stroke-dasharray="3 4"/>'
                )
                if panel_index == 0:
                    lines.append(
                        f'<text x="{event_x + 3:.2f}" y="{panel_top + panel_height - 5}" font-size="12" font-weight="700">{html.escape(label)}</text>'
                    )
        bottom_y = top_margin + len(panels) * (panel_height + panel_gap) - panel_gap
        for tick in range(6):
            seconds = duration_s * tick / 5.0
            tick_x = x_position(seconds)
            lines.append(
                f'<text class="axis" x="{tick_x:.2f}" y="{bottom_y + 24}" text-anchor="middle">{seconds:.1f}</text>'
            )
        lines.append(
            f'<text class="label" x="{left_margin + plot_width / 2:.2f}" y="{bottom_y + 46}" text-anchor="middle">Elapsed time (s)</text>'
        )
        if not self.samples:
            lines.append(
                f'<text x="{width / 2}" y="{height / 2}" text-anchor="middle" font-size="24">No samples recorded</text>'
            )
        lines.append("</svg>")
        return "\n".join(lines)


def _apply_key(
    gripper: Gripper,
    force_ramp: ForceTargetRamp,
    key: str,
    *,
    open_force_n: float,
    close_force_n: float,
    mode: str,
) -> tuple[str, bool]:
    """Apply one keyboard command and return ``(new_mode, should_exit)``."""

    if key == "c":
        force_ramp.select(close_force_n)
        return "CLOSED", False
    if key == "o":
        force_ramp.select(open_force_n)
        return "OPEN", False
    if key == "q":
        gripper.stop_tactile()
        return mode, True
    return mode, False


def _format_optional(value: float | None, pattern: str = ".3f") -> str:
    return "n/a" if value is None else format(value, pattern)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Hold spring-loaded tweezers with a small tactile force, then use "
            "O/C keys to open and close them without releasing the grip."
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
        help="gripper calibration JSON; source checkout uses the live file by default",
    )
    parser.add_argument(
        "--open-force",
        type=float,
        default=0.10,
        help="force per finger that holds the tweezers open without slipping, N",
    )
    parser.add_argument(
        "--close-force",
        type=float,
        default=0.60,
        help="force per finger used to close the tweezers, N",
    )
    parser.add_argument(
        "--force-rise-rate",
        type=float,
        default=0.20,
        help="target-force ramp rate after pressing C, N/s",
    )
    parser.add_argument(
        "--force-fall-rate",
        type=float,
        default=0.30,
        help="target-force ramp rate after pressing O, N/s",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=60.0,
        help="timeout for the initial low-force acquisition, s",
    )
    parser.add_argument(
        "--adapter-sn",
        default=None,
        help="DM-USB2CAN/USB2FDCAN serial number; omit to auto-detect",
    )
    parser.add_argument(
        "--debug-dir",
        default=str(Path(__file__).resolve().parents[1] / "tweezer_debug_runs"),
        help="directory where one CSV and SVG trace folder is saved per run",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    try:
        _validate_force_targets(args.open_force, args.close_force)
    except ValueError as exc:
        raise SystemExit(str(exc)) from exc
    if args.timeout <= 0.0:
        raise SystemExit("--timeout must be positive")
    if args.force_rise_rate <= 0.0 or args.force_fall_rate <= 0.0:
        raise SystemExit("--force-rise-rate and --force-fall-rate must be positive")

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

    print("Place the OPEN tweezers centrally between the two tactile pads.")
    print("Support them by hand until the initial low-force acquisition succeeds.")
    print(
        f"Targets: OPEN/HOLD={args.open_force:.3f} N/finger, "
        f"CLOSED={args.close_force:.3f} N/finger; slip adaptation is enabled."
    )
    print(
        f"Force ramps: close={args.force_rise_rate:.3f} N/s, "
        f"open={args.force_fall_rate:.3f} N/s; "
        f"motor torque cap={config.direct_force.motor_torque_limit_nm:.3f} Nm."
    )
    if args.close_force > config.runtime.verified_max_force_n:
        print(
            "Warning: requested close force exceeds the configured verified force "
            f"{config.runtime.verified_max_force_n:.3f} N."
        )
    print("Safety: [c] close tweezers  [o] open but keep holding  [q]/Ctrl+C stop")
    print("Stopping disables active holding; secure the tweezers before exiting.")

    try:
        with Gripper(
            adapter_sn=args.adapter_sn,
            calib_path=None if calibration_path is None else str(calibration_path),
        ) as gripper:
            gripper.connect_tactile(
                left_serial,
                right_serial,
                config_path=str(config_path),
            )
            # Restore Python's KeyboardInterrupt after Xense camera startup.
            signal.signal(signal.SIGINT, signal.default_int_handler)
            try:
                result = gripper.grasp_force(
                    target_force_n=args.open_force,
                    slip_control=True,
                    tactile_failure_policy="release",
                    timeout_s=args.timeout,
                )
            except KeyboardInterrupt:
                print("\nStop requested during acquisition.")
                gripper.stop_tactile()
                return
            if not result.success:
                raise SystemExit(
                    f"initial tweezer acquisition failed: {result.reason}; "
                    f"force={result.actual_force_n:.3f} N, "
                    f"opening={result.actual_opening_pct:.2f}%"
                )
            # Cover any late Xense handler installation during first inference.
            signal.signal(signal.SIGINT, signal.default_int_handler)

            mode = "OPEN"
            print(
                "Initial hold established. Remove the temporary hand support "
                "only after confirming the tweezers do not slip."
            )
            print("Ready: [c] CLOSE  [o] OPEN/HOLD  [q] STOP")
            last_status_s = 0.0
            force_ramp = ForceTargetRamp(
                args.open_force,
                rise_rate_n_s=args.force_rise_rate,
                fall_rate_n_s=args.force_fall_rate,
                now_s=time.monotonic(),
            )
            recorder = TweezerDebugRecorder(
                Path(args.debug_dir).expanduser().resolve(),
                started_s=time.monotonic(),
            )
            recorder.event("ACQUIRED", time.monotonic())
            try:
                with KeyReader() as keyboard:
                    while True:
                        key = keyboard.poll(0.02)
                        if key is not None:
                            if key in {"c", "o", "q"}:
                                recorder.event(key.upper(), time.monotonic())
                            mode, should_exit = _apply_key(
                                gripper,
                                force_ramp,
                                key,
                                open_force_n=args.open_force,
                                close_force_n=args.close_force,
                                mode=mode,
                            )
                            if key in {"c", "o"}:
                                target = (
                                    args.close_force if mode == "CLOSED" else args.open_force
                                )
                                print(f"\n{mode}: ramping target to {target:.3f} N/finger")
                            if should_exit:
                                print("\nStop requested.")
                                break

                        now_s = time.monotonic()
                        commanded_force_n = force_ramp.update(gripper, now_s)
                        state = gripper.get_force_state()
                        recorder.record(
                            state,
                            mode=mode,
                            desired_force_n=force_ramp.desired_force_n,
                            command_force_n=commanded_force_n,
                            now_s=now_s,
                        )
                        if now_s - last_status_s < 0.10:
                            continue
                        last_status_s = now_s
                        print(
                            f"mode={mode:6s} "
                            f"command={commanded_force_n:.3f}N "
                            f"adaptive={state.adaptive_force_n:.3f}N "
                            f"force={state.control_force_n:.3f}N "
                            f"L/R={state.left_force_n:.3f}/{state.right_force_n:.3f}N "
                            f"slip={state.slip_probability:.2f} "
                            f"v={state.close_speed_pct_s:+.2f}%/s "
                            f"opening={_format_optional(state.actual_opening_pct, '.2f')}%",
                            end="\r",
                            flush=True,
                        )
                        if state.fault:
                            print()
                            raise SystemExit(state.fault)
            except KeyboardInterrupt:
                print("\nStop requested.")
                recorder.event("CTRL+C", time.monotonic())
                gripper.stop_tactile()
            finally:
                csv_path, svg_path = recorder.save()
                print(f"\nDebug CSV:  {csv_path}")
                print(f"Debug plot: {svg_path}")
    except TactileControlError as exc:
        raise SystemExit(f"tactile control error [{exc.code.value}]: {exc}") from exc


if __name__ == "__main__":
    main()
