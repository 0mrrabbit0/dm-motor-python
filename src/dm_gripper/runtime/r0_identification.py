#!/usr/bin/env python3
"""One-command in-situ R0 identification for the tactile rack gripper.

The program uses only DM motor feedback and the two factory-calibrated Xense
ForceResultant streams.  A flat, non-fragile object is needed to establish
bilateral contact, but its stiffness and width do not need to be known.

The input configuration is never silently overwritten.  Every run writes raw
CSV, a JSON audit report, and a candidate tactile configuration.  ``--apply``
updates the input only when all safety gates pass and first creates a backup.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import shutil
import sys
import time
import traceback
from collections import defaultdict
from pathlib import Path
from typing import Any, Iterable

# Always identify the source checkout being audited, even when an older binary
# delivery is installed in the active environment.
PROJECT_ROOT = Path(__file__).resolve().parents[3]
SOURCE_ROOT = PROJECT_ROOT / "src"
DEMO_CALIBRATION_PATH = PROJECT_ROOT / "gripper_calibration.json"
source_root_text = str(SOURCE_ROOT)
# Editable installs can append ``src`` after site-packages.  Merely checking
# membership would then keep an older binary wheel ahead of this checkout.
sys.path[:] = [entry for entry in sys.path if entry != source_root_text]
sys.path.insert(0, source_root_text)

import numpy as np

from dm_gripper import Gripper
from dm_gripper.adapters.dm_motor.controller import GripperController
from dm_gripper.adapters.xense.sensor import XenseSensor
from dm_gripper.application.synchronization import SynchronizedTactileReader
from dm_gripper.domain.control_models import (
    SensorForceCalibration,
    TactileSystemConfig,
)
from dm_gripper.domain.tactile_models import (
    TactileOutput,
)
from dm_gripper.domain.identification.r0 import (
    KdScore,
    ResolutionEstimate,
    TransmissionFit,
    adapt_search_torque,
    advance_closing_reference,
    bilateral_contact_frame,
    bilateral_force_ratio,
    bilateral_preload_reached,
    calculate_bounded_probe_kp,
    calculate_force_plant_excitation_nm,
    calculate_safe_contact_speed,
    calculate_search_braking_kd,
    closing_torque_from_state,
    contact_search_speed,
    choose_motor_kd,
    estimate_contact_stiffness,
    estimate_noise,
    estimate_resolution,
    fit_first_order_dead_time,
    fit_transmission,
    imc_pi_gains,
    jsonable_dataclass,
    quantize_closing_torque,
    score_kd_response,
    torque_lsb_nm,
)


CSV_FIELDS = (
    "time_s",
    "stage",
    "cycle",
    "left_force_n",
    "right_force_n",
    "left_force_raw_n",
    "right_force_raw_n",
    "left_resultant_magnitude_n",
    "right_resultant_magnitude_n",
    "left_fx_n",
    "left_fy_n",
    "left_fz_n",
    "right_fx_n",
    "right_fy_n",
    "right_fz_n",
    "mean_force_n",
    "peak_normal_force_n",
    "safe_force_n",
    "opening_pct",
    "opening_mm",
    "angle_rad",
    "velocity_rad_s",
    "closing_velocity_pct_s",
    "closing_velocity_mm_s",
    "motor_closing_torque_nm",
    "command_requested_nm",
    "command_applied_nm",
    "motor_kd",
    "actuation_mode",
    "reference_opening_pct",
    "position_kp",
    "pair_delta_ms",
)

# Before R0 has identified a verified application contact speed, use a
# conservative event-driven search for the rigid, non-fragile identification
# block.  Free space can be traversed faster; the first tactile contact forces
# an immediate low-speed approach until the second pad also makes contact.
R0_FREE_SEARCH_SPEED_PCT_S = 20.0
R0_PRELOAD_SPEED_PCT_S = 0.25
# Once encoder motion stops with no tactile response, velocity control alone
# cannot overcome rack stiction.  The torque-bounded position branch keeps the
# requested free-search rate until a tactile event is actually observed.
R0_POSITION_REFERENCE_LEAD_PCT = 2.0
R0_POSITION_DRIVE_MAX_KD = 0.40
R0_POST_TOUCH_ALIGNMENT_TIMEOUT_S = 10.0
R0_CONTACT_CONFIRM_S = 0.05
R0_PRELOAD_CONFIRM_S = 0.10
R0_PRELOAD_TORQUE_RATE_NM_S = 0.15
R0_SEARCH_TORQUE_RISE_NM_S = 0.08
R0_SEARCH_TORQUE_FALL_NM_S = 0.50
R0_MECHANICAL_STALL_CONFIRM_S = 0.10
R0_STATIC_TORQUE_STEP_CODES = 4
R0_MAX_CONTACT_TORQUE_NM = 1.0
R0_MAX_BREAKAWAY_TORQUE_NM = 0.5
# Left/right force balance is an identification-quality diagnostic, not a
# safety boundary.  A rack-and-pinion mechanism can take up backlash or let a
# table-supported block self-centre while torque is rising, temporarily moving
# most of the load onto one pad.  The independent normal/resultant hard limits
# below still protect the hardware; an imbalanced but genuinely bilateral
# sample is therefore retained and reported instead of aborting the whole run.
R0_IMBALANCE_WARNING_RATIO = 0.20
R0_MIN_IMBALANCE_WARNING_FORCE_N = 0.05
R0_MAX_CONTACT_SEARCH_TORQUE_NM = 0.25
R0_MAX_CONTACT_SEARCH_KD = 0.40
# Encoder velocity can briefly exceed the low preload command when rack
# backlash or static friction releases.  Treat it as a runaway only when the
# excess persists or produces meaningful uncommanded travel.  This still stops
# a genuinely fast event quickly through the travel branch.
R0_OVERSPEED_CONFIRM_S = 0.15
R0_OVERSPEED_MAX_TRAVEL_PCT = 0.75
R0_VERIFIED_FORCE_MARGIN = 0.80
# A rack-and-pinion gripper has backlash and a load-dependent static position
# error.  R0 therefore treats commanded opening as a positioning window, not
# as a metrology reference.  All identification calculations use the measured
# encoder position recorded after the mechanism has settled.
R0_POSITION_TOLERANCE_PCT = 1.50


class IdentificationAbort(RuntimeError):
    pass


class SafetyStop(IdentificationAbort):
    pass


def require_r0_motor_api() -> None:
    """Fail before hardware I/O when an incompatible SDK shadows the checkout."""

    required = (
        "set_tactile_reference",
        "stop_tactile_reference",
        "set_tactile_torque_reference",
        "stop_tactile_torque_reference",
    )
    missing = [name for name in required if not hasattr(GripperController, name)]
    if missing:
        module = sys.modules[GripperController.__module__]
        loaded_from = getattr(module, "__file__", "unknown")
        raise SystemExit(
            "incompatible dm_motor controller loaded from "
            f"{loaded_from}; missing R0 API: {', '.join(missing)}"
        )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Automatically identify rack transmission feedforward, low-force "
            "resolution, motor_kd, force PI, torque limits, and safe tactile "
            "contact speed using DM and Xense feedback only."
        )
    )
    parser.add_argument("--left", required=True, help="left Xense serial number")
    parser.add_argument("--right", required=True, help="right Xense serial number")
    parser.add_argument("--config", required=True, type=Path, help="tactile JSON config")
    parser.add_argument(
        "--calibration",
        type=Path,
        default=None,
        help=(
            "jaw calibration JSON; default is the live file written by "
            f"gripper_demo: {DEMO_CALIBRATION_PATH}"
        ),
    )
    parser.add_argument("--can-id", type=lambda value: int(value, 0), default=0x01)
    parser.add_argument("--mst-id", type=lambda value: int(value, 0), default=0x11)
    parser.add_argument("--adapter-sn", default=None)
    parser.add_argument("--baseline-samples", type=int, default=180)
    parser.add_argument("--cycles", type=int, default=3, help="static loading cycles")
    parser.add_argument(
        "--breakaway-repeats",
        type=int,
        default=1,
        help="scans per direction at each rack position (default: 1)",
    )
    parser.add_argument(
        "--start-step",
        type=int,
        choices=range(0, 6),
        default=0,
        metavar="{0,1,2,3,4,5}",
        help=(
            "start at step 0..5; later steps reuse validated results and raw "
            "samples from a saved run"
        ),
    )
    parser.add_argument(
        "--resume-from",
        type=Path,
        default=None,
        help="prior report.json or run directory; default: newest compatible run",
    )
    parser.add_argument(
        "--free-search-speed",
        type=float,
        default=R0_FREE_SEARCH_SPEED_PCT_S,
        help=(
            "step-3 no-contact closing speed in %%/s before tactile slowdown "
            f"(default: {R0_FREE_SEARCH_SPEED_PCT_S:.1f})"
        ),
    )
    parser.add_argument(
        "--identification-force",
        type=float,
        default=1.0,
        help="highest normal force used for model fitting, N per finger",
    )
    parser.add_argument(
        "--hard-force",
        type=float,
        default=1.5,
        help="instantaneous per-finger normal-force emergency ceiling, N",
    )
    parser.add_argument(
        "--hard-resultant-force",
        type=float,
        default=5.0,
        help="instantaneous per-sensor 3-axis resultant emergency ceiling, N",
    )
    parser.add_argument(
        "--max-test-torque",
        type=float,
        default=0.10,
        help=(
            "contact-stage closing/model-step torque ceiling during R0, Nm "
            f"(maximum {R0_MAX_CONTACT_TORQUE_NM:.1f})"
        ),
    )
    parser.add_argument(
        "--breakaway-max-torque",
        type=float,
        default=0.30,
        help=(
            "independent free-space breakaway scan ceiling, Nm "
            f"(default: 0.30, maximum {R0_MAX_BREAKAWAY_TORQUE_NM:.1f})"
        ),
    )
    parser.add_argument(
        "--max-test-speed",
        type=float,
        default=8.0,
        help="largest automatically attempted contact speed, %%/s",
    )
    parser.add_argument(
        "--position-tolerance",
        type=float,
        default=R0_POSITION_TOLERANCE_PCT,
        help=(
            "allowed settled rack-position error in opening percent "
            f"(default: {R0_POSITION_TOLERANCE_PCT:.2f})"
        ),
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=None,
        help="run directory; default r0_runs/<timestamp>",
    )
    parser.add_argument(
        "--apply",
        action="store_true",
        help="backup and update --config only if every R0 gate passes",
    )
    parser.add_argument(
        "--yes",
        action="store_true",
        help="skip the initial Enter prompt; physical block prompt is still required",
    )
    return parser.parse_args()


def validate_args(args: argparse.Namespace) -> None:
    if args.left == args.right:
        raise SystemExit("left and right serial numbers must differ")
    if args.baseline_samples < 60:
        raise SystemExit("--baseline-samples must be at least 60")
    if args.cycles < 2:
        raise SystemExit("--cycles must be at least 2")
    if not 1 <= args.breakaway_repeats <= 3:
        raise SystemExit("--breakaway-repeats must be in [1, 3]")
    if not 0 < args.identification_force < args.hard_force:
        raise SystemExit("require 0 < --identification-force < --hard-force")
    if not args.hard_resultant_force > args.hard_force:
        raise SystemExit("--hard-resultant-force must exceed --hard-force")
    if not 0 < args.max_test_torque <= R0_MAX_CONTACT_TORQUE_NM:
        raise SystemExit(
            "--max-test-torque must be in "
            f"(0, {R0_MAX_CONTACT_TORQUE_NM}] Nm"
        )
    if not 0 < args.breakaway_max_torque <= R0_MAX_BREAKAWAY_TORQUE_NM:
        raise SystemExit(
            "--breakaway-max-torque must be in "
            f"(0, {R0_MAX_BREAKAWAY_TORQUE_NM}] Nm"
        )
    if not 0 < args.max_test_speed <= 20:
        raise SystemExit("--max-test-speed must be in (0, 20] %/s")
    if not 0 < args.free_search_speed <= 100:
        raise SystemExit("--free-search-speed must be in (0, 100] %/s")
    if not 0.25 <= args.position_tolerance <= 5.0:
        raise SystemExit("--position-tolerance must be in [0.25, 5.0] %")


def resolve_gripper_calibration(
    requested: Path | None,
) -> tuple[Path, dict[str, float | None]]:
    """Resolve and validate the same live calibration used by gripper_demo."""

    path = (
        DEMO_CALIBRATION_PATH
        if requested is None
        else requested.expanduser().resolve()
    )
    if not path.is_file():
        raise SystemExit(
            f"gripper calibration not found: {path}. Run "
            "python3 examples/gripper_demo.py and complete Re-calibrate first"
        )
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise SystemExit(f"failed to read gripper calibration {path}: {exc}") from exc
    if not isinstance(raw, dict):
        raise SystemExit(f"invalid gripper calibration {path}: expected a JSON object")

    parsed: dict[str, float | None] = {}
    for name in ("angle_close", "angle_open"):
        value = raw.get(name)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise SystemExit(
                f"invalid gripper calibration {path}: {name} must be numeric"
            )
        parsed[name] = float(value)
        if not math.isfinite(parsed[name]):
            raise SystemExit(
                f"invalid gripper calibration {path}: {name} must be finite"
            )
    if math.isclose(parsed["angle_close"], parsed["angle_open"], abs_tol=1e-6):
        raise SystemExit(
            f"invalid gripper calibration {path}: angular travel is zero"
        )

    stroke = raw.get("stroke_mm")
    if stroke is None:
        parsed["stroke_mm"] = None
    elif (
        isinstance(stroke, bool)
        or not isinstance(stroke, (int, float))
        or not math.isfinite(float(stroke))
        or float(stroke) <= 0
    ):
        raise SystemExit(
            f"invalid gripper calibration {path}: stroke_mm must be null or "
            "a positive finite number"
        )
    else:
        parsed["stroke_mm"] = float(stroke)
    return path.resolve(), parsed


def calibrated_force_vector(
    sample,
    calibration: SensorForceCalibration,
) -> np.ndarray:
    resultant = sample.force_resultant
    if resultant is None or resultant.size < 3:
        raise IdentificationAbort(f"{sample.sensor_id}: ForceResultant is missing")
    raw = np.asarray(resultant, dtype=np.float64).reshape(-1)[:3]
    calibrated = (raw - np.asarray(calibration.force_bias_raw)) * np.asarray(
        calibration.force_scale_n_per_raw
    )
    if not np.isfinite(calibrated).all():
        raise IdentificationAbort(f"{sample.sensor_id}: non-finite force")
    return calibrated


def normal_force_from_vector(
    calibrated: np.ndarray,
    calibration: SensorForceCalibration,
) -> float:
    component = float(calibrated[calibration.normal_axis])
    return abs(component) if calibration.normal_force_absolute else max(0.0, component)


def contact_search_overspeed_requires_abort(
    actual_speed_pct_s: float,
    speed_limit_pct_s: float,
    overspeed_duration_s: float,
    overspeed_travel_pct: float,
) -> bool:
    """Reject sustained/runaway motion while tolerating short backlash release."""

    if not all(
        math.isfinite(value) and value >= 0.0
        for value in (
            actual_speed_pct_s,
            speed_limit_pct_s,
            overspeed_duration_s,
            overspeed_travel_pct,
        )
    ):
        raise ValueError("overspeed inputs must be finite and non-negative")
    return actual_speed_pct_s > speed_limit_pct_s and (
        overspeed_duration_s >= R0_OVERSPEED_CONFIRM_S
        or overspeed_travel_pct >= R0_OVERSPEED_MAX_TRAVEL_PCT
    )


class R0Session:
    def __init__(
        self,
        gripper: Gripper,
        reader: SynchronizedTactileReader,
        config: TactileSystemConfig,
        csv_path: Path,
        *,
        hard_force_n: float,
        hard_resultant_force_n: float,
        absolute_torque_cap_nm: float,
        contact_torque_cap_nm: float,
        position_tolerance_pct: float,
    ) -> None:
        self.gripper = gripper
        # R0 is a maintenance program inside this source tree.  The low-level
        # controller is intentionally not exposed by the delivery SDK.
        self.motor = gripper._ctrl
        self.reader = reader
        self.config = config
        self.hard_force_n = hard_force_n
        self.hard_resultant_force_n = hard_resultant_force_n
        self.breakaway_torque_cap_nm = absolute_torque_cap_nm
        self.max_test_torque_nm = max(
            absolute_torque_cap_nm,
            contact_torque_cap_nm,
        )
        self.contact_torque_cap_nm = contact_torque_cap_nm
        self.position_tolerance_pct = position_tolerance_pct
        self.started_s = time.monotonic()
        self._last_force_time_s: float | None = None
        self._left_filtered = 0.0
        self._right_filtered = 0.0
        self._csv_file = csv_path.open("w", encoding="utf-8", newline="")
        self._writer = csv.DictWriter(self._csv_file, fieldnames=CSV_FIELDS)
        self._writer.writeheader()
        self._rows_written = 0
        self._active_torque_nm = 0.0
        self._active_kd = 0.1
        self._active_mode = "hold"
        self._active_reference_opening_pct = math.nan
        self._active_kp = 0.0

        self.tmax_nm = float(gripper._dev.tmax)
        self.torque_lsb = torque_lsb_nm(self.tmax_nm)
        self.open_direction = (
            1.0 if self.motor._angle_open > self.motor._angle_close else -1.0
        )
        self.emergency_relief_torque_nm = min(
            self.max_test_torque_nm,
            max(2.0 * self.torque_lsb, 0.01),
        )
        stroke_mm = self.motor._stroke_mm
        self.stroke_mm = None if stroke_mm is None else float(stroke_mm)
        self.angular_travel_rad = abs(
            float(self.motor._angle_open) - float(self.motor._angle_close)
        )
        self.jacobian_pct_per_rad = 100.0 / self.angular_travel_rad
        self.jacobian_mm_per_rad = (
            None
            if self.stroke_mm is None
            else self.stroke_mm / self.angular_travel_rad
        )
        self.contact_search_kd = 0.5
        self.contact_search_cap_nm = min(
            self.contact_torque_cap_nm,
            R0_MAX_CONTACT_SEARCH_TORQUE_NM,
        )
        self.contact_search_torque_nm = 0.0
        self.contact_hold_torque_nm = 0.0
        self.left_resultant_on_n = 0.001
        self.right_resultant_on_n = 0.001

    def configure_resultant_contact_thresholds(
        self,
        *,
        left_on_n: float,
        right_on_n: float,
    ) -> None:
        if not all(
            math.isfinite(value) and value > 0
            for value in (left_on_n, right_on_n)
        ):
            raise ValueError("resultant contact thresholds must be positive and finite")
        self.left_resultant_on_n = left_on_n
        self.right_resultant_on_n = right_on_n

    def configure_contact_search(
        self,
        maximum_close_breakaway_nm: float,
        *,
        free_search_speed_pct_s: float,
    ) -> None:
        travel_rad = abs(
            float(self.motor._angle_open) - float(self.motor._angle_close)
        )
        free_speed_limit_pct_s = max(3.0, 3.0 * free_search_speed_pct_s)
        self.contact_search_kd = calculate_search_braking_kd(
            contact_torque_cap_nm=self.contact_search_cap_nm,
            calibrated_travel_rad=travel_rad,
            speed_limit_pct_s=free_speed_limit_pct_s,
        )
        self.contact_search_torque_nm = maximum_close_breakaway_nm
        # The global maximum breakaway is a safety-capacity measurement, not
        # the feedforward at every rack position.  The live search identifies
        # local friction and replaces this value at force-contact handoff.
        self.contact_hold_torque_nm = 0.0

    def close(self) -> None:
        self.safe_hold()
        self._csv_file.flush()
        self._csv_file.close()

    def applied_torque(self, requested_nm: float) -> float:
        return quantize_closing_torque(
            requested_nm,
            tmax_nm=self.tmax_nm,
            open_direction=self.open_direction,
        )

    def read(
        self,
        stage: str,
        *,
        cycle: int = 0,
        requested_torque_nm: float | None = None,
        kd: float | None = None,
        enforce_force_limit: bool = True,
    ) -> dict[str, Any]:
        pair = self.reader.read_pair(timeout_s=0.6)
        now_s = time.monotonic()
        left_vector = calibrated_force_vector(pair.left, self.config.left)
        right_vector = calibrated_force_vector(pair.right, self.config.right)
        left_raw = normal_force_from_vector(left_vector, self.config.left)
        right_raw = normal_force_from_vector(right_vector, self.config.right)
        left_magnitude = float(np.linalg.norm(left_vector))
        right_magnitude = float(np.linalg.norm(right_vector))
        pair_time_s = 0.5 * (
            pair.left.host_timestamp_ns + pair.right.host_timestamp_ns
        ) / 1_000_000_000.0
        dt_s = (
            1.0 / 60.0
            if self._last_force_time_s is None
            else max(1e-4, pair_time_s - self._last_force_time_s)
        )
        self._last_force_time_s = pair_time_s
        time_constant = self.config.controller.force_filter_time_constant_s
        alpha = 1.0 - math.exp(-dt_s / time_constant)
        self._left_filtered += alpha * (left_raw - self._left_filtered)
        self._right_filtered += alpha * (right_raw - self._right_filtered)
        motor_state = self.motor.get_state()
        if not motor_state["loop_alive"]:
            reason = motor_state.get("fault_reason") or "unknown motor-loop failure"
            raise IdentificationAbort(
                "DM motor control loop stopped; USB/CAN communication is no "
                f"longer healthy: {reason}. Power-cycle the DM-FDCAN adapter "
                "and motor before rerunning R0"
            )
        velocity = float(motor_state["velocity"])
        closing_velocity_pct_s = (
            -self.open_direction * velocity * self.jacobian_pct_per_rad
        )
        closing_velocity_mm_s = (
            None
            if self.jacobian_mm_per_rad is None
            else -self.open_direction * velocity * self.jacobian_mm_per_rad
        )
        opening_mm_value = motor_state.get("opening_mm")
        command = self._active_torque_nm if requested_torque_nm is None else requested_torque_nm
        active_kd = self._active_kd if kd is None else kd
        row = {
            "time_s": now_s - self.started_s,
            "stage": stage,
            "cycle": cycle,
            "left_force_n": self._left_filtered,
            "right_force_n": self._right_filtered,
            "left_force_raw_n": left_raw,
            "right_force_raw_n": right_raw,
            "left_resultant_magnitude_n": left_magnitude,
            "right_resultant_magnitude_n": right_magnitude,
            "left_fx_n": float(left_vector[0]),
            "left_fy_n": float(left_vector[1]),
            "left_fz_n": float(left_vector[2]),
            "right_fx_n": float(right_vector[0]),
            "right_fy_n": float(right_vector[1]),
            "right_fz_n": float(right_vector[2]),
            "mean_force_n": 0.5 * (self._left_filtered + self._right_filtered),
            "peak_normal_force_n": max(left_raw, right_raw),
            # Match the viewer's |ForceResultant[0:3]| for hard safety even
            # when the configured normal axis is wrong or contact is sheared.
            "safe_force_n": max(left_magnitude, right_magnitude),
            "opening_pct": float(motor_state["opening_pct"]),
            "opening_mm": (
                None
                if opening_mm_value is None
                else float(opening_mm_value)
            ),
            "angle_rad": float(motor_state["angle_rad"]),
            "velocity_rad_s": velocity,
            "closing_velocity_pct_s": closing_velocity_pct_s,
            "closing_velocity_mm_s": closing_velocity_mm_s,
            "motor_closing_torque_nm": closing_torque_from_state(
                motor_state,
                open_direction=self.open_direction,
            ),
            "command_requested_nm": command,
            "command_applied_nm": self.applied_torque(command),
            "motor_kd": active_kd,
            "actuation_mode": self._active_mode,
            "reference_opening_pct": self._active_reference_opening_pct,
            "position_kp": self._active_kp,
            "pair_delta_ms": pair.timestamp_delta_ms,
        }
        self._writer.writerow(row)
        self._rows_written += 1
        if self._rows_written % 10 == 0:
            self._csv_file.flush()
        peak_normal_force_n = row["peak_normal_force_n"]
        if enforce_force_limit and peak_normal_force_n >= self.hard_force_n:
            self.emergency_unload()
            raise SafetyStop(
                f"instant normal force {peak_normal_force_n:.3f} N reached "
                f"the R0 normal-force hard limit {self.hard_force_n:.3f} N"
            )
        if (
            enforce_force_limit
            and row["safe_force_n"] >= self.hard_resultant_force_n
        ):
            self.emergency_unload()
            raise SafetyStop(
                f"instant resultant force {row['safe_force_n']:.3f} N reached "
                "the R0 3-axis resultant hard limit "
                f"{self.hard_resultant_force_n:.3f} N"
            )
        return row

    def command_torque(
        self,
        requested_nm: float,
        kd: float,
        *,
        close_speed_pct_s: float = 0.0,
    ) -> None:
        applied_nm = self.applied_torque(requested_nm)
        if (
            abs(requested_nm) > self.max_test_torque_nm + 1e-12
            or abs(applied_nm) > self.max_test_torque_nm + 1e-12
        ):
            raise SafetyStop(
                f"requested/applied torque {requested_nm:+.4f}/"
                f"{applied_nm:+.4f} Nm exceeds R0 cap "
                f"+/-{self.max_test_torque_nm:.4f} Nm"
            )
        self.motor.set_tactile_torque_reference(
            requested_nm,
            close_speed_pct_s=close_speed_pct_s,
            kd=kd,
            timeout_s=0.20,
        )
        self._active_torque_nm = requested_nm
        self._active_kd = kd
        self._active_mode = "torque"
        self._active_reference_opening_pct = math.nan
        self._active_kp = 0.0

    def command_position_probe(
        self,
        reference_opening_pct: float,
        *,
        close_speed_pct_s: float,
        kp: float,
        kd: float,
        estimated_effort_nm: float,
        torque_limit_nm: float,
    ) -> None:
        """Refresh a bounded compliant position reference for zero-force stalls."""

        if estimated_effort_nm > torque_limit_nm + 1e-12:
            raise SafetyStop(
                f"position-probe effort {estimated_effort_nm:.4f} Nm exceeds "
                f"the active cap {torque_limit_nm:.4f} Nm"
            )
        self.motor.set_tactile_reference(
            reference_opening_pct,
            close_speed_pct_s,
            kp=kp,
            kd=kd,
            torque_limit_nm=torque_limit_nm,
            timeout_s=0.20,
        )
        self._active_torque_nm = estimated_effort_nm
        self._active_kd = kd
        self._active_mode = "position_probe"
        self._active_reference_opening_pct = reference_opening_pct
        self._active_kp = kp

    def apply_torque(
        self,
        requested_nm: float,
        kd: float,
        duration_s: float,
        stage: str,
        *,
        cycle: int = 0,
    ) -> list[dict[str, Any]]:
        deadline = time.monotonic() + duration_s
        rows: list[dict[str, Any]] = []
        while time.monotonic() < deadline:
            self.command_torque(requested_nm, kd)
            rows.append(
                self.read(
                    stage,
                    cycle=cycle,
                    requested_torque_nm=requested_nm,
                    kd=kd,
                )
            )
        return rows

    def safe_hold(self) -> None:
        try:
            self.motor.stop_tactile_torque_reference()
            self.motor.stop_tactile_reference()
        except Exception:
            pass
        self._active_torque_nm = 0.0
        self._active_mode = "hold"
        self._active_reference_opening_pct = math.nan
        self._active_kp = 0.0

    def emergency_unload(self) -> None:
        relief = -self.emergency_relief_torque_nm
        deadline = time.monotonic() + 0.30
        try:
            while time.monotonic() < deadline:
                self.motor.set_tactile_torque_reference(relief, kd=0.1, timeout_s=0.20)
                time.sleep(0.025)
        finally:
            self.safe_hold()

    def move_to_pct(self, opening_pct: float, *, duration_s: float, stage: str) -> None:
        self.safe_hold()
        requested_angle = self.motor._pct_to_rad(opening_pct)
        effective_angle = self.motor._clamp_angle(requested_angle)
        effective_pct = float(self.motor._rad_to_pct(effective_angle))
        command_pct = opening_pct
        maximum_corrections = 5
        corrections_used = 0
        for attempt in range(maximum_corrections + 1):
            move_duration = duration_s if attempt == 0 else 0.30
            self.motor.move_to_pct(command_pct, duration=move_duration)
            deadline = time.monotonic() + max(1.5, move_duration + 1.5)
            stable_since: float | None = None
            last_row: dict[str, Any] | None = None
            while time.monotonic() < deadline:
                row = self.read(stage, cycle=attempt)
                last_row = row
                state = self.motor.get_state()
                stopped = abs(row["velocity_rad_s"]) < 0.05
                if state["traj_done"] and stopped:
                    if stable_since is None:
                        stable_since = time.monotonic()
                    elif time.monotonic() - stable_since >= 0.15:
                        error_pct = effective_pct - row["opening_pct"]
                        if abs(error_pct) <= self.position_tolerance_pct:
                            print(
                                f"  positioned: requested={opening_pct:.1f}% "
                                f"actual={row['opening_pct']:.2f}% "
                                f"error={error_pct:+.2f}% "
                                f"tolerance=±{self.position_tolerance_pct:.2f}% "
                                f"corrections={attempt}"
                            )
                            return
                        break
                else:
                    stable_since = None
            if last_row is None:
                break
            error_pct = effective_pct - last_row["opening_pct"]
            if attempt >= maximum_corrections:
                break
            # Compensate static-friction steady error in command space.  If a
            # small correction cannot break stiction, subsequent iterations
            # accumulate until the position loop produces enough torque.
            next_command_pct = max(0.0, min(100.0, command_pct + error_pct))
            # At 0/100% the public command cannot be biased any farther.  Do
            # not issue the same saturated command five times and pretend it
            # is a correction.
            if math.isclose(next_command_pct, command_pct, abs_tol=1e-9):
                break
            command_pct = next_command_pct
            corrections_used = attempt + 1
            print(
                f"  correcting position: requested={opening_pct:.1f}% "
                f"actual={last_row['opening_pct']:.2f}% "
                f"next_command={command_pct:.2f}%"
            )
        actual = float(self.motor.get_state()["opening_pct"])
        raise IdentificationAbort(
            f"position move to {opening_pct:.1f}% did not settle; "
            f"effective target={effective_pct:.2f}%, actual={actual:.2f}% "
            f"(allowed ±{self.position_tolerance_pct:.2f}%) after "
            f"{corrections_used} corrections"
        )

    def open_for_recontact(self, *, stage: str, travel_pct: float = 4.0) -> None:
        """Actively release a latched contact before a new dynamic trial."""

        current_pct = float(self.motor.get_state()["opening_pct"])
        target_pct = min(95.0, current_pct + travel_pct)
        if target_pct - current_pct < 0.25:
            self.safe_hold()
            return
        self.move_to_pct(target_pct, duration_s=0.5, stage=stage)

    def search_contact(
        self,
        *,
        speed_pct_s: float,
        contact_on_n: float,
        stage: str,
        require_both: bool,
        preload_per_pad_force_n: float | None = None,
    ) -> tuple[dict[str, Any], list[dict[str, Any]]]:
        if (
            preload_per_pad_force_n is not None
            and preload_per_pad_force_n < contact_on_n
        ):
            raise ValueError("preload_per_pad_force_n must not be below contact_on_n")
        minimum = self.config.controller.minimum_opening_pct
        rows: list[dict[str, Any]] = []
        initial_opening = float(self.motor.get_state()["opening_pct"])
        expected_travel_s = max(0.0, initial_opening - minimum) / speed_pct_s
        timeout_s = min(300.0, max(20.0, 1.35 * expected_travel_s + 10.0))
        deadline = time.monotonic() + timeout_s
        # Allow the bounded feedforward ramp to reach the configured torque
        # cap before declaring a mechanical stall.  This is deliberately
        # independent of the global breakaway maximum: local rack friction is
        # learned online without applying a torque step.
        torque_ramp_timeout_s = (
            self.contact_search_cap_nm / R0_SEARCH_TORQUE_RISE_NM_S + 1.0
        )
        motion_deadline = time.monotonic() + max(
            3.0,
            2.0 / speed_pct_s,
            torque_ramp_timeout_s,
        )
        motion_confirmed = False
        free_motion_seen = False
        search_started_s = time.monotonic()
        command_update_s = search_started_s
        search_torque_nm = 0.0
        contact_confirmed_since_s: float | None = None
        preload_confirmed_since_s: float | None = None
        mechanical_stall_since_s: float | None = None
        position_drive_active = False
        bilateral_contact_seen = False
        probe_reference_pct: float | None = None
        probe_kp = 0.0
        probe_velocity_assist_nm = 0.0
        overspeed_since_s: float | None = None
        overspeed_start_opening_pct: float | None = None
        overspeed_peak_pct_s = 0.0
        next_progress_s = search_started_s
        progress_printed = False
        print(
            f"  searching contact: start={initial_opening:.2f}% "
            f"free_speed={speed_pct_s:.2f}%/s "
            f"resultant_on=(L {self.left_resultant_on_n:.4f}, "
            f"R {self.right_resultant_on_n:.4f})N "
            f"normal_fit_on={contact_on_n:.4f}N/pad "
            f"preload_each={0.0 if preload_per_pad_force_n is None else preload_per_pad_force_n:.4f}N "
            f"free_kd={self.contact_search_kd:.2f} "
            f"timeout={timeout_s:.1f}s"
        )
        while time.monotonic() < deadline:
            state = self.motor.get_state()
            opening = float(state["opening_pct"])
            if opening <= minimum + 0.2:
                self.safe_hold()
                raise IdentificationAbort("closing soft limit reached without bilateral contact")
            left_search_force_n = (
                0.0 if not rows else rows[-1]["left_resultant_magnitude_n"]
            )
            right_search_force_n = (
                0.0 if not rows else rows[-1]["right_resultant_magnitude_n"]
            )
            minimum_search_force_n = min(
                left_search_force_n,
                right_search_force_n,
            )
            both_force_contact = bool(
                rows
                and bilateral_contact_frame(
                    left_search_force_n,
                    right_search_force_n,
                    left_on_n=self.left_resultant_on_n,
                    right_on_n=self.right_resultant_on_n,
                )
            )
            # A single pad response is not the grasp event: jaw geometry and
            # backlash can make one side touch first.  Keep the fast bounded
            # approach until the first frame in which both tactile sensors
            # report force.  From that event onward, stay in preload speed.
            current_speed = contact_search_speed(
                speed_pct_s,
                min(speed_pct_s, R0_PRELOAD_SPEED_PCT_S),
                bilateral_contact_seen=bilateral_contact_seen,
                bilateral_contact_now=both_force_contact,
            )
            command_now_s = time.monotonic()
            command_dt_s = min(0.10, command_now_s - command_update_s)
            command_update_s = command_now_s
            measured_before_command_pct_s = (
                0.0
                if not rows
                else rows[-1]["closing_velocity_pct_s"]
            )
            speed_limit_pct_s = max(3.0, 3.0 * current_speed)
            current_kd = min(
                R0_MAX_CONTACT_SEARCH_KD,
                calculate_search_braking_kd(
                    contact_torque_cap_nm=self.contact_search_cap_nm,
                    calibrated_travel_rad=abs(
                        float(self.motor._angle_open)
                        - float(self.motor._angle_close)
                    ),
                    speed_limit_pct_s=speed_limit_pct_s,
                ),
            )
            velocity_assist_nm = (
                current_kd
                * current_speed
                * abs(float(self.motor._angle_open) - float(self.motor._angle_close))
                / 100.0
            )
            maximum_explicit_torque_nm = max(
                0.0,
                self.contact_search_cap_nm - velocity_assist_nm,
            )
            if both_force_contact and probe_reference_pct is not None:
                probe_error_pct = max(
                    0.0,
                    rows[-1]["opening_pct"] - probe_reference_pct,
                )
                probe_effort_nm = min(
                    self.contact_search_cap_nm,
                    probe_kp
                    * probe_error_pct
                    * abs(float(self.motor._angle_open) - float(self.motor._angle_close))
                    / 100.0
                    + probe_velocity_assist_nm,
                )
                search_torque_nm = max(search_torque_nm, probe_effort_nm)
                probe_reference_pct = None
            if both_force_contact and preload_per_pad_force_n is not None:
                if measured_before_command_pct_s > 1.25 * current_speed:
                    search_torque_nm -= R0_SEARCH_TORQUE_FALL_NM_S * command_dt_s
                elif minimum_search_force_n < preload_per_pad_force_n:
                    search_torque_nm += (
                        R0_PRELOAD_TORQUE_RATE_NM_S * command_dt_s
                    )
            elif not position_drive_active:
                search_torque_nm = adapt_search_torque(
                    search_torque_nm,
                    measured_close_speed_pct_s=measured_before_command_pct_s,
                    target_close_speed_pct_s=current_speed,
                    elapsed_s=command_dt_s,
                    maximum_torque_nm=maximum_explicit_torque_nm,
                    rise_rate_nm_s=R0_SEARCH_TORQUE_RISE_NM_S,
                    fall_rate_nm_s=R0_SEARCH_TORQUE_FALL_NM_S,
                )
            search_torque_nm = min(
                max(0.0, search_torque_nm),
                maximum_explicit_torque_nm,
            )
            if position_drive_active and not both_force_contact:
                if probe_reference_pct is None:
                    probe_reference_pct = opening
                probe_reference_pct = advance_closing_reference(
                    probe_reference_pct,
                    close_speed_pct_s=current_speed,
                    elapsed_s=command_dt_s,
                    minimum_opening_pct=minimum,
                )
                # Do not accumulate a hidden reference far beyond the
                # controller's two-percent lead.  If the block moves or is
                # removed, the saved reference therefore cannot cause a large
                # position jump.
                probe_reference_pct = max(
                    minimum,
                    opening - R0_POSITION_REFERENCE_LEAD_PCT,
                    probe_reference_pct,
                )
                probe_control_kd = min(current_kd, R0_POSITION_DRIVE_MAX_KD)
                probe_kp, probe_velocity_assist_nm = calculate_bounded_probe_kp(
                    contact_torque_cap_nm=self.contact_search_cap_nm,
                    calibrated_travel_rad=abs(
                        float(self.motor._angle_open) - float(self.motor._angle_close)
                    ),
                    kd=probe_control_kd,
                    close_speed_pct_s=current_speed,
                    reference_lead_pct=R0_POSITION_REFERENCE_LEAD_PCT,
                )
                probe_error_pct = max(0.0, opening - probe_reference_pct)
                estimated_probe_effort_nm = min(
                    self.contact_search_cap_nm,
                    probe_kp
                    * probe_error_pct
                    * abs(float(self.motor._angle_open) - float(self.motor._angle_close))
                    / 100.0
                    + probe_velocity_assist_nm,
                )
                self.command_position_probe(
                    probe_reference_pct,
                    close_speed_pct_s=current_speed,
                    kp=probe_kp,
                    kd=probe_control_kd,
                    estimated_effort_nm=estimated_probe_effort_nm,
                    torque_limit_nm=self.contact_search_cap_nm,
                )
            else:
                self.command_torque(
                    search_torque_nm,
                    current_kd,
                    close_speed_pct_s=current_speed,
                )
            row = self.read(stage)
            rows.append(row)
            now_s = time.monotonic()
            measured_close_speed_pct_s = row["closing_velocity_pct_s"]
            if measured_close_speed_pct_s >= max(0.50, 0.25 * speed_pct_s):
                free_motion_seen = True
            left_tactile_now = (
                row["left_resultant_magnitude_n"] >= self.left_resultant_on_n
            )
            right_tactile_now = (
                row["right_resultant_magnitude_n"] >= self.right_resultant_on_n
            )
            bilateral_tactile_now = left_tactile_now and right_tactile_now
            if bilateral_tactile_now and not bilateral_contact_seen:
                bilateral_contact_seen = True
                deadline = max(
                    deadline,
                    now_s + R0_POST_TOUCH_ALIGNMENT_TIMEOUT_S,
                )
                if progress_printed:
                    print()
                print(
                    "  first bilateral tactile frame detected; switching to "
                    "bounded preload and extending the stabilization window by "
                    f"{R0_POST_TOUCH_ALIGNMENT_TIMEOUT_S:.1f}s"
                )
                next_progress_s = now_s
            mechanical_stall_now = (
                (motion_confirmed and free_motion_seen)
                and not bilateral_contact_seen
                and search_torque_nm >= 2.0 * self.torque_lsb
                and measured_close_speed_pct_s
                < max(0.15, 0.10 * speed_pct_s)
            )
            # At some rack positions stiction can prevent even the initial
            # 0.15% encoder displacement.  Once the adaptive feedforward has
            # reached its available budget, enter the same bounded position
            # drive instead of waiting for a motion-confirmation condition
            # that can never become true.
            feedforward_stalled_now = (
                not motion_confirmed
                and not bilateral_contact_seen
                and maximum_explicit_torque_nm > 0
                and search_torque_nm
                >= maximum_explicit_torque_nm - 0.5 * self.torque_lsb
                and measured_close_speed_pct_s < max(0.15, 0.10 * speed_pct_s)
            )
            mechanical_stall_now = mechanical_stall_now or feedforward_stalled_now
            if mechanical_stall_now:
                if mechanical_stall_since_s is None:
                    mechanical_stall_since_s = now_s
                elif (
                    not position_drive_active
                    and now_s - mechanical_stall_since_s
                    >= R0_MECHANICAL_STALL_CONFIRM_S
                ):
                    position_drive_active = True
                    if progress_printed:
                        print()
                    print(
                        "  rack stiction detected without tactile contact at "
                        f"open={row['opening_pct']:.2f}%; switching to "
                        f"{speed_pct_s:.2f}%/s torque-bounded position drive"
                    )
                    next_progress_s = now_s
            else:
                mechanical_stall_since_s = None
            if measured_close_speed_pct_s > speed_limit_pct_s:
                if overspeed_since_s is None:
                    overspeed_since_s = now_s
                    overspeed_start_opening_pct = float(row["opening_pct"])
                    overspeed_peak_pct_s = measured_close_speed_pct_s
                else:
                    overspeed_peak_pct_s = max(
                        overspeed_peak_pct_s,
                        measured_close_speed_pct_s,
                    )
                overspeed_duration_s = now_s - overspeed_since_s
                assert overspeed_start_opening_pct is not None
                overspeed_travel_pct = max(
                    0.0,
                    overspeed_start_opening_pct - float(row["opening_pct"]),
                )
                if contact_search_overspeed_requires_abort(
                    measured_close_speed_pct_s,
                    speed_limit_pct_s,
                    overspeed_duration_s,
                    overspeed_travel_pct,
                ):
                    self.emergency_unload()
                    raise IdentificationAbort(
                        "contact search actual closing speed remained outside "
                        "its safety envelope: "
                        f"command={current_speed:.2f}%/s, "
                        f"peak={overspeed_peak_pct_s:.2f}%/s, "
                        f"limit={speed_limit_pct_s:.2f}%/s, "
                        f"duration={overspeed_duration_s:.3f}s, "
                        f"travel={overspeed_travel_pct:.3f}%"
                    )
            else:
                overspeed_since_s = None
                overspeed_start_opening_pct = None
                overspeed_peak_pct_s = 0.0
            if now_s >= next_progress_s:
                elapsed_s = now_s - search_started_s
                closed_pct = max(0.0, initial_opening - row["opening_pct"])
                limit_eta_s = max(
                    0.0,
                    (row["opening_pct"] - minimum) / max(current_speed, 1e-6),
                )
                loaded_text = (
                    "both"
                    if (
                        row["left_resultant_magnitude_n"]
                        >= self.left_resultant_on_n
                        and row["right_resultant_magnitude_n"]
                        >= self.right_resultant_on_n
                    )
                    else (
                        "left"
                        if row["left_resultant_magnitude_n"]
                        >= self.left_resultant_on_n
                        else (
                            "right"
                            if row["right_resultant_magnitude_n"]
                            >= self.right_resultant_on_n
                            else "none"
                        )
                    )
                )
                if (
                    row["left_resultant_magnitude_n"]
                    >= self.left_resultant_on_n
                    and row["right_resultant_magnitude_n"]
                    >= self.right_resultant_on_n
                ):
                    search_phase = (
                        "preload"
                        if (
                            preload_per_pad_force_n is not None
                            and min(
                                row["left_resultant_magnitude_n"],
                                row["right_resultant_magnitude_n"],
                            )
                            < preload_per_pad_force_n
                        )
                        else "confirm"
                    )
                elif (
                    row["left_resultant_magnitude_n"]
                    >= self.left_resultant_on_n
                    or row["right_resultant_magnitude_n"]
                    >= self.right_resultant_on_n
                ):
                    search_phase = "align"
                elif position_drive_active:
                    search_phase = "drive"
                else:
                    search_phase = "free"
                reference_text = (
                    f"ref={probe_reference_pct:6.2f}%  "
                    if probe_reference_pct is not None
                    else ""
                )
                print(
                    "  contact search "
                    f"t={elapsed_s:6.1f}s  "
                    f"open={row['opening_pct']:6.2f}%  "
                    f"closed={closed_pct:6.2f}%  "
                    f"v={measured_close_speed_pct_s:+5.2f}%/s  "
                    f"effort={row['command_requested_nm']:6.3f}Nm  "
                    f"kd={row['motor_kd']:4.2f}  "
                    f"Ln={row['left_force_n']:7.4f}N  "
                    f"Rn={row['right_force_n']:7.4f}N  "
                    f"|F|=({row['left_resultant_magnitude_n']:.3f},"
                    f"{row['right_resultant_magnitude_n']:.3f})N  "
                    f"loaded={loaded_text:5s}  "
                    f"mode={search_phase:7s}  "
                    f"{reference_text}"
                    f"limit<={limit_eta_s:6.1f}s    ",
                    end="\r",
                    flush=True,
                )
                progress_printed = True
                next_progress_s = now_s + 0.5
            if initial_opening - row["opening_pct"] >= 0.15:
                motion_confirmed = True
            if not motion_confirmed and time.monotonic() >= motion_deadline:
                if progress_printed:
                    print()
                self.safe_hold()
                raise IdentificationAbort(
                    "contact search did not start moving after adaptive torque "
                    f"reached its limit; maximum measured free-space breakaway="
                    f"{self.contact_search_torque_nm:.3f} Nm"
                )
            left = row["left_resultant_magnitude_n"] >= self.left_resultant_on_n
            right = row["right_resultant_magnitude_n"] >= self.right_resultant_on_n
            contact_condition = (left and right) if require_both else (left or right)
            if contact_condition:
                if contact_confirmed_since_s is None:
                    contact_confirmed_since_s = now_s
            else:
                contact_confirmed_since_s = None
            contact_confirmed = (
                contact_confirmed_since_s is not None
                and now_s - contact_confirmed_since_s >= R0_CONTACT_CONFIRM_S
            )
            preload_reached = (
                preload_per_pad_force_n is None
                or bilateral_preload_reached(
                    row["left_resultant_magnitude_n"],
                    row["right_resultant_magnitude_n"],
                    target_per_pad_n=preload_per_pad_force_n,
                )
            )
            if contact_confirmed and preload_reached:
                if preload_confirmed_since_s is None:
                    preload_confirmed_since_s = now_s
            else:
                preload_confirmed_since_s = None
            ready_for_handoff = (
                preload_confirmed_since_s is not None
                and now_s - preload_confirmed_since_s >= R0_PRELOAD_CONFIRM_S
            )
            if ready_for_handoff:
                if progress_printed:
                    print()
                opening_text = f"open={row['opening_pct']:.2f}%"
                if row["opening_mm"] is not None:
                    opening_text += f" ({row['opening_mm']:.2f}mm)"
                print(
                    f"  force contact confirmed: {opening_text} "
                    f"Ln={row['left_force_n']:.4f}N "
                    f"Rn={row['right_force_n']:.4f}N "
                    f"|F|=({row['left_resultant_magnitude_n']:.4f},"
                    f"{row['right_resultant_magnitude_n']:.4f})N"
                )
                # At near-zero actual velocity the MIT damping branch adds
                # ``Kd*dq_des`` to the explicit feedforward. Preserve that
                # total closing effort when dq_des is set to zero, otherwise
                # the newly established preload can drop at handoff.
                handoff_torque = (
                    min(
                        self.contact_torque_cap_nm,
                        self.contact_search_cap_nm,
                        search_torque_nm + velocity_assist_nm,
                    )
                    if require_both
                    else 0.0
                )
                if require_both:
                    self.contact_hold_torque_nm = handoff_torque
                self.command_torque(handoff_torque, 0.1)
                return row, rows
        if progress_printed:
            print()
        self.safe_hold()
        left_peak_normal = max(
            (row["left_force_raw_n"] for row in rows),
            default=0.0,
        )
        right_peak_normal = max(
            (row["right_force_raw_n"] for row in rows),
            default=0.0,
        )
        left_peak_magnitude = max(
            (row["left_resultant_magnitude_n"] for row in rows),
            default=0.0,
        )
        right_peak_magnitude = max(
            (row["right_resultant_magnitude_n"] for row in rows),
            default=0.0,
        )
        raise IdentificationAbort(
            "bilateral resultant-force contact did not stabilize before the "
            "bounded search timeout; peaks: "
            f"Ln={left_peak_normal:.4f} N, Rn={right_peak_normal:.4f} N, "
            f"|F|=({left_peak_magnitude:.4f}, {right_peak_magnitude:.4f}) N, "
            f"final torque={search_torque_nm:.4f} Nm"
        )


def wait_for_confirmation(prompt: str) -> None:
    response = input(f"\n{prompt}\nPress Enter when ready, or type q to abort: ").strip().lower()
    if response == "q":
        raise IdentificationAbort("operator aborted")


def torque_levels(
    session: R0Session,
    maximum_nm: float,
    *,
    step_codes: int = 1,
) -> list[float]:
    if step_codes < 1:
        raise ValueError("step_codes must be positive")
    levels: list[float] = []
    requested = 0.0
    while requested <= maximum_nm + 1e-12:
        applied = session.applied_torque(requested)
        if (
            abs(applied) <= maximum_nm + 1e-12
            and (
                not levels
                or not math.isclose(
                    applied,
                    session.applied_torque(levels[-1]),
                    abs_tol=1e-12,
                )
            )
        ):
            levels.append(requested)
        requested += step_codes * session.torque_lsb
    if len(levels) < 2:
        raise IdentificationAbort("R0 torque cap contains fewer than two MIT torque codes")
    return levels


def identify_breakaway(
    session: R0Session,
    *,
    kd: float = 0.05,
    repeats: int = 1,
) -> dict[str, Any]:
    result: dict[str, Any] = {
        "close_nm": [],
        "open_nm": [],
        "position_checks": [],
    }
    positions = (25.0, 50.0, 75.0)
    levels = torque_levels(session, session.breakaway_torque_cap_nm)
    for opening in positions:
        for direction, key in ((1.0, "close_nm"), (-1.0, "open_nm")):
            for repeat in range(repeats):
                session.move_to_pct(opening, duration_s=0.6, stage="breakaway_position")
                # Position holding can leave elastic preload.  Enter the same
                # damped zero-torque mode used by the scan and wait for that
                # preload to relax before defining the breakaway origin.
                settle_rows = session.apply_torque(
                    0.0,
                    kd,
                    0.45,
                    "breakaway_settle",
                    cycle=repeat,
                )
                settle_tail = settle_rows[-min(6, len(settle_rows)) :]
                settle_span = max(row["angle_rad"] for row in settle_tail) - min(
                    row["angle_rad"] for row in settle_tail
                )
                settle_velocity = max(
                    abs(row["velocity_rad_s"]) for row in settle_tail
                )
                if settle_span > 0.0015 or settle_velocity > 0.04:
                    session.safe_hold()
                    raise IdentificationAbort(
                        f"gripper did not settle at {opening:.1f}% before "
                        f"{key[:-3]} breakaway scan"
                    )
                initial_angle = float(np.median(
                    [row["angle_rad"] for row in settle_tail]
                ))
                actual_opening = float(np.median(
                    [row["opening_pct"] for row in settle_tail]
                ))
                if abs(actual_opening - opening) > session.position_tolerance_pct:
                    session.safe_hold()
                    raise IdentificationAbort(
                        f"breakaway position verification failed: requested "
                        f"{opening:.1f}%, actual {actual_opening:.2f}% "
                        f"(allowed ±{session.position_tolerance_pct:.2f}%)"
                    )
                detected: float | None = None
                consecutive = 0
                for magnitude in levels:
                    command = direction * magnitude
                    rows = session.apply_torque(
                        command,
                        kd,
                        0.16,
                        f"breakaway_{key[:-3]}",
                        cycle=repeat,
                    )
                    for row in rows:
                        expected_angle_sign = -session.open_direction * direction
                        directional_displacement = expected_angle_sign * (
                            row["angle_rad"] - initial_angle
                        )
                        directional_velocity = (
                            expected_angle_sign * row["velocity_rad_s"]
                        )
                        moved = directional_displacement >= 0.003
                        moving = directional_velocity >= 0.03
                        consecutive = consecutive + 1 if moved or moving else 0
                        if consecutive >= 2:
                            detected = abs(float(row["command_applied_nm"]))
                            break
                    if detected is not None:
                        break
                session.safe_hold()
                if detected is None:
                    raise IdentificationAbort(
                        f"{key[:-3]} breakaway was not reached below the R0 torque cap"
                    )
                result[key].append(detected)
                result["position_checks"].append(
                    {
                        "requested_opening_pct": opening,
                        "actual_opening_pct": actual_opening,
                        "direction": key[:-3],
                        "repeat": repeat + 1,
                    }
                )
                print(
                    f"  breakaway {key[:-3]:5s} at {opening:4.0f}% "
                    f"(actual {actual_opening:5.2f}%) "
                    f"repeat {repeat + 1}: {detected:.5f} Nm"
                )
    return result


def static_transmission_sweep(
    session: R0Session,
    *,
    contact_on_n: float,
    identification_force_n: float,
    cycles: int,
    free_search_speed_pct_s: float,
) -> tuple[
    list[dict[str, Any]],
    dict[float, list[float]],
    list[list[float]],
    list[float],
    float,
]:
    levels = torque_levels(
        session,
        session.contact_torque_cap_nm,
        step_codes=R0_STATIC_TORQUE_STEP_CODES,
    )
    if len(levels) < 3:
        raise IdentificationAbort(
            "contact torque cap leaves fewer than three levels above measured stiction"
        )
    stable_rows: list[dict[str, Any]] = []
    force_by_level: dict[float, list[float]] = defaultdict(list)
    individual_plateaus: list[list[float]] = []
    contact_openings: list[float] = []
    cycle_maximum_forces: list[float] = []
    for cycle in range(cycles):
        contact, _ = session.search_contact(
            speed_pct_s=free_search_speed_pct_s,
            contact_on_n=contact_on_n,
            stage="static_contact_search",
            require_both=True,
            preload_per_pad_force_n=max(
                4.0 * contact_on_n,
                min(0.10, 0.10 * identification_force_n),
            ),
        )
        contact_openings.append(float(contact["opening_pct"]))
        handoff_torque_nm = session._active_torque_nm
        capture_rows = session.apply_torque(
            handoff_torque_nm,
            0.1,
            0.55,
            "static_contact_capture",
            cycle=cycle,
        )
        capture_tail = capture_rows[len(capture_rows) // 2 :]
        capture_left = float(np.median([row["left_force_n"] for row in capture_tail]))
        capture_right = float(np.median([row["right_force_n"] for row in capture_tail]))
        capture_ratio = bilateral_force_ratio(capture_left, capture_right)
        capture_imbalanced = (
            max(capture_left, capture_right)
            >= R0_MIN_IMBALANCE_WARNING_FORCE_N
            and capture_ratio < R0_IMBALANCE_WARNING_RATIO
        )
        if capture_imbalanced:
            print(
                "  warning: contact load is strongly imbalanced: "
                f"L={capture_left:.3f} N R={capture_right:.3f} N "
                f"ratio={capture_ratio:.3f}; continuing under the independent "
                "normal-force, resultant-force and torque hard limits"
            )
        if capture_left >= contact_on_n and capture_right >= contact_on_n:
            print(
                f"  contact stabilized: L={capture_left:.4f} N "
                f"R={capture_right:.4f} N ratio={capture_ratio:.2f}"
            )
        else:
            print(
                "  tactile force relaxed after stopping: "
                f"L={capture_left:.4f} N R={capture_right:.4f} N; "
                "position is stable, continuing the bounded torque ramp"
            )
        previous_opening = float(
            np.median([row["opening_pct"] for row in capture_tail])
        )
        reached = False
        used_levels: list[float] = []
        plateau_summaries: list[dict[str, float]] = []
        cycle_levels = [
            level
            for level in levels
            if session.applied_torque(level)
            >= session.applied_torque(handoff_torque_nm) - 1e-12
        ]
        if len(cycle_levels) < 3:
            session.emergency_unload()
            raise IdentificationAbort(
                "contact preload consumed nearly the entire R0 torque range; "
                f"handoff={session.applied_torque(handoff_torque_nm):.5f} Nm, "
                f"cap={session.applied_torque(session.contact_torque_cap_nm):.5f} Nm"
            )
        for requested in cycle_levels:
            rows = session.apply_torque(
                requested,
                0.1,
                0.55,
                "static_loading",
                cycle=cycle,
            )
            tail = rows[len(rows) // 2 :]
            median_left = float(np.median([row["left_force_n"] for row in tail]))
            median_right = float(np.median([row["right_force_n"] for row in tail]))
            median_opening = float(np.median([row["opening_pct"] for row in tail]))
            peak_velocity = max(abs(row["velocity_rad_s"]) for row in rows)
            contact_min = min(median_left, median_right)
            bilateral_contact = contact_min >= contact_on_n
            force_ratio = bilateral_force_ratio(median_left, median_right)
            force_imbalanced = (
                max(median_left, median_right)
                >= R0_MIN_IMBALANCE_WARNING_FORCE_N
                and force_ratio < R0_IMBALANCE_WARNING_RATIO
            )
            # Closing motion after force relaxation can be backlash take-up or
            # the requested re-probing.  Allow a bounded amount instead of
            # reporting it as slip.  Outward motion remains a tighter gate.
            opening_delta = median_opening - previous_opening
            opening_jump = (
                opening_delta > 0.75
                or opening_delta
                < -max(3.0, 2.0 * session.position_tolerance_pct)
            )
            velocity_jump = peak_velocity > 0.90
            if opening_jump or velocity_jump:
                session.emergency_unload()
                reasons = []
                if opening_jump:
                    reasons.append(
                        f"opening jumped {median_opening - previous_opening:+.2f}%"
                    )
                if velocity_jump:
                    reasons.append(f"motor speed peaked at {peak_velocity:.3f} rad/s")
                raise IdentificationAbort(
                    f"test block slipped or moved at "
                    f"{session.applied_torque(requested):.5f} Nm: "
                    + ", ".join(reasons)
                    + "; support the block on a table/fixture and align both "
                    "tactile faces parallel"
                )
            previous_opening = median_opening
            for row in tail:
                if bilateral_contact:
                    stable_rows.append(row)
                    force_by_level[float(row["command_applied_nm"])].append(
                        float(row["mean_force_n"])
                    )
            if bilateral_contact:
                individual_plateaus.append(
                    [float(row["mean_force_n"]) for row in tail]
                )
            used_levels.append(requested)
            mean_force = float(np.median([row["mean_force_n"] for row in tail]))
            if bilateral_contact:
                plateau_summaries.append(
                    {
                        "torque_nm": session.applied_torque(requested),
                        "mean_force_n": mean_force,
                        "left_force_n": median_left,
                        "right_force_n": median_right,
                    }
                )
            if not bilateral_contact:
                contact_text = "seeking bilateral force"
            elif force_imbalanced:
                contact_text = "bilateral, imbalanced"
            else:
                contact_text = "bilateral"
            print(
                f"  cycle {cycle + 1}/{cycles} tau={session.applied_torque(requested):+.5f} "
                f"F={mean_force:.3f} N "
                f"(L={median_left:.3f}, R={median_right:.3f}) {contact_text}",
                end="\r",
                flush=True,
            )
            if bilateral_contact and mean_force >= identification_force_n:
                reached = True
                break
        print()
        if not plateau_summaries:
            raise IdentificationAbort(
                "the bounded torque ramp reached its cap without a stable "
                "bilateral tactile force sample; motor stall alone is not "
                "treated as tactile contact. Check the raw ForceResultant "
                "channels and whether the load passes through both tactile pads"
            )
        cycle_minimum = min(
            summary["mean_force_n"] for summary in plateau_summaries
        )
        cycle_maximum = max(
            summary["mean_force_n"] for summary in plateau_summaries
        )
        cycle_span = cycle_maximum - cycle_minimum
        minimum_required_span = max(0.01, 2.0 * contact_on_n)
        if cycle_span < minimum_required_span:
            raise IdentificationAbort(
                "contact torque sweep produced too little force excitation for "
                f"identification: span={cycle_span:.4f} N, required>="
                f"{minimum_required_span:.4f} N; the load may be bypassing the "
                "tactile pad or the contact torque cap may be too low"
            )
        cycle_maximum_forces.append(cycle_maximum)
        if not reached:
            maximum = max(
                plateau_summaries,
                key=lambda summary: summary["mean_force_n"],
            )
            print(
                f"  requested {identification_force_n:.3f} N was not reached; "
                f"using the measured range up to "
                f"{maximum['mean_force_n']:.3f} N "
                f"(L={maximum['left_force_n']:.3f}, "
                f"R={maximum['right_force_n']:.3f}) at "
                f"{maximum['torque_nm']:.5f} Nm"
            )
        for requested in reversed(used_levels[:-1]):
            # Unload gradually so the mechanism is not released abruptly, but
            # do not merge these rows into the feedforward fit. Rack friction
            # and backlash create a separate hysteresis branch: at a low
            # unloading torque the pads may still retain the force established
            # at the cycle peak. Pooling that retained force with the loading
            # branch can mathematically reverse the identified slope.
            session.apply_torque(
                requested,
                0.1,
                0.40,
                "static_unloading",
                cycle=cycle,
            )
        session.apply_torque(
            -min(session.contact_torque_cap_nm, 2.0 * session.torque_lsb),
            0.1,
            0.25,
            "static_release",
            cycle=cycle,
        )
        session.safe_hold()
        release_pct = min(95.0, float(session.motor.get_state()["opening_pct"]) + 4.0)
        session.move_to_pct(release_pct, duration_s=0.5, stage="static_reset")
    # The force range is considered repeatable only up to the weakest cycle,
    # not the largest single observed value.
    achieved_force_n = min(cycle_maximum_forces)
    return (
        stable_rows,
        dict(force_by_level),
        individual_plateaus,
        contact_openings,
        achieved_force_n,
    )


def identify_motor_kd(
    session: R0Session,
    *,
    contact_on_n: float,
    target_force_n: float,
    hold_torque_nm: float,
    noise_sigma_n: float,
) -> tuple[KdScore, list[KdScore]]:
    scores: list[KdScore] = []
    step_requested = min(
        session.contact_torque_cap_nm,
        hold_torque_nm + session.torque_lsb,
    )
    if math.isclose(
        session.applied_torque(step_requested),
        session.applied_torque(hold_torque_nm),
        abs_tol=1e-12,
    ):
        step_requested += session.torque_lsb
    if step_requested > session.contact_torque_cap_nm:
        raise IdentificationAbort("no distinct torque code remains for motor_kd scan")
    for kd in (0.0, 0.025, 0.05, 0.10, 0.20, 0.40):
        session.open_for_recontact(stage="kd_contact_reset")
        session.search_contact(
            speed_pct_s=R0_FREE_SEARCH_SPEED_PCT_S,
            contact_on_n=contact_on_n,
            stage="kd_contact_search",
            require_both=True,
            preload_per_pad_force_n=max(
                4.0 * contact_on_n,
                min(0.10, target_force_n),
            ),
        )
        session.apply_torque(hold_torque_nm, kd, 0.7, "kd_baseline")
        session.apply_torque(step_requested, kd, 0.35, "kd_step")
        tail = session.apply_torque(hold_torque_nm, kd, 0.9, "kd_tail")
        selected = tail[len(tail) // 3 :]
        score = score_kd_response(
            kd,
            [row["mean_force_n"] for row in selected],
            [row["velocity_rad_s"] for row in selected],
            target_force_n=target_force_n,
            noise_sigma_n=noise_sigma_n,
        )
        scores.append(score)
        print(
            f"  kd={kd:.3f}: p2p={score.force_tail_peak_to_peak_n:.3f} N "
            f"retention={score.force_retention_ratio:.2f} "
            f"vel_rms={score.velocity_rms_rad_s:.4f} rad/s "
            f"{'PASS' if score.passed else 'FAIL'}"
        )
        session.safe_hold()
    return choose_motor_kd(scores), scores


def identify_force_plant(
    session: R0Session,
    *,
    contact_on_n: float,
    hold_torque_nm: float,
    kd: float,
    noise_sigma_n: float,
    excitation_torque_nm: float,
):
    if not math.isfinite(excitation_torque_nm) or excitation_torque_nm <= 0.0:
        raise ValueError("excitation_torque_nm must be positive and finite")
    attempted_applied_steps: set[float] = set()
    failures: list[str] = []
    for attempt, multiplier in enumerate((1.0, 2.0, 4.0), start=1):
        session.open_for_recontact(stage="plant_contact_reset")
        session.search_contact(
            speed_pct_s=R0_FREE_SEARCH_SPEED_PCT_S,
            contact_on_n=contact_on_n,
            stage="plant_contact_search",
            require_both=True,
            preload_per_pad_force_n=max(
                4.0 * contact_on_n,
                0.05,
            ),
        )
        baseline = session.apply_torque(
            hold_torque_nm,
            kd,
            0.8,
            "plant_baseline",
            cycle=attempt - 1,
        )
        step_requested = min(
            session.contact_torque_cap_nm,
            hold_torque_nm + multiplier * excitation_torque_nm,
        )
        applied_step_nm = (
            session.applied_torque(step_requested)
            - session.applied_torque(hold_torque_nm)
        )
        if applied_step_nm <= 0.0 or any(
            math.isclose(applied_step_nm, previous, abs_tol=1e-12)
            for previous in attempted_applied_steps
        ):
            session.safe_hold()
            continue
        attempted_applied_steps.add(applied_step_nm)
        print(
            f"  plant excitation {attempt}/3: "
            f"delta_tau={applied_step_nm:.5f} Nm"
        )
        step_time_s = baseline[-1]["time_s"]
        response = session.apply_torque(
            step_requested,
            kd,
            1.5,
            "plant_step",
            cycle=attempt - 1,
        )
        rows = baseline + response
        try:
            model = fit_first_order_dead_time(
                [row["time_s"] for row in rows],
                [row["mean_force_n"] for row in rows],
                step_time_s=step_time_s,
                torque_before_nm=session.applied_torque(hold_torque_nm),
                torque_after_nm=session.applied_torque(step_requested),
                noise_sigma_n=noise_sigma_n,
            )
        except ValueError as exc:
            failures.append(f"{applied_step_nm:.5f} Nm: {exc}")
            print(f"  response not resolvable ({exc}); retrying with a larger step")
            session.safe_hold()
            continue
        sample_period = float(np.median(np.diff([row["time_s"] for row in rows])))
        return model, sample_period
    detail = "; ".join(failures) if failures else "no distinct torque step available"
    raise IdentificationAbort(
        "force-plant response could not be identified after adaptive excitation: "
        + detail
    )


def identify_stiffness(
    stable_rows: Iterable[dict[str, Any]],
    contact_openings_pct: list[float],
    *,
    contact_on_n: float,
) -> float:
    rows = list(stable_rows)
    estimates: list[float] = []
    for cycle, contact_opening in enumerate(contact_openings_pct):
        selected = [row for row in rows if int(row["cycle"]) == cycle]
        try:
            estimates.append(
                estimate_contact_stiffness(
                    [row["opening_pct"] for row in selected],
                    [row["peak_normal_force_n"] for row in selected],
                    contact_opening_position=contact_opening,
                    minimum_force_n=contact_on_n,
                )
            )
        except ValueError:
            continue
    if not estimates:
        raise IdentificationAbort(
            "encoder motion during contact was below the stiffness-identification resolution"
        )
    return max(estimates)


def run_speed_trial(
    session: R0Session,
    *,
    speed_pct_s: float,
    contact_on_n: float,
    release_torque_nm: float,
    trial: int,
) -> dict[str, float]:
    start_opening = float(session.motor.get_state()["opening_pct"])
    open_target = min(95.0, start_opening + 5.0)
    session.move_to_pct(open_target, duration_s=0.5, stage="speed_reset")
    contact, search_rows = session.search_contact(
        speed_pct_s=speed_pct_s,
        contact_on_n=contact_on_n,
        stage=f"speed_{speed_pct_s:.3f}_search",
        require_both=False,
    )
    detection_time = float(contact["time_s"])
    relief_rows = session.apply_torque(
        -release_torque_nm,
        0.1,
        0.35,
        f"speed_{speed_pct_s:.3f}_relief",
        cycle=trial,
    )
    session.safe_hold()
    all_rows = search_rows + relief_rows
    noise_touch = max(contact_on_n / 5.0, 1e-6)
    onset_candidates = [
        row for row in search_rows if row["peak_normal_force_n"] >= noise_touch
    ]
    onset_time = float(onset_candidates[0]["time_s"]) if onset_candidates else detection_time
    initial_closing = max(
        0.01,
        float(np.median([row["closing_velocity_pct_s"] for row in search_rows[-5:]])),
    )
    response = next(
        (
            row
            for row in relief_rows
            if row["closing_velocity_pct_s"] <= 0.2 * initial_closing
            or row["peak_normal_force_n"]
            < 0.8 * contact["peak_normal_force_n"]
        ),
        relief_rows[-1],
    )
    response_time = float(response["time_s"])
    delay = max(0.0, response_time - onset_time)
    deceleration = initial_closing / max(response_time - detection_time, 1e-3)
    return {
        "speed_pct_s": speed_pct_s,
        "touch_force_n": float(contact["peak_normal_force_n"]),
        "peak_force_n": max(
            float(row["peak_normal_force_n"]) for row in all_rows
        ),
        "delay_s": delay,
        "deceleration_pct_s2": deceleration,
    }


def identify_contact_speed(
    session: R0Session,
    *,
    contact_on_n: float,
    hard_force_n: float,
    max_test_speed_pct_s: float,
    release_torque_nm: float,
    stiffness_n_per_pct: float,
):
    speed = 0.5
    passing: list[dict[str, float]] = []
    all_trials: list[dict[str, float]] = []
    while speed <= max_test_speed_pct_s + 1e-9:
        speed_trials: list[dict[str, float]] = []
        for trial in range(3):
            result = run_speed_trial(
                session,
                speed_pct_s=speed,
                contact_on_n=contact_on_n,
                release_torque_nm=release_torque_nm,
                trial=trial,
            )
            speed_trials.append(result)
            all_trials.append(result)
            print(
                f"  speed={speed:.2f}%/s trial={trial + 1} "
                f"touch={result['touch_force_n']:.3f} N "
                f"peak={result['peak_force_n']:.3f} N"
            )
        if max(item["peak_force_n"] for item in speed_trials) >= 0.8 * hard_force_n:
            break
        passing.extend(speed_trials)
        speed *= 2.0
    if not passing:
        raise IdentificationAbort("even the 0.5%/s contact trial failed the force-peak gate")
    delay_p99 = float(np.percentile([item["delay_s"] for item in all_trials], 99.0))
    deceleration = float(
        np.percentile([item["deceleration_pct_s2"] for item in all_trials], 5.0)
    )
    touch_force = float(np.percentile([item["touch_force_n"] for item in all_trials], 99.0))
    empirical = max(item["speed_pct_s"] for item in passing)
    estimate = calculate_safe_contact_speed(
        stiffness_n_per_pct=stiffness_n_per_pct,
        delay_p99_s=delay_p99,
        braking_deceleration_pct_s2=deceleration,
        touch_force_n=touch_force,
        peak_force_limit_n=hard_force_n,
        empirical_passing_speed_pct_s=empirical,
    )
    return estimate, all_trials


def write_json(path: Path, data: Any) -> None:
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def load_resume_report(
    requested: Path | None,
    *,
    start_step: int,
    left_serial: str,
    right_serial: str,
) -> tuple[Path, dict[str, Any]]:
    """Load the newest compatible prerequisite report for a resumed run."""

    if start_step < 2:
        raise ValueError("resume data is needed only from step 2 onward")
    required_results = ["left_noise", "right_noise"]
    if start_step >= 3:
        required_results.append("breakaway")
    if start_step >= 4:
        required_results.extend(("transmission", "resolution", "force_range"))
    if start_step >= 5:
        required_results.extend(("motor_kd_scores", "selected_motor_kd"))
    if requested is not None:
        candidate = requested.expanduser().resolve()
        paths = [candidate / "report.json" if candidate.is_dir() else candidate]
    else:
        paths = sorted(
            (Path.cwd() / "r0_runs").glob("*/report.json"),
            key=lambda path: path.stat().st_mtime,
            reverse=True,
        )
    failures: list[str] = []
    for path in paths:
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            results = data.get("results", {})
            hardware = data.get("hardware", {})
            missing = [name for name in required_results if name not in results]
            if missing:
                raise ValueError("missing results: " + ", ".join(missing))
            if hardware.get("left_xense_serial") != left_serial:
                raise ValueError("left Xense serial does not match")
            if hardware.get("right_xense_serial") != right_serial:
                raise ValueError("right Xense serial does not match")
            if not data.get("gates", {}).get("unloaded_noise", False):
                raise ValueError("unloaded-noise gate did not pass")
            if start_step >= 3 and not data.get("gates", {}).get(
                "bidirectional_breakaway", False
            ):
                raise ValueError("bidirectional-breakaway gate did not pass")
            if start_step >= 4:
                if not data.get("gates", {}).get("transmission_fit", False):
                    raise ValueError("transmission-fit gate did not pass")
                if not data.get("gates", {}).get("low_force_resolution", False):
                    raise ValueError("low-force-resolution gate did not pass")
            if start_step >= 5 and not data.get("gates", {}).get("motor_kd", False):
                raise ValueError("motor-kd gate did not pass")
            breakaway = results.get("breakaway")
            if breakaway is not None and (
                not breakaway.get("close_nm") or not breakaway.get("open_nm")
            ):
                raise ValueError("breakaway result is incomplete")
            return path.resolve(), data
        except (OSError, ValueError, TypeError, json.JSONDecodeError) as exc:
            failures.append(f"{path}: {exc}")
            if requested is not None:
                break
    detail = "\n  ".join(failures[:5]) if failures else "no prior reports found"
    raise SystemExit(
        f"cannot start at step {start_step}: no compatible prerequisite report. "
        "Use --resume-from <run-directory-or-report.json>. Checked:\n  " + detail
    )


def load_static_samples_for_resume(
    report_path: Path,
    *,
    contact_on_n: float,
) -> tuple[list[dict[str, Any]], list[float]]:
    """Recover step-3 loading tails needed by the later stiffness fit."""

    csv_path = report_path.parent / "samples.csv"
    if not csv_path.is_file():
        raise IdentificationAbort(
            f"cannot resume after step 3: raw sample file is missing: {csv_path}"
        )
    loading_groups: dict[tuple[int, float], list[dict[str, Any]]] = defaultdict(list)
    capture_openings: dict[int, list[float]] = defaultdict(list)
    try:
        with csv_path.open("r", encoding="utf-8", newline="") as csv_file:
            for raw in csv.DictReader(csv_file):
                stage = raw.get("stage", "")
                if stage not in {"static_loading", "static_contact_capture"}:
                    continue
                cycle = int(raw["cycle"])
                opening_pct = float(raw["opening_pct"])
                if stage == "static_contact_capture":
                    capture_openings[cycle].append(opening_pct)
                    continue
                row = {
                    "cycle": cycle,
                    "opening_pct": opening_pct,
                    "peak_normal_force_n": float(raw["peak_normal_force_n"]),
                    "left_force_n": float(raw["left_force_n"]),
                    "right_force_n": float(raw["right_force_n"]),
                    "mean_force_n": float(raw["mean_force_n"]),
                    "command_applied_nm": float(raw["command_applied_nm"]),
                }
                loading_groups[(cycle, row["command_applied_nm"])].append(row)
    except (OSError, KeyError, TypeError, ValueError) as exc:
        raise IdentificationAbort(
            f"cannot recover step-3 samples from {csv_path}: {exc}"
        ) from exc

    stable_rows: list[dict[str, Any]] = []
    for rows in loading_groups.values():
        tail = rows[len(rows) // 2 :]
        if not tail:
            continue
        median_left = float(np.median([row["left_force_n"] for row in tail]))
        median_right = float(np.median([row["right_force_n"] for row in tail]))
        if median_left >= contact_on_n and median_right >= contact_on_n:
            stable_rows.extend(tail)
    cycles = sorted({int(row["cycle"]) for row in stable_rows})
    if len(cycles) < 2 or cycles != list(range(len(cycles))):
        raise IdentificationAbort(
            "cannot resume after step 3: raw CSV does not contain at least two "
            "complete contiguous loading cycles"
        )
    missing_capture = [cycle for cycle in cycles if not capture_openings.get(cycle)]
    if missing_capture:
        raise IdentificationAbort(
            "cannot resume after step 3: contact capture is missing for cycles "
            + ", ".join(str(cycle + 1) for cycle in missing_capture)
        )
    contact_openings = [
        float(np.median(capture_openings[cycle])) for cycle in cycles
    ]
    return stable_rows, contact_openings


def validate_resumed_hardware(
    previous: dict[str, Any],
    session: R0Session,
    *,
    start_step: int,
) -> None:
    hardware = previous["hardware"]
    previous_motor_type = hardware.get("motor_type")
    current_motor_type = session.gripper._dev.motor_type.name
    if previous_motor_type != current_motor_type:
        raise IdentificationAbort(
            "cannot resume: motor_type changed from "
            f"{previous_motor_type} to {current_motor_type}; rerun from step 0"
        )
    checks = [("mit_torque_limit_nm", session.tmax_nm, 1e-6)]
    # Starting at step 2 reuses only unloaded tactile noise. A new gripper
    # calibration deliberately invalidates breakaway/transmission results but
    # does not invalidate sensor noise, so allow its geometry to change here.
    if start_step >= 3:
        checks.extend(
            (
                ("angle_close_rad", float(session.motor._angle_close), 0.01),
                ("angle_open_rad", float(session.motor._angle_open), 0.01),
            )
        )
    for name, current, tolerance in checks:
        previous_value = float(hardware[name])
        if not math.isclose(current, previous_value, abs_tol=tolerance):
            rerun_instruction = (
                "rerun from --start-step 2 so breakaway is identified for "
                "the new gripper calibration"
                if name in {"angle_close_rad", "angle_open_rad"}
                else "rerun from step 0"
            )
            raise IdentificationAbort(
                f"cannot resume: hardware/calibration field {name} changed "
                f"from {previous_value} to {current}; {rerun_instruction}"
            )


def main() -> None:
    args = parse_args()
    validate_args(args)
    require_r0_motor_api()
    config_path = args.config.expanduser().resolve()
    if not config_path.is_file():
        raise SystemExit(f"configuration not found: {config_path}")
    source_json = json.loads(config_path.read_text(encoding="utf-8"))
    config = TactileSystemConfig.load(config_path)
    config.require_validated()
    if config.left.serial_number != args.left or config.right.serial_number != args.right:
        raise SystemExit("sensor serial numbers do not match the configuration")
    calibration_path, calibration_data = resolve_gripper_calibration(args.calibration)
    resume_path: Path | None = None
    resume_report: dict[str, Any] | None = None
    if args.start_step >= 2:
        resume_path, resume_report = load_resume_report(
            args.resume_from,
            start_step=args.start_step,
            left_serial=args.left,
            right_serial=args.right,
        )
    timestamp = time.strftime("%Y%m%d-%H%M%S")
    output_dir = (
        args.output_dir.expanduser().resolve()
        if args.output_dir is not None
        else (Path.cwd() / "r0_runs" / timestamp).resolve()
    )
    output_dir.mkdir(parents=True, exist_ok=False)
    csv_path = output_dir / "samples.csv"
    report_path = output_dir / "report.json"
    candidate_path = output_dir / "tactile_control.r0.json"
    report: dict[str, Any] = {
        "schema_version": 1,
        "status": "running",
        "started_at": timestamp,
        "force_reference": "Xense factory ForceResultant; no external metrology",
        "input_config": str(config_path),
        "raw_csv": str(csv_path),
        "start_step": args.start_step,
        "resumed_from": None if resume_path is None else str(resume_path),
        "gates": {},
        "results": {},
    }
    write_json(report_path, report)

    print("=== Rack-and-pinion tactile R0 self-identification ===")
    print(f"Run directory: {output_dir}")
    calibration_mtime = time.strftime(
        "%Y-%m-%d %H:%M:%S %z",
        time.localtime(calibration_path.stat().st_mtime),
    )
    calibration_travel = abs(
        calibration_data["angle_open"] - calibration_data["angle_close"]
    )
    print(f"Gripper calibration: {calibration_path}")
    print(
        "  modified="
        f"{calibration_mtime} close={calibration_data['angle_close']:+.4f} rad "
        f"open={calibration_data['angle_open']:+.4f} rad "
        f"travel={calibration_travel:.4f} rad"
    )
    if calibration_data["stroke_mm"] is None:
        print("  stroke_mm is unset; R0 will use %, %/s and N/% units")
    else:
        print(f"  stroke={calibration_data['stroke_mm']:.2f} mm")
    print("This program uses Xense ForceResultant as the force reference.")
    print("Keep the emergency stop or USB disconnect within immediate reach.")
    if args.start_step >= 2:
        print(f"Reusing prerequisite results from: {resume_path}")
    print("Keep the jaws empty until the program asks for the test block.")
    if not args.yes:
        response = input("Press Enter to begin, or type q to cancel: ").strip().lower()
        if response == "q":
            raise SystemExit("R0 identification cancelled")

    gripper: Gripper | None = None
    reader: SynchronizedTactileReader | None = None
    left: XenseSensor | None = None
    right: XenseSensor | None = None
    session: R0Session | None = None
    try:
        gripper = Gripper(
            can_id=args.can_id,
            mst_id=args.mst_id,
            adapter_sn=args.adapter_sn,
            calib_path=str(calibration_path),
        )
        outputs = (TactileOutput.FORCE_RESULTANT,)
        left = XenseSensor(args.left, outputs=outputs, disable_infer=False)
        right = XenseSensor(args.right, outputs=outputs, disable_infer=False)
        left.open()
        right.open()
        # Every hardware session gets a fresh no-contact zero. Resumed runs
        # reuse the previously characterized noise spread, not an old sensor
        # offset that may have changed after reconnecting the cameras.
        left.calibrate_no_contact()
        right.calibrate_no_contact()
        for _ in range(5):
            left.read()
            right.read()
        reader = SynchronizedTactileReader(
            left,
            right,
            max_pair_delta_ms=config.controller.max_pair_delta_ms,
        )
        reader.start()
        session = R0Session(
            gripper,
            reader,
            config,
            csv_path,
            hard_force_n=args.hard_force,
            hard_resultant_force_n=args.hard_resultant_force,
            absolute_torque_cap_nm=args.breakaway_max_torque,
            contact_torque_cap_nm=args.max_test_torque,
            position_tolerance_pct=args.position_tolerance,
        )
        if resume_report is not None:
            validate_resumed_hardware(
                resume_report,
                session,
                start_step=args.start_step,
            )
        jacobian_text = f"{session.jacobian_pct_per_rad:.6f} %/rad"
        if session.jacobian_mm_per_rad is not None:
            jacobian_text += f" ({session.jacobian_mm_per_rad:.6f} mm/rad)"
        print(
            f"DM torque LSB={session.torque_lsb:.6f} Nm, "
            f"jaw Jacobian={jacobian_text}"
        )
        position_tolerance_mm = (
            None
            if session.stroke_mm is None
            else session.stroke_mm * session.position_tolerance_pct / 100.0
        )
        tolerance_text = f"±{session.position_tolerance_pct:.2f}%"
        if position_tolerance_mm is not None:
            tolerance_text += f" (±{position_tolerance_mm:.2f} mm)"
        print(f"Rack position window={tolerance_text}; identification uses measured position")
        report["hardware"] = {
            "left_xense_serial": args.left,
            "right_xense_serial": args.right,
            "dm_adapter_serial": getattr(gripper._dev, "_sn", args.adapter_sn),
            "motor_type": gripper._dev.motor_type.name,
            "can_id": args.can_id,
            "mst_id": args.mst_id,
            "angle_close_rad": float(session.motor._angle_close),
            "angle_open_rad": float(session.motor._angle_open),
            "stroke_mm": session.stroke_mm,
            "jaw_jacobian_pct_per_rad": session.jacobian_pct_per_rad,
            "jaw_jacobian_mm_per_rad": session.jacobian_mm_per_rad,
            "mit_torque_limit_nm": session.tmax_nm,
            "mit_torque_lsb_nm": session.torque_lsb,
            "free_space_breakaway_cap_nm": args.breakaway_max_torque,
            "contact_test_torque_cap_nm": args.max_test_torque,
            "normal_force_hard_limit_n": args.hard_force,
            "resultant_force_hard_limit_n": args.hard_resultant_force,
            "rack_position_tolerance_pct": args.position_tolerance,
            "rack_position_tolerance_mm": position_tolerance_mm,
            "calibration_path": (
                str(calibration_path)
            ),
            "calibration_modified_at": calibration_mtime,
        }
        write_json(report_path, report)

        if args.start_step <= 1:
            print("\n[0/7] Opening empty jaws to 100% before identification...")
            session.move_to_pct(100.0, duration_s=0.8, stage="initial_open")
            print("\n[1/7] Capturing unloaded tactile noise...")
            baseline_rows = [
                session.read("baseline", enforce_force_limit=False)
                for _ in range(args.baseline_samples)
            ]
            left_noise_data = jsonable_dataclass(
                estimate_noise([row["left_force_raw_n"] for row in baseline_rows])
            )
            right_noise_data = jsonable_dataclass(
                estimate_noise([row["right_force_raw_n"] for row in baseline_rows])
            )
            empty_tactile_rows = baseline_rows
        else:
            assert resume_report is not None
            print("\n[1/7] Reusing unloaded tactile noise result...")
            left_noise_data = dict(resume_report["results"]["left_noise"])
            right_noise_data = dict(resume_report["results"]["right_noise"])
        contact_on = max(
            float(left_noise_data["contact_on_n"]),
            float(right_noise_data["contact_on_n"]),
            0.005,
        )
        contact_off = max(
            float(left_noise_data["contact_off_n"]),
            float(right_noise_data["contact_off_n"]),
            0.003,
        )
        noise_sigma = max(
            float(left_noise_data["sigma_n"]),
            float(right_noise_data["sigma_n"]),
        )
        if args.start_step >= 2:
            # This is a fast safety validation, not a repetition of the full
            # noise-identification step.
            validation_rows = [
                session.read("resume_empty_validation", enforce_force_limit=False)
                for _ in range(40)
            ]
            empty_tactile_rows = validation_rows
            validation_peak = max(
                max(row["left_resultant_magnitude_n"] for row in validation_rows),
                max(row["right_resultant_magnitude_n"] for row in validation_rows),
            )
            if validation_peak >= max(0.02, 4.0 * contact_on):
                raise IdentificationAbort(
                    "resume requires empty tactile pads during startup; "
                    f"measured |ForceResultant| peak={validation_peak:.4f} N"
                )
            print(
                f"  resumed empty-pad validation passed: peak |F|={validation_peak:.4f} N"
            )
        left_resultant_noise = estimate_noise(
            [row["left_resultant_magnitude_n"] for row in empty_tactile_rows]
        )
        right_resultant_noise = estimate_noise(
            [row["right_resultant_magnitude_n"] for row in empty_tactile_rows]
        )
        left_resultant_on = max(0.001, left_resultant_noise.contact_on_n)
        right_resultant_on = max(0.001, right_resultant_noise.contact_on_n)
        session.configure_resultant_contact_thresholds(
            left_on_n=left_resultant_on,
            right_on_n=right_resultant_on,
        )
        report["results"]["resultant_contact_thresholds"] = {
            "left_on_n": left_resultant_on,
            "right_on_n": right_resultant_on,
            "left_noise": jsonable_dataclass(left_resultant_noise),
            "right_noise": jsonable_dataclass(right_resultant_noise),
        }
        report["results"]["left_noise"] = left_noise_data
        report["results"]["right_noise"] = right_noise_data
        report["gates"]["unloaded_noise"] = contact_on < args.identification_force * 0.25
        print(
            f"  sigma={noise_sigma:.5f} N, contact_on={contact_on:.5f} N, "
            f"contact_off={contact_off:.5f} N, "
            f"bilateral |F| on=(L {left_resultant_on:.5f}, "
            f"R {right_resultant_on:.5f}) N"
        )

        if args.start_step <= 2:
            print("\n[2/7] Identifying free-space breakaway torque...")
            breakaway = identify_breakaway(
                session,
                repeats=args.breakaway_repeats,
            )
        else:
            assert resume_report is not None
            print("\n[2/7] Reusing free-space breakaway result...")
            breakaway = dict(resume_report["results"]["breakaway"])
        session.configure_contact_search(
            max(breakaway["close_nm"]),
            free_search_speed_pct_s=args.free_search_speed,
        )
        session.emergency_relief_torque_nm = min(
            args.breakaway_max_torque,
            max(2.0 * session.torque_lsb, 1.25 * max(breakaway["open_nm"])),
        )
        report["results"]["breakaway"] = breakaway
        report["results"]["emergency_relief_torque_nm"] = (
            session.emergency_relief_torque_nm
        )
        report["results"]["contact_search"] = {
            "free_space_braking_kd": session.contact_search_kd,
            "maximum_measured_close_breakaway_nm": (
                session.contact_search_torque_nm
            ),
            "torque_rise_rate_nm_s": R0_SEARCH_TORQUE_RISE_NM_S,
            "torque_fall_rate_nm_s": R0_SEARCH_TORQUE_FALL_NM_S,
            "static_sweep_step_codes": R0_STATIC_TORQUE_STEP_CODES,
            "search_torque_cap_nm": session.contact_search_cap_nm,
            "search_kd_cap": R0_MAX_CONTACT_SEARCH_KD,
        }
        ideal_load_torque_nm = (
            0.0
            if session.jacobian_mm_per_rad is None
            else (session.jacobian_mm_per_rad / 1000.0)
            * args.identification_force
        )
        required_contact_cap = (
            session.contact_search_torque_nm + ideal_load_torque_nm
        )
        required_contact_cap = session.torque_lsb * math.ceil(
            required_contact_cap / session.torque_lsb
        )
        report["results"]["contact_search"][
            "minimum_recommended_contact_cap_nm"
        ] = required_contact_cap
        report["gates"]["bidirectional_breakaway"] = bool(
            breakaway["close_nm"] and breakaway["open_nm"]
        )
        report["last_completed_step"] = 2
        print(
            "  adaptive contact search: "
            f"max measured breakaway={session.contact_search_torque_nm:.3f} Nm, "
            f"free-space braking kd={session.contact_search_kd:.3f}"
        )
        print(
            f"  force safety: normal<={args.hard_force:.3f} N per finger, "
            f"3-axis resultant<={args.hard_resultant_force:.3f} N per sensor"
        )
        if args.max_test_torque + 0.5 * session.torque_lsb < required_contact_cap:
            print(
                "  warning: "
                f"contact-stage torque cap {args.max_test_torque:.3f} Nm is below "
                f"the estimated {required_contact_cap:.3f} Nm needed to reach "
                f"the requested {args.identification_force:.3f} N; R0 will "
                "identify only the force range actually measured"
            )
        write_json(report_path, report)

        session.move_to_pct(95.0, duration_s=0.7, stage="prepare_block")
        wait_for_confirmation(
            "请放入一块刚性、平整且不会被夹坏的测试块。测试块必须由桌面或支架承托，"
            "不能悬空、滚动或滑出；两侧触觉面应尽量平行。放好后把手移出夹爪运动范围。"
        )

        if args.start_step <= 3:
            print("\n[3/7] Identifying transmission feedforward and force resolution...")
            (
                static_rows,
                force_by_level,
                individual_plateaus,
                contact_openings,
                achieved_identification_force,
            ) = static_transmission_sweep(
                session,
                contact_on_n=contact_on,
                identification_force_n=args.identification_force,
                cycles=args.cycles,
                free_search_speed_pct_s=args.free_search_speed,
            )
            effective_identification_force = min(
                args.identification_force,
                achieved_identification_force,
            )
            verified_max_force = (
                R0_VERIFIED_FORCE_MARGIN * effective_identification_force
            )
            plateau_torques = sorted(force_by_level)
            plateau_forces = [
                float(np.median(force_by_level[torque]))
                for torque in plateau_torques
            ]
            transmission = fit_transmission(
                plateau_forces,
                plateau_torques,
                minimum_force_n=max(
                    contact_on,
                    0.05 * effective_identification_force,
                ),
            )
            resolution = estimate_resolution(
                force_by_level,
                torque_lsb=session.torque_lsb,
                slope_nm_per_n=transmission.slope_nm_per_n,
                baseline_sigma_n=noise_sigma,
                individual_plateaus=individual_plateaus,
            )
            report["results"]["transmission"] = jsonable_dataclass(transmission)
            report["results"]["transmission_fit_branch"] = "static_loading"
            report["results"]["resolution"] = jsonable_dataclass(resolution)
            report["results"]["force_range"] = {
                "requested_identification_force_n": args.identification_force,
                "repeatable_achieved_force_n": achieved_identification_force,
                "verified_max_force_n": verified_max_force,
                "verification_margin": R0_VERIFIED_FORCE_MARGIN,
                "requested_force_reached": (
                    achieved_identification_force >= args.identification_force
                ),
            }
            fit_tolerance = max(
                0.15 * effective_identification_force,
                3.0 * noise_sigma,
                resolution.repeatability_n,
            )
            report["gates"]["transmission_fit"] = (
                transmission.r_squared >= 0.60
                and transmission.rmse_force_n <= fit_tolerance
            )
            report["gates"]["low_force_resolution"] = (
                resolution.minimum_target_force_n <= verified_max_force
            )
            report["last_completed_step"] = 3
            write_json(report_path, report)
        else:
            assert resume_report is not None and resume_path is not None
            print("\n[3/7] Reusing transmission and force-resolution results...")
            transmission = TransmissionFit(
                **dict(resume_report["results"]["transmission"])
            )
            resolution = ResolutionEstimate(
                **dict(resume_report["results"]["resolution"])
            )
            force_range = dict(resume_report["results"]["force_range"])
            achieved_identification_force = float(
                force_range["repeatable_achieved_force_n"]
            )
            verified_max_force = float(force_range["verified_max_force_n"])
            effective_identification_force = verified_max_force / float(
                force_range.get("verification_margin", R0_VERIFIED_FORCE_MARGIN)
            )
            static_rows, contact_openings = load_static_samples_for_resume(
                resume_path,
                contact_on_n=contact_on,
            )
            for name in (
                "transmission",
                "transmission_fit_branch",
                "resolution",
                "force_range",
            ):
                if name in resume_report["results"]:
                    report["results"][name] = resume_report["results"][name]
            report["gates"]["transmission_fit"] = True
            report["gates"]["low_force_resolution"] = True
            report["last_completed_step"] = 3
            print(
                f"  tau_ff={transmission.offset_nm:.5f} + "
                f"{transmission.slope_nm_per_n:.6f}*F Nm, "
                f"R2={transmission.r_squared:.3f}"
            )
            print(
                f"  recovered {len(contact_openings)} loading cycles from "
                f"{resume_path.parent / 'samples.csv'}"
            )

        print(
            f"  observed force step={resolution.observed_step_n:.3f} N, "
            f"minimum recommended target={resolution.minimum_target_force_n:.3f} N"
        )
        print(
            f"  requested range=0.."
            f"{report['results']['force_range']['requested_identification_force_n']:.3f} N, "
            f"repeatable achieved=0..{achieved_identification_force:.3f} N, "
            f"verified=0..{verified_max_force:.3f} N"
        )

        if resolution.minimum_target_force_n > verified_max_force:
            raise IdentificationAbort(
                f"measured minimum controllable force "
                f"{resolution.minimum_target_force_n:.3f} N exceeds the "
                f"verified force range {verified_max_force:.3f} N"
            )

        hold_force = min(
            verified_max_force,
            max(0.5 * verified_max_force, resolution.minimum_target_force_n),
        )
        hold_torque = transmission.offset_nm + transmission.slope_nm_per_n * hold_force
        hold_torque = min(
            args.max_test_torque - session.torque_lsb,
            max(session.contact_hold_torque_nm, hold_torque),
        )
        hold_force = min(
            verified_max_force,
            max(
                resolution.minimum_target_force_n,
                (
                    hold_torque - transmission.offset_nm
                ) / transmission.slope_nm_per_n,
            ),
        )

        if args.start_step <= 4:
            print("\n[4/7] Scanning minimum stable motor_kd...")
            selected_kd, kd_scores = identify_motor_kd(
                session,
                contact_on_n=contact_on,
                target_force_n=hold_force,
                hold_torque_nm=hold_torque,
                noise_sigma_n=noise_sigma,
            )
            selected_kd_value = selected_kd.kd
            report["results"]["motor_kd_scores"] = [
                jsonable_dataclass(score) for score in kd_scores
            ]
            report["results"]["selected_motor_kd"] = selected_kd_value
            report["gates"]["motor_kd"] = selected_kd.passed
            report["last_completed_step"] = 4
            write_json(report_path, report)
        else:
            assert resume_report is not None
            print("\n[4/7] Reusing selected motor_kd result...")
            selected_kd_value = float(
                resume_report["results"]["selected_motor_kd"]
            )
            report["results"]["motor_kd_scores"] = resume_report["results"][
                "motor_kd_scores"
            ]
            report["results"]["selected_motor_kd"] = selected_kd_value
            report["gates"]["motor_kd"] = True
            report["last_completed_step"] = 4
            print(f"  motor_kd={selected_kd_value:.3f}")

        print("\n[5/7] Identifying local force plant and IMC PI gains...")
        plant_excitation_torque_nm = calculate_force_plant_excitation_nm(
            slope_nm_per_n=transmission.slope_nm_per_n,
            verified_force_range_n=verified_max_force,
            minimum_target_force_n=resolution.minimum_target_force_n,
            noise_sigma_n=noise_sigma,
            torque_lsb_nm=session.torque_lsb,
        )
        report["results"]["force_plant_requested_excitation_nm"] = (
            plant_excitation_torque_nm
        )
        plant, sample_period = identify_force_plant(
            session,
            contact_on_n=contact_on,
            hold_torque_nm=hold_torque,
            kd=selected_kd_value,
            noise_sigma_n=noise_sigma,
            excitation_torque_nm=plant_excitation_torque_nm,
        )
        predicted_close_limit = (
            transmission.offset_nm
            + transmission.slope_nm_per_n * verified_max_force
            - session.torque_lsb
        )
        max_close_torque = max(
            session.torque_lsb,
            min(args.max_test_torque, predicted_close_limit),
        )
        max_open_torque = min(
            args.breakaway_max_torque,
            max(2.0 * session.torque_lsb, 1.25 * max(breakaway["open_nm"])),
        )
        gains = imc_pi_gains(
            plant,
            sample_period_s=sample_period,
            integral_torque_fraction=0.30,
            max_close_torque_nm=max_close_torque,
        )
        report["results"]["force_plant"] = jsonable_dataclass(plant)
        report["results"]["pi_gains"] = jsonable_dataclass(gains)
        report["results"]["torque_limits"] = {
            "max_close_torque_nm": max_close_torque,
            "max_open_torque_nm": max_open_torque,
        }
        report["gates"]["force_plant"] = (
            plant.gain_n_per_nm > 0
            and plant.delay_s < 0.5
            and plant.time_constant_s < 2.0
        )
        report["gates"]["torque_limits"] = (
            max_close_torque > session.torque_lsb
            and max_open_torque >= session.torque_lsb
        )
        print(
            f"  G: K={plant.gain_n_per_nm:.2f} N/Nm, "
            f"T={plant.time_constant_s:.3f}s, L={plant.delay_s:.3f}s"
        )
        print(
            f"  Kp={gains.kp_nm_per_n:.6f}, "
            f"Ki={gains.ki_nm_per_ns:.6f}, kd={selected_kd_value:.3f}"
        )

        print("\n[6/7] Identifying contact stiffness...")
        stiffness = identify_stiffness(
            static_rows,
            contact_openings,
            contact_on_n=contact_on,
        )
        report["results"]["contact_stiffness_n_per_pct"] = stiffness
        if session.stroke_mm is not None:
            report["results"]["contact_stiffness_n_per_mm"] = (
                stiffness * 100.0 / session.stroke_mm
            )
        report["gates"]["contact_stiffness"] = math.isfinite(stiffness) and stiffness > 0
        stiffness_text = f"{stiffness:.3f} N/%"
        if session.stroke_mm is not None:
            stiffness_text += f" ({stiffness * 100.0 / session.stroke_mm:.3f} N/mm)"
        print(f"  conservative stiffness={stiffness_text}")

        print("\n[7/7] Measuring p99 reaction and safe contact speed...")
        contact_peak_limit = min(
            args.hard_force,
            max(
                achieved_identification_force,
                1.25 * verified_max_force,
            ),
        )
        speed_estimate, speed_trials = identify_contact_speed(
            session,
            contact_on_n=contact_on,
            hard_force_n=contact_peak_limit,
            max_test_speed_pct_s=args.max_test_speed,
            release_torque_nm=max_open_torque,
            stiffness_n_per_pct=stiffness,
        )
        verified_speed_pct_s = speed_estimate.verified_pct_s
        report["results"]["contact_speed"] = jsonable_dataclass(speed_estimate)
        if session.stroke_mm is not None:
            report["results"]["contact_speed_physical"] = {
                "calculated_mm_s": (
                    speed_estimate.calculated_pct_s * session.stroke_mm / 100.0
                ),
                "empirical_mm_s": (
                    speed_estimate.empirical_pct_s * session.stroke_mm / 100.0
                ),
                "verified_mm_s": verified_speed_pct_s * session.stroke_mm / 100.0,
            }
        report["results"]["contact_speed_trials"] = speed_trials
        report["gates"]["contact_speed"] = (
            verified_speed_pct_s > 0
            and max(item["peak_force_n"] for item in speed_trials) < args.hard_force
        )
        speed_text = f"{verified_speed_pct_s:.3f}%/s"
        if session.stroke_mm is not None:
            speed_text += (
                f" ({verified_speed_pct_s * session.stroke_mm / 100.0:.3f} mm/s)"
            )
        print(f"  verified contact speed={speed_text}")

        all_passed = all(bool(value) for value in report["gates"].values())
        candidate = json.loads(json.dumps(source_json))
        controller = candidate.setdefault("controller", {})
        direct = candidate.setdefault("direct_force", {})
        controller.update(
            {
                "contact_force_start_n": max(contact_off, 0.003),
                "contact_force_full_n": max(contact_on, 2.0 * contact_off, 0.01),
                "force_tolerance_n": min(
                    float(controller.get("force_tolerance_n", 0.08)),
                    max(0.01, 0.25 * verified_max_force),
                ),
                "balance_soft_n": min(
                    float(controller.get("balance_soft_n", 0.35)),
                    max(0.02, 0.50 * verified_max_force),
                ),
                "balance_hard_n": min(
                    float(controller.get("balance_hard_n", 1.0)),
                    max(0.04, verified_max_force),
                ),
                "verified_max_close_speed_pct_s": verified_speed_pct_s,
                "verified_max_force_n": min(
                    float(
                        controller.get(
                            "verified_max_force_n",
                            verified_max_force,
                        )
                    ),
                    verified_max_force,
                ),
            }
        )
        # R0 remains an optional hardware characterization. Its only runtime
        # contribution is a measured motor-effort ceiling; the continuous
        # force law itself has no R0 enable gate or fitted force feedforward.
        direct.clear()
        direct.update(
            {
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
                "motor_torque_limit_nm": min(
                    session.contact_search_cap_nm,
                    max_close_torque,
                ),
                "slip_target_multiplier": 2.0,
                "slip_motion_gate_pct_s": 1.0,
                "slip_persistence_s": 0.25,
                "slip_probability_threshold": 0.7,
            }
        )
        write_json(candidate_path, candidate)
        # Reject a syntactically invalid candidate before reporting R0 success.
        loaded_candidate = TactileSystemConfig.load(candidate_path)
        loaded_candidate.require_validated()
        report["status"] = "verified" if all_passed else "failed_gates"
        report["candidate_config"] = str(candidate_path)
        report["completed_at"] = time.strftime("%Y%m%d-%H%M%S")
        write_json(report_path, report)
        if args.apply:
            if not all_passed:
                print("\n--apply ignored because one or more R0 gates failed.")
            else:
                backup = config_path.with_name(f"{config_path.name}.bak-{timestamp}")
                shutil.copy2(config_path, backup)
                shutil.copy2(candidate_path, config_path)
                print(f"\nApplied verified configuration: {config_path}")
                print(f"Backup: {backup}")
        print(f"\nR0 status: {report['status']}")
        print(f"Report: {report_path}")
        print(f"Candidate config: {candidate_path}")
        if not all_passed:
            failed = [name for name, passed in report["gates"].items() if not passed]
            print("Failed gates: " + ", ".join(failed))
            raise SystemExit(2)
    except (KeyboardInterrupt, Exception) as exc:
        if session is not None:
            try:
                session.emergency_unload()
            except Exception:
                pass
        report["status"] = "aborted"
        report["error"] = str(exc) or type(exc).__name__
        report["error_type"] = type(exc).__name__
        report["traceback"] = traceback.format_exc()
        report["completed_at"] = time.strftime("%Y%m%d-%H%M%S")
        write_json(report_path, report)
        raise SystemExit(f"R0 identification aborted safely: {report['error']}") from exc
    finally:
        if session is not None:
            try:
                session.close()
            except Exception:
                pass
        if reader is not None:
            reader.stop()
        if right is not None:
            right.close()
        if left is not None:
            left.close()
        if gripper is not None:
            gripper.close()


if __name__ == "__main__":
    main()
