"""Offline estimators and safety gates for rack-and-pinion R0 identification.

The live identification program deliberately keeps hardware I/O out of this
module.  Every estimator accepts recorded scalar data so the safety-critical
math can be unit tested and the raw run can be audited or replayed later.
Force values are on the factory-calibrated Xense ForceResultant scale.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from typing import Iterable, Mapping, Sequence

import numpy as np


@dataclass(frozen=True)
class NoiseEstimate:
    baseline_n: float
    sigma_n: float
    p99_n: float
    p999_n: float
    contact_on_n: float
    contact_off_n: float


@dataclass(frozen=True)
class TransmissionFit:
    offset_nm: float
    slope_nm_per_n: float
    rmse_nm: float
    r_squared: float
    sample_count: int

    @property
    def rmse_force_n(self) -> float:
        return self.rmse_nm / self.slope_nm_per_n


@dataclass(frozen=True)
class ResolutionEstimate:
    torque_lsb_nm: float
    theoretical_force_lsb_n: float
    repeatability_n: float
    open_loop_cycle_variation_n: float
    plateau_noise_n: float
    observed_step_n: float
    minimum_target_force_n: float


@dataclass(frozen=True)
class KdScore:
    kd: float
    median_force_n: float
    force_retention_ratio: float
    force_tail_std_n: float
    force_tail_peak_to_peak_n: float
    velocity_rms_rad_s: float
    velocity_sign_changes: int
    passed: bool


@dataclass(frozen=True)
class FirstOrderDeadTimeFit:
    gain_n_per_nm: float
    delay_s: float
    time_constant_s: float
    baseline_force_n: float
    final_force_n: float
    torque_step_nm: float


@dataclass(frozen=True)
class PiGains:
    kp_nm_per_n: float
    ki_nm_per_ns: float
    lambda_s: float
    integral_limit_ns: float


@dataclass(frozen=True)
class ContactSpeedEstimate:
    stiffness_n_per_pct: float
    delay_p99_s: float
    braking_deceleration_pct_s2: float
    touch_force_n: float
    peak_force_limit_n: float
    calculated_pct_s: float
    empirical_pct_s: float
    verified_pct_s: float


def jsonable_dataclass(value: object) -> dict[str, object]:
    """Return a JSON-friendly representation of one result dataclass."""

    return asdict(value)


def torque_lsb_nm(tmax_nm: float, bits: int = 12) -> float:
    if not math.isfinite(tmax_nm) or tmax_nm <= 0:
        raise ValueError("tmax_nm must be positive and finite")
    if bits < 2:
        raise ValueError("bits must be at least 2")
    return 2.0 * tmax_nm / ((1 << bits) - 1)


def calculate_contact_search_kp(
    *,
    maximum_close_breakaway_nm: float,
    calibrated_travel_rad: float,
    reference_lead_pct: float = 2.0,
    torque_margin: float = 1.35,
    maximum_kp: float = 5.0,
) -> tuple[float, float]:
    """Size tactile position gain from measured closing breakaway torque.

    ``set_tactile_reference`` bounds its position reference to a fixed lead in
    jaw travel.  The proportional term at that lead must exceed measured
    breakaway or a low-speed search command will remain stuck in free space.
    Returns ``(kp, proportional_torque_at_full_lead_nm)``.
    """

    values = (
        maximum_close_breakaway_nm,
        calibrated_travel_rad,
        reference_lead_pct,
        torque_margin,
        maximum_kp,
    )
    if not all(math.isfinite(value) and value > 0 for value in values):
        raise ValueError("contact-search gain inputs must be positive and finite")
    if reference_lead_pct > 100:
        raise ValueError("reference_lead_pct must not exceed 100")
    lead_rad = calibrated_travel_rad * reference_lead_pct / 100.0
    required_torque = torque_margin * maximum_close_breakaway_nm
    kp = required_torque / lead_rad
    if kp > maximum_kp:
        raise ValueError(
            f"contact search requires kp={kp:.3f}, above maximum {maximum_kp:.3f}"
        )
    kp = max(0.5, kp)
    return kp, kp * lead_rad


def calculate_search_braking_kd(
    *,
    contact_torque_cap_nm: float,
    calibrated_travel_rad: float,
    speed_limit_pct_s: float,
    braking_margin: float = 1.10,
    minimum_kd: float = 0.02,
    maximum_kd: float = 5.0,
) -> float:
    """Choose MIT damping that produces opening torque at the speed limit.

    Search reserves ``Kd * dq_des`` from the explicit torque command, so the
    worst-case total motor effort at an actual closing speed ``dq`` is bounded
    by ``torque_cap - Kd * dq``.  The returned gain makes that expression
    negative at ``speed_limit_pct_s`` with ``braking_margin``.
    """

    values = (
        contact_torque_cap_nm,
        calibrated_travel_rad,
        speed_limit_pct_s,
        braking_margin,
        minimum_kd,
        maximum_kd,
    )
    if not all(math.isfinite(value) and value > 0 for value in values):
        raise ValueError("search braking inputs must be positive and finite")
    if braking_margin < 1.0:
        raise ValueError("braking_margin must be at least 1")
    if minimum_kd > maximum_kd:
        raise ValueError("minimum_kd must not exceed maximum_kd")
    limit_velocity_rad_s = calibrated_travel_rad * speed_limit_pct_s / 100.0
    required_kd = (
        braking_margin * contact_torque_cap_nm / limit_velocity_rad_s
    )
    if required_kd > maximum_kd:
        raise ValueError(
            f"safe search requires kd={required_kd:.3f}, above maximum "
            f"{maximum_kd:.3f}"
        )
    return max(minimum_kd, required_kd)


def calculate_bounded_probe_kp(
    *,
    contact_torque_cap_nm: float,
    calibrated_travel_rad: float,
    kd: float,
    close_speed_pct_s: float,
    reference_lead_pct: float = 2.0,
    torque_budget_ratio: float = 0.98,
    maximum_kp: float = 5.0,
) -> tuple[float, float]:
    """Size a position-probe gain without exceeding the contact effort cap.

    During a zero-tactile mechanical stall, a velocity-plus-feedforward MIT
    command can balance at one encoder position without increasing pad
    compression.  R0 therefore switches to a bounded position reference.  At
    zero actual velocity its worst-case closing effort is approximately::

        Kp * reference_lead_rad + Kd * desired_velocity_rad_s

    This helper reserves both terms inside ``contact_torque_cap_nm``.  It
    returns ``(kp, velocity_assist_nm)`` so the caller can preserve the effort
    when handing back to direct torque control after tactile contact.
    """

    values = (
        contact_torque_cap_nm,
        calibrated_travel_rad,
        kd,
        close_speed_pct_s,
        reference_lead_pct,
        torque_budget_ratio,
        maximum_kp,
    )
    if not all(math.isfinite(value) and value > 0 for value in values):
        raise ValueError("bounded-probe inputs must be positive and finite")
    if reference_lead_pct > 100:
        raise ValueError("reference_lead_pct must not exceed 100")
    if not 0 < torque_budget_ratio <= 1:
        raise ValueError("torque_budget_ratio must be in (0, 1]")

    desired_velocity_rad_s = (
        calibrated_travel_rad * close_speed_pct_s / 100.0
    )
    velocity_assist_nm = kd * desired_velocity_rad_s
    torque_budget_nm = torque_budget_ratio * contact_torque_cap_nm
    proportional_budget_nm = torque_budget_nm - velocity_assist_nm
    if proportional_budget_nm <= 0:
        raise ValueError(
            "position probe leaves no torque budget for Kp; reduce speed or Kd"
        )
    reference_lead_rad = calibrated_travel_rad * reference_lead_pct / 100.0
    kp = proportional_budget_nm / reference_lead_rad
    if kp > maximum_kp:
        raise ValueError(
            f"position probe requires kp={kp:.3f}, above maximum "
            f"{maximum_kp:.3f}"
        )
    return kp, velocity_assist_nm


def adapt_search_torque(
    current_torque_nm: float,
    *,
    measured_close_speed_pct_s: float,
    target_close_speed_pct_s: float,
    elapsed_s: float,
    maximum_torque_nm: float,
    rise_rate_nm_s: float,
    fall_rate_nm_s: float,
    low_speed_ratio: float = 0.75,
    high_speed_ratio: float = 1.25,
) -> float:
    """Adapt local rack-friction feedforward from measured closing speed."""

    values = (
        current_torque_nm,
        measured_close_speed_pct_s,
        target_close_speed_pct_s,
        elapsed_s,
        maximum_torque_nm,
        rise_rate_nm_s,
        fall_rate_nm_s,
        low_speed_ratio,
        high_speed_ratio,
    )
    if not all(math.isfinite(value) for value in values):
        raise ValueError("adaptive search inputs must be finite")
    if not 0.0 <= current_torque_nm <= maximum_torque_nm:
        raise ValueError("current torque must be within [0, maximum_torque_nm]")
    if target_close_speed_pct_s <= 0 or elapsed_s < 0:
        raise ValueError("target speed must be positive and elapsed time non-negative")
    if maximum_torque_nm <= 0 or rise_rate_nm_s <= 0 or fall_rate_nm_s <= 0:
        raise ValueError("torque cap and adaptation rates must be positive")
    if not 0 < low_speed_ratio < 1 < high_speed_ratio:
        raise ValueError("speed ratios must bracket 1")
    next_torque = current_torque_nm
    if measured_close_speed_pct_s < low_speed_ratio * target_close_speed_pct_s:
        next_torque += rise_rate_nm_s * elapsed_s
    elif measured_close_speed_pct_s > high_speed_ratio * target_close_speed_pct_s:
        next_torque -= fall_rate_nm_s * elapsed_s
    return max(0.0, min(maximum_torque_nm, next_torque))


def advance_closing_reference(
    current_reference_pct: float,
    *,
    close_speed_pct_s: float,
    elapsed_s: float,
    minimum_opening_pct: float,
) -> float:
    """Advance an absolute closing reference at a bounded jaw speed.

    The live controller accepts an absolute opening reference plus velocity.
    Reusing the minimum-opening target on every frame would keep that target at
    the controller's maximum lead from feedback, allowing the proportional
    term to drive much faster than the requested velocity.  Integrating the
    absolute reference makes ``close_speed_pct_s`` a real trajectory rate.
    """

    values = (
        current_reference_pct,
        close_speed_pct_s,
        elapsed_s,
        minimum_opening_pct,
    )
    if not all(math.isfinite(value) for value in values):
        raise ValueError("closing-reference inputs must be finite")
    if close_speed_pct_s < 0 or elapsed_s < 0:
        raise ValueError("closing speed and elapsed time must be non-negative")
    return max(
        minimum_opening_pct,
        current_reference_pct - close_speed_pct_s * elapsed_s,
    )


def bilateral_force_ratio(left_force_n: float, right_force_n: float) -> float:
    """Return the smaller/larger non-negative pad force ratio in ``[0, 1]``."""

    if not all(
        math.isfinite(value) and value >= 0
        for value in (left_force_n, right_force_n)
    ):
        raise ValueError("bilateral forces must be non-negative and finite")
    maximum = max(left_force_n, right_force_n)
    return 1.0 if maximum == 0.0 else min(left_force_n, right_force_n) / maximum


def bilateral_contact_frame(
    left_magnitude_n: float,
    right_magnitude_n: float,
    *,
    left_on_n: float,
    right_on_n: float,
) -> bool:
    """Test bilateral tactile contact in one synchronized sample pair."""

    values = (left_magnitude_n, right_magnitude_n, left_on_n, right_on_n)
    if not all(math.isfinite(value) and value >= 0 for value in values):
        raise ValueError("bilateral-contact inputs must be finite and non-negative")
    if left_on_n <= 0 or right_on_n <= 0:
        raise ValueError("bilateral contact thresholds must be positive")
    return bool(
        left_magnitude_n >= left_on_n
        and right_magnitude_n >= right_on_n
    )


def contact_search_speed(
    free_speed_pct_s: float,
    preload_speed_pct_s: float,
    *,
    bilateral_contact_seen: bool,
    bilateral_contact_now: bool,
) -> float:
    """Select fast approach until the first bilateral tactile frame."""

    if not all(
        math.isfinite(value) and value > 0
        for value in (free_speed_pct_s, preload_speed_pct_s)
    ):
        raise ValueError("contact-search speeds must be positive and finite")
    if preload_speed_pct_s > free_speed_pct_s:
        raise ValueError("preload speed must not exceed free-search speed")
    return (
        preload_speed_pct_s
        if bilateral_contact_seen or bilateral_contact_now
        else free_speed_pct_s
    )


def bilateral_preload_reached(
    left_magnitude_n: float,
    right_magnitude_n: float,
    *,
    target_per_pad_n: float,
) -> bool:
    """Require both tactile pads, not their average, to reach preload."""

    values = (left_magnitude_n, right_magnitude_n, target_per_pad_n)
    if not all(math.isfinite(value) and value >= 0 for value in values):
        raise ValueError("bilateral-preload inputs must be finite and non-negative")
    if target_per_pad_n <= 0:
        raise ValueError("target_per_pad_n must be positive")
    return min(left_magnitude_n, right_magnitude_n) >= target_per_pad_n


def closing_torque_from_state(
    motor_state: Mapping[str, object],
    *,
    open_direction: float,
) -> float:
    """Read closing-positive torque from new or legacy motor state mappings."""

    if open_direction not in (-1.0, 1.0):
        raise ValueError("open_direction must be -1 or +1")
    value = motor_state.get("closing_torque")
    if value is None:
        if "torque" not in motor_state:
            raise ValueError(
                "motor state contains neither closing_torque nor torque; "
                f"available keys: {sorted(motor_state)}"
            )
        value = -open_direction * float(motor_state["torque"])
    value = float(value)
    if not math.isfinite(value):
        raise ValueError("motor closing-torque feedback is not finite")
    return value


def quantize_symmetric(value: float, maximum: float, bits: int = 12) -> float:
    """Reproduce the MIT float-to-unsigned-to-float torque conversion."""

    if not math.isfinite(value):
        raise ValueError("value must be finite")
    step = torque_lsb_nm(maximum, bits)
    levels = (1 << bits) - 1
    code = int((max(-maximum, min(maximum, value)) + maximum) / (2 * maximum) * levels)
    code = max(0, min(levels, code))
    return code * step - maximum


def quantize_closing_torque(
    close_torque_nm: float,
    *,
    tmax_nm: float,
    open_direction: float,
    bits: int = 12,
) -> float:
    """Return the closing-positive torque represented on the DM MIT wire."""

    if open_direction not in (-1.0, 1.0):
        raise ValueError("open_direction must be -1 or +1")
    motor_requested = -open_direction * close_torque_nm
    motor_applied = quantize_symmetric(motor_requested, tmax_nm, bits)
    return -open_direction * motor_applied


def estimate_noise(force_values_n: Sequence[float]) -> NoiseEstimate:
    values = _finite_array(force_values_n, minimum_size=30)
    baseline = float(np.median(values))
    centered = values - baseline
    sigma = _robust_sigma(centered)
    positive = np.maximum(centered, 0.0)
    p99 = float(np.percentile(positive, 99.0))
    p999 = float(np.percentile(positive, 99.9))
    return NoiseEstimate(
        baseline_n=baseline,
        sigma_n=sigma,
        p99_n=p99,
        p999_n=p999,
        contact_on_n=baseline + max(5.0 * sigma, p999),
        contact_off_n=baseline + max(3.0 * sigma, p99),
    )


def fit_transmission(
    force_n: Sequence[float],
    applied_torque_nm: Sequence[float],
    *,
    minimum_force_n: float,
) -> TransmissionFit:
    force = _finite_array(force_n, minimum_size=6)
    torque = _finite_array(applied_torque_nm, minimum_size=6)
    if force.shape != torque.shape:
        raise ValueError("force and torque arrays must have the same shape")
    selected = force >= minimum_force_n
    if int(np.count_nonzero(selected)) < 6:
        raise ValueError("not enough contact samples above minimum_force_n")
    x = force[selected]
    y = torque[selected]

    # Two-pass robust fit: reject only gross transient/outlier residuals while
    # retaining real rack friction and cross-cycle loading variation.  The
    # caller deliberately supplies the loading branch only; unloading belongs
    # to a different backlash/hysteresis branch and must not be pooled here.
    design = np.column_stack((np.ones_like(x), x))
    coefficients, *_ = np.linalg.lstsq(design, y, rcond=None)
    residual = y - design @ coefficients
    sigma = _robust_sigma(residual)
    if sigma > 0:
        keep = np.abs(residual - np.median(residual)) <= 4.0 * sigma
        if int(np.count_nonzero(keep)) >= 6:
            x = x[keep]
            y = y[keep]
            design = np.column_stack((np.ones_like(x), x))
            coefficients, *_ = np.linalg.lstsq(design, y, rcond=None)
    offset, slope = (float(item) for item in coefficients)
    if offset < 0.0:
        # The delivery configuration intentionally forbids a negative holding
        # bias.  Solve the constrained boundary case instead of reporting the
        # unconstrained residual and then silently clamping only the output.
        offset = 0.0
        slope = float(np.dot(x, y) / np.dot(x, x))
        coefficients = np.asarray((offset, slope), dtype=np.float64)
    if slope <= 0:
        raise ValueError("identified torque-to-force slope is not positive")
    prediction = design @ coefficients
    residual = y - prediction
    rmse = float(np.sqrt(np.mean(np.square(residual))))
    total = float(np.sum(np.square(y - np.mean(y))))
    r_squared = 1.0 if total <= 1e-18 else 1.0 - float(np.sum(np.square(residual))) / total
    return TransmissionFit(
        offset_nm=offset,
        slope_nm_per_n=slope,
        rmse_nm=rmse,
        r_squared=r_squared,
        sample_count=int(x.size),
    )


def estimate_resolution(
    force_by_level: Mapping[float, Sequence[float]],
    *,
    torque_lsb: float,
    slope_nm_per_n: float,
    baseline_sigma_n: float,
    individual_plateaus: Iterable[Sequence[float]] | None = None,
) -> ResolutionEstimate:
    if len(force_by_level) < 2:
        raise ValueError("at least two torque plateaus are required")
    if torque_lsb <= 0 or slope_nm_per_n <= 0:
        raise ValueError("torque_lsb and slope must be positive")
    means: list[tuple[float, float]] = []
    pooled_level_sigmas: list[float] = []
    for level, samples in sorted(force_by_level.items()):
        values = _finite_array(samples, minimum_size=2)
        means.append((float(level), float(np.mean(values))))
        pooled_level_sigmas.append(float(np.std(values, ddof=1)))
    # Normalize deliberately coarse test increments back to one MIT torque
    # code. A four-code sweep must not be reported as four times worse force
    # resolution merely because it was run faster.
    steps = [
        abs(means[index + 1][1] - means[index][1])
        * torque_lsb
        / (means[index + 1][0] - means[index][0])
        for index in range(len(means) - 1)
        if means[index + 1][0] > means[index][0]
    ]
    if not steps:
        raise ValueError("torque plateaus must contain increasing levels")
    observed_step = float(np.median(steps))
    if individual_plateaus is None:
        short_term_sigmas = pooled_level_sigmas
    else:
        short_term_sigmas = [
            float(np.std(_finite_array(samples, minimum_size=2), ddof=1))
            for samples in individual_plateaus
        ]
        if not short_term_sigmas:
            raise ValueError("individual_plateaus must not be empty")
    plateau_noise = float(np.median(short_term_sigmas))

    # Samples within one uninterrupted plateau measure short-term control and
    # sensor stability. Samples pooled by torque across separate grasp cycles
    # additionally contain rack backlash, contact-position and block-alignment
    # changes. Preserve that open-loop variation as a diagnostic, but do not
    # misclassify it as the minimum force the later feedback loop can control.
    repeatability = 1.96 * max(plateau_noise, baseline_sigma_n)
    open_loop_cycle_variation = 1.96 * max(
        float(np.median(pooled_level_sigmas)),
        baseline_sigma_n,
    )
    theoretical = torque_lsb / slope_nm_per_n
    minimum = max(
        5.0 * baseline_sigma_n,
        3.0 * repeatability,
        theoretical,
        observed_step,
    )
    return ResolutionEstimate(
        torque_lsb_nm=torque_lsb,
        theoretical_force_lsb_n=theoretical,
        repeatability_n=repeatability,
        open_loop_cycle_variation_n=open_loop_cycle_variation,
        plateau_noise_n=plateau_noise,
        observed_step_n=observed_step,
        minimum_target_force_n=minimum,
    )


def calculate_force_plant_excitation_nm(
    *,
    slope_nm_per_n: float,
    verified_force_range_n: float,
    minimum_target_force_n: float,
    noise_sigma_n: float,
    torque_lsb_nm: float,
) -> float:
    """Choose a resolvable local-plant torque step from prior R0 results."""

    positive_values = (
        slope_nm_per_n,
        verified_force_range_n,
        minimum_target_force_n,
        torque_lsb_nm,
    )
    if not all(math.isfinite(value) and value > 0.0 for value in positive_values):
        raise ValueError("force-plant excitation inputs must be positive and finite")
    if not math.isfinite(noise_sigma_n) or noise_sigma_n < 0.0:
        raise ValueError("noise_sigma_n must be finite and non-negative")
    force_excitation_n = max(
        0.10 * verified_force_range_n,
        2.0 * minimum_target_force_n,
        8.0 * noise_sigma_n,
    )
    return max(
        4.0 * torque_lsb_nm,
        slope_nm_per_n * force_excitation_n,
    )


def score_kd_response(
    kd: float,
    force_tail_n: Sequence[float],
    velocity_tail_rad_s: Sequence[float],
    *,
    target_force_n: float,
    noise_sigma_n: float,
) -> KdScore:
    force = _finite_array(force_tail_n, minimum_size=6)
    velocity = _finite_array(velocity_tail_rad_s, minimum_size=6)
    std = float(np.std(force, ddof=1))
    peak_to_peak = float(np.ptp(force))
    median_force = float(np.median(force))
    force_retention = median_force / target_force_n
    velocity_rms = float(np.sqrt(np.mean(np.square(velocity))))
    # DM4310 velocity feedback around rest toggles by one quantization code
    # (about 0.0073 rad/s). Count only mechanically meaningful reversals.
    nonzero_sign = np.sign(velocity[np.abs(velocity) > 0.03])
    sign_changes = int(np.count_nonzero(np.diff(nonzero_sign))) if nonzero_sign.size else 0
    force_limit = max(0.10 * target_force_n, 6.0 * noise_sigma_n)
    passed = (
        peak_to_peak <= force_limit
        and std <= force_limit / 3.0
        and force_retention >= 0.75
        and velocity_rms <= 0.08
        and sign_changes <= max(3, int(0.08 * velocity.size))
    )
    return KdScore(
        kd=float(kd),
        median_force_n=median_force,
        force_retention_ratio=force_retention,
        force_tail_std_n=std,
        force_tail_peak_to_peak_n=peak_to_peak,
        velocity_rms_rad_s=velocity_rms,
        velocity_sign_changes=sign_changes,
        passed=passed,
    )


def choose_motor_kd(scores: Iterable[KdScore]) -> KdScore:
    ordered = sorted(scores, key=lambda score: score.kd)
    passing = [score for score in ordered if score.passed]
    if not passing:
        raise ValueError("no motor_kd candidate passed the stability gate")
    return passing[0]


def fit_first_order_dead_time(
    time_s: Sequence[float],
    force_n: Sequence[float],
    *,
    step_time_s: float,
    torque_before_nm: float,
    torque_after_nm: float,
    noise_sigma_n: float,
) -> FirstOrderDeadTimeFit:
    time_values = _finite_array(time_s, minimum_size=20)
    force_values = _finite_array(force_n, minimum_size=20)
    if time_values.shape != force_values.shape:
        raise ValueError("time and force arrays must have the same shape")
    if np.any(np.diff(time_values) <= 0):
        raise ValueError("time values must be strictly increasing")
    before = force_values[time_values < step_time_s]
    after = force_values[time_values >= step_time_s]
    if before.size < 5 or after.size < 10:
        raise ValueError("step record needs baseline and response samples")
    baseline = float(np.median(before[-max(5, before.size // 2) :]))
    final = float(np.median(after[-max(5, after.size // 4) :]))
    delta_force = final - baseline
    delta_torque = torque_after_nm - torque_before_nm
    if abs(delta_torque) <= 1e-12:
        raise ValueError("torque step is zero after MIT quantization")
    if abs(delta_force) <= max(5.0 * noise_sigma_n, 1e-5):
        raise ValueError("force response is too small relative to tactile noise")
    if delta_force * delta_torque <= 0.0:
        raise ValueError("force response direction does not match the torque step")
    direction = 1.0 if delta_force > 0 else -1.0
    normalized = direction * (force_values - baseline)
    magnitude = abs(delta_force)
    after_indices = np.flatnonzero(time_values >= step_time_s)
    response_threshold = max(0.05 * magnitude, 3.0 * noise_sigma_n)
    response_indices = after_indices[normalized[after_indices] >= response_threshold]
    if not response_indices.size:
        raise ValueError("force response delay could not be detected")
    response_start = int(response_indices[0])
    delay = max(0.0, float(time_values[response_start] - step_time_s))
    target_632 = 0.6321205588 * magnitude
    tau_indices = after_indices[normalized[after_indices] >= target_632]
    if not tau_indices.size:
        raise ValueError("force response did not reach 63.2 percent")
    time_constant = float(time_values[int(tau_indices[0])] - step_time_s - delay)
    sample_period = float(np.median(np.diff(time_values)))
    time_constant = max(time_constant, sample_period)
    return FirstOrderDeadTimeFit(
        gain_n_per_nm=delta_force / delta_torque,
        delay_s=delay,
        time_constant_s=time_constant,
        baseline_force_n=baseline,
        final_force_n=final,
        torque_step_nm=delta_torque,
    )


def imc_pi_gains(
    model: FirstOrderDeadTimeFit,
    *,
    sample_period_s: float,
    integral_torque_fraction: float,
    max_close_torque_nm: float,
) -> PiGains:
    if model.gain_n_per_nm <= 0:
        raise ValueError("plant gain must be positive")
    if sample_period_s <= 0 or max_close_torque_nm <= 0:
        raise ValueError("sample period and maximum torque must be positive")
    if not 0 < integral_torque_fraction <= 0.5:
        raise ValueError("integral_torque_fraction must be in (0, 0.5]")
    lambda_s = max(
        model.time_constant_s,
        3.0 * model.delay_s,
        4.0 * sample_period_s,
    )
    denominator = model.gain_n_per_nm * (lambda_s + model.delay_s)
    kp = model.time_constant_s / denominator
    ki = 1.0 / denominator
    integral_limit = integral_torque_fraction * max_close_torque_nm / ki
    return PiGains(
        kp_nm_per_n=kp,
        ki_nm_per_ns=ki,
        lambda_s=lambda_s,
        integral_limit_ns=integral_limit,
    )


def estimate_contact_stiffness(
    opening_position: Sequence[float],
    safe_force_n: Sequence[float],
    *,
    contact_opening_position: float,
    minimum_force_n: float,
) -> float:
    """Estimate force/closure slope in the caller's position unit."""

    opening = _finite_array(opening_position, minimum_size=6)
    force = _finite_array(safe_force_n, minimum_size=6)
    if opening.shape != force.shape:
        raise ValueError("opening and force arrays must have the same shape")
    closure = contact_opening_position - opening
    order = np.argsort(closure)
    closure = closure[order]
    force = force[order]
    mask = (closure >= 0.0) & (force >= minimum_force_n)
    closure = closure[mask]
    force = force[mask]
    if closure.size < 6 or float(np.ptp(closure)) < 0.005:
        raise ValueError("encoder closure is too small to identify contact stiffness")
    slopes: list[float] = []
    for left in range(closure.size - 1):
        for right in range(left + 1, closure.size):
            delta_c = float(closure[right] - closure[left])
            delta_f = float(force[right] - force[left])
            if delta_c >= 0.005 and delta_f > 0:
                slopes.append(delta_f / delta_c)
    if len(slopes) < 3:
        raise ValueError("not enough positive force/closure slopes")
    return float(np.percentile(slopes, 95.0))


def calculate_safe_contact_speed(
    *,
    stiffness_n_per_pct: float,
    delay_p99_s: float,
    braking_deceleration_pct_s2: float,
    touch_force_n: float,
    peak_force_limit_n: float,
    empirical_passing_speed_pct_s: float,
    verification_margin: float = 0.8,
) -> ContactSpeedEstimate:
    values = (
        stiffness_n_per_pct,
        delay_p99_s,
        braking_deceleration_pct_s2,
        touch_force_n,
        peak_force_limit_n,
        empirical_passing_speed_pct_s,
    )
    if not all(math.isfinite(value) for value in values):
        raise ValueError("contact-speed inputs must be finite")
    if stiffness_n_per_pct <= 0 or braking_deceleration_pct_s2 <= 0:
        raise ValueError("stiffness and braking deceleration must be positive")
    if delay_p99_s < 0 or empirical_passing_speed_pct_s <= 0:
        raise ValueError("delay must be non-negative and empirical speed positive")
    if peak_force_limit_n <= touch_force_n:
        raise ValueError("peak force limit must exceed touch force")
    if not 0 < verification_margin <= 1:
        raise ValueError("verification_margin must be in (0, 1]")
    allowed_pct = (peak_force_limit_n - touch_force_n) / stiffness_n_per_pct
    acceleration = braking_deceleration_pct_s2
    calculated = acceleration * (
        math.sqrt(delay_p99_s**2 + 2.0 * allowed_pct / acceleration)
        - delay_p99_s
    )
    verified = verification_margin * min(calculated, empirical_passing_speed_pct_s)
    return ContactSpeedEstimate(
        stiffness_n_per_pct=stiffness_n_per_pct,
        delay_p99_s=delay_p99_s,
        braking_deceleration_pct_s2=braking_deceleration_pct_s2,
        touch_force_n=touch_force_n,
        peak_force_limit_n=peak_force_limit_n,
        calculated_pct_s=calculated,
        empirical_pct_s=empirical_passing_speed_pct_s,
        verified_pct_s=verified,
    )


def _finite_array(values: Sequence[float], *, minimum_size: int) -> np.ndarray:
    array = np.asarray(values, dtype=np.float64).reshape(-1)
    if array.size < minimum_size:
        raise ValueError(f"at least {minimum_size} values are required")
    if not np.isfinite(array).all():
        raise ValueError("values must be finite")
    return array


def _robust_sigma(values: np.ndarray) -> float:
    median = float(np.median(values))
    mad = float(np.median(np.abs(values - median)))
    return 1.4826 * mad
