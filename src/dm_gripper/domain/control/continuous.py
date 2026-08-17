"""Continuous one-degree-of-freedom tactile force-position controller."""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..control_models import (
    TactileControlError,
    TactileControlErrorCode,
    TactileControllerConfig,
    TactileControlOutput,
    TactileGraspCommand,
    TactileObservation,
)
from .perception import smoothstep01


def _clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


@dataclass
class _StiffnessEstimator:
    prior: float
    maximum: float
    alpha: float
    beta: float
    estimate: float = 0.0
    variance: float = 0.0
    previous_force: float | None = None
    previous_closure: float | None = None

    def __post_init__(self) -> None:
        self.estimate = self.prior
        self.variance = (0.5 * self.prior) ** 2

    def update(self, force_n: float, closure_pct: float, contact_confidence: float) -> None:
        if self.previous_force is not None and self.previous_closure is not None:
            delta_closure = closure_pct - self.previous_closure
            delta_force = force_n - self.previous_force
            if contact_confidence > 0.15 and delta_closure > 0.005 and delta_force >= 0:
                sample = _clamp(delta_force / delta_closure, 0.0, self.maximum)
                residual = sample - self.estimate
                self.estimate += self.alpha * residual
                self.variance = (1.0 - self.alpha) * (
                    self.variance + self.alpha * residual * residual
                )
        self.previous_force = force_n
        self.previous_closure = closure_pct

    @property
    def upper(self) -> float:
        uncertainty = self.beta * math.sqrt(max(0.0, self.variance))
        return _clamp(self.estimate + uncertainty, self.prior, self.maximum)


class ContinuousTactileController:
    """Frame-triggered continuous admittance and scalar constrained optimizer.

    Opening percentage follows the public SDK convention: 100 is open and 0
    is closed. Internally, positive velocity always means closing.
    """

    def __init__(self, config: TactileControllerConfig) -> None:
        self.config = config
        self._command: TactileGraspCommand | None = None
        self._adaptive_force_n = 0.0
        self._elastic_displacement_pct = 0.0
        self._elastic_velocity_pct_s = 0.0
        self._force_integral_velocity_pct_s = 0.0
        self._previous_velocity_pct_s = 0.0
        self._reference_opening_pct = 100.0
        self._last_update_s: float | None = None
        self._stable_since_s: float | None = None
        self._left_stiffness = self._make_stiffness()
        self._right_stiffness = self._make_stiffness()

    def _make_stiffness(self) -> _StiffnessEstimator:
        return _StiffnessEstimator(
            prior=self.config.stiffness_prior_n_per_pct,
            maximum=self.config.stiffness_max_n_per_pct,
            alpha=self.config.stiffness_filter_alpha,
            beta=self.config.stiffness_uncertainty_beta,
        )

    @property
    def active(self) -> bool:
        return self._command is not None

    @property
    def command(self) -> TactileGraspCommand | None:
        return self._command

    def start(
        self,
        command: TactileGraspCommand,
        *,
        actual_opening_pct: float,
        now_s: float,
    ) -> None:
        if command.target_opening_pct < self.config.minimum_opening_pct:
            raise TactileControlError(
                TactileControlErrorCode.INVALID_ARGUMENT,
                f"target_opening_pct is below tactile soft limit "
                f"{self.config.minimum_opening_pct:.3f}%",
            )
        if command.target_opening_pct > actual_opening_pct + self.config.position_tolerance_pct:
            raise TactileControlError(
                TactileControlErrorCode.INVALID_ARGUMENT,
                "target_opening_pct must not request opening during grasp; use release_tactile",
            )
        if command.max_close_speed_pct_s > self.config.verified_max_close_speed_pct_s:
            raise TactileControlError(
                TactileControlErrorCode.INVALID_ARGUMENT,
                "max_close_speed_pct_s exceeds the verified controller limit "
                f"{self.config.verified_max_close_speed_pct_s:.3f}%/s",
            )
        if command.max_force_n > self.config.verified_max_force_n:
            raise TactileControlError(
                TactileControlErrorCode.INVALID_ARGUMENT,
                "max_force_n exceeds the verified controller limit "
                f"{self.config.verified_max_force_n:.3f} N",
            )
        self._command = command
        self._adaptive_force_n = command.target_force_n
        self._elastic_displacement_pct = 0.0
        self._elastic_velocity_pct_s = 0.0
        self._force_integral_velocity_pct_s = 0.0
        self._previous_velocity_pct_s = 0.0
        self._reference_opening_pct = actual_opening_pct
        self._last_update_s = now_s
        self._stable_since_s = None
        self._left_stiffness = self._make_stiffness()
        self._right_stiffness = self._make_stiffness()

    def set_force(self, target_force_n: float, max_force_n: float | None = None) -> None:
        command = self._require_active()
        maximum = command.max_force_n if max_force_n is None else float(max_force_n)
        if not math.isfinite(target_force_n) or target_force_n <= 0:
            raise ValueError("target_force_n must be positive and finite")
        if not math.isfinite(maximum) or maximum <= target_force_n:
            raise ValueError("max_force_n must be finite and exceed target_force_n")
        if maximum > self.config.verified_max_force_n:
            raise ValueError(
                "max_force_n exceeds the verified controller limit "
                f"{self.config.verified_max_force_n:.3f} N"
            )
        self._command = TactileGraspCommand(
            target_opening_pct=command.target_opening_pct,
            target_force_n=float(target_force_n),
            max_force_n=maximum,
            max_close_speed_pct_s=command.max_close_speed_pct_s,
            timeout_s=command.timeout_s,
            adaptive_slip=command.adaptive_slip,
        )
        self._adaptive_force_n = _clamp(self._adaptive_force_n, target_force_n, maximum)
        self._stable_since_s = None

    def stop(self) -> None:
        self._command = None
        self._elastic_displacement_pct = 0.0
        self._elastic_velocity_pct_s = 0.0
        self._force_integral_velocity_pct_s = 0.0
        self._previous_velocity_pct_s = 0.0
        self._stable_since_s = None

    def _require_active(self) -> TactileGraspCommand:
        if self._command is None:
            raise TactileControlError(
                TactileControlErrorCode.CONTROL_FAULT,
                "continuous tactile controller is not active",
            )
        return self._command

    def update(
        self,
        left: TactileObservation,
        right: TactileObservation,
        *,
        actual_opening_pct: float,
        now_s: float,
    ) -> TactileControlOutput:
        command = self._require_active()
        if not math.isfinite(actual_opening_pct):
            raise TactileControlError(
                TactileControlErrorCode.MOTOR_FAULT,
                "motor opening feedback is not finite",
            )
        if self._last_update_s is None or now_s <= self._last_update_s:
            raise TactileControlError(
                TactileControlErrorCode.CONTROL_FAULT,
                "controller time must increase on every tactile frame",
            )
        dt_s = now_s - self._last_update_s
        self._last_update_s = now_s
        if dt_s > self.config.max_tactile_age_ms / 1_000.0 * 2.0:
            raise TactileControlError(
                TactileControlErrorCode.SENSOR_TIMEOUT,
                f"tactile update interval is too large: {dt_s * 1000.0:.1f} ms",
            )

        closure_pct = 100.0 - actual_opening_pct
        target_closure_pct = 100.0 - command.target_opening_pct
        self._left_stiffness.update(
            left.normal_force_n, closure_pct, left.contact_confidence
        )
        self._right_stiffness.update(
            right.normal_force_n, closure_pct, right.contact_confidence
        )

        c_left = _clamp(left.contact_confidence, 0.0, 1.0)
        c_right = _clamp(right.contact_confidence, 0.0, 1.0)
        c_brake = 1.0 - (1.0 - c_left) * (1.0 - c_right)
        c_both = c_left * c_right
        weight = smoothstep01(c_brake)
        force_safe = max(left.normal_force_n, right.normal_force_n)
        force_grip = 0.5 * (left.normal_force_n + right.normal_force_n)
        control_force = (1.0 - c_both) * force_safe + c_both * force_grip
        slip_probability = max(left.slip_probability, right.slip_probability)

        if command.adaptive_slip:
            if slip_probability > 0:
                self._adaptive_force_n += (
                    self.config.slip_force_increase_n_s * slip_probability * dt_s
                )
            elif c_both >= self.config.both_contact_confidence:
                self._adaptive_force_n -= self.config.stable_force_decrease_n_s * dt_s
        self._adaptive_force_n = _clamp(
            self._adaptive_force_n,
            command.target_force_n,
            command.max_force_n,
        )

        position_error_pct = max(0.0, target_closure_pct - closure_pct)
        velocity_position = min(
            command.max_close_speed_pct_s,
            self.config.position_gain_s_inv * position_error_pct,
        )

        force_error_n = self._adaptive_force_n - control_force

        # Fast branch: a complete virtual mass-damper-spring admittance.
        # Positive displacement/velocity closes the jaws.  Implicit Euler is
        # used here because tactile frame intervals can jitter; unlike forward
        # Euler it remains stable when a delayed frame produces a larger dt.
        mass = self.config.admittance_mass
        damping = self.config.admittance_damping
        stiffness = self.config.admittance_stiffness_n_per_pct
        denominator_admittance = mass + damping * dt_s + stiffness * dt_s * dt_s
        elastic_velocity = (
            mass * self._elastic_velocity_pct_s
            + dt_s
            * (
                weight * force_error_n
                - stiffness * self._elastic_displacement_pct
            )
        ) / denominator_admittance
        elastic_velocity = _clamp(
            elastic_velocity,
            -self.config.max_open_speed_pct_s,
            self.config.contact_speed_max_pct_s,
        )
        elastic_displacement = (
            self._elastic_displacement_pct + elastic_velocity * dt_s
        )
        elastic_limit = self.config.admittance_max_displacement_pct
        clamped_elastic_displacement = _clamp(
            elastic_displacement,
            -elastic_limit,
            elastic_limit,
        )
        if not math.isclose(
            elastic_displacement,
            clamped_elastic_displacement,
            rel_tol=0.0,
            abs_tol=1e-12,
        ):
            # Anti-windup at the virtual spring travel limit.
            elastic_velocity = 0.0
        self._elastic_displacement_pct = clamped_elastic_displacement
        self._elastic_velocity_pct_s = elastic_velocity

        # Slow branch: force error commands the virtual spring equilibrium
        # velocity.  Integrating this velocity into the jaw reference removes
        # steady force error without making the fast elastic response soft.
        # Requiring bilateral contact prevents the free-space target force
        # from winding the equilibrium toward the object before grasp contact.
        force_integral_velocity = (
            self.config.force_integral_gain_pct_s_per_n
            * c_both
            * force_error_n
        )
        self._force_integral_velocity_pct_s = _clamp(
            force_integral_velocity,
            -self.config.force_integral_max_speed_pct_s,
            self.config.force_integral_max_speed_pct_s,
        )

        velocity_mixed = (
            (1.0 - weight) * velocity_position
            + self._elastic_velocity_pct_s
            + self._force_integral_velocity_pct_s
        )
        imbalance = abs(left.normal_force_n - right.normal_force_n)
        balance_weight = smoothstep01(
            (imbalance - self.config.balance_soft_n)
            / (self.config.balance_hard_n - self.config.balance_soft_n)
        )
        if velocity_mixed > 0:
            velocity_mixed *= 1.0 - balance_weight

        velocity_envelope = self.config.contact_speed_max_pct_s + (
            command.max_close_speed_pct_s - self.config.contact_speed_max_pct_s
        ) * (1.0 - weight) ** self.config.speed_envelope_power
        velocity_envelope = max(0.0, velocity_envelope)

        stiffness_control = (1.0 - c_both) * max(
            self._left_stiffness.upper,
            self._right_stiffness.upper,
        ) + c_both * 0.5 * (
            self._left_stiffness.upper + self._right_stiffness.upper
        )
        horizon_s = self.config.prediction_horizon_s
        force_coefficient = stiffness_control * horizon_s
        weight_velocity = self.config.qp_velocity_weight
        weight_force = self.config.qp_force_weight * weight * weight
        weight_delta = self.config.qp_delta_weight
        denominator = (
            weight_velocity
            + weight_force * force_coefficient * force_coefficient
            + weight_delta
        )
        velocity = (
            weight_velocity * velocity_mixed
            + weight_force
            * force_coefficient
            * (self._adaptive_force_n - control_force)
            + weight_delta * self._previous_velocity_pct_s
        ) / denominator

        lower = -self.config.max_open_speed_pct_s
        requested_upper = min(command.max_close_speed_pct_s, velocity_envelope)
        safety_deceleration_step = self.config.max_safety_deceleration_pct_s2 * dt_s
        acceleration_step = self.config.max_acceleration_pct_s2 * dt_s
        lower = max(lower, self._previous_velocity_pct_s - safety_deceleration_step)
        upper = min(requested_upper, self._previous_velocity_pct_s + acceleration_step)

        if position_error_pct <= 0:
            requested_upper = min(requested_upper, 0.0)
            upper = min(upper, requested_upper)
        else:
            requested_upper = min(requested_upper, position_error_pct / dt_s)
            upper = min(upper, requested_upper)
        open_travel_pct = max(0.0, 100.0 - actual_opening_pct)
        lower = max(lower, -open_travel_pct / dt_s)

        emergency_release = False
        for observation, stiffness in (
            (left, self._left_stiffness.upper),
            (right, self._right_stiffness.upper),
        ):
            safety_force_n = (
                observation.normal_force_n
                if observation.instant_normal_force_n is None
                else observation.instant_normal_force_n
            )
            force_upper_velocity = (
                command.max_force_n - safety_force_n
            ) / max(stiffness * horizon_s, 1e-9)
            requested_upper = min(requested_upper, force_upper_velocity)
            upper = min(upper, requested_upper)
            if safety_force_n > command.max_force_n:
                emergency_release = True
                retreat_speed = min(
                    self.config.contact_speed_max_pct_s,
                    (safety_force_n - command.max_force_n + self.config.force_tolerance_n)
                    / max(stiffness * horizon_s, 1e-9),
                )
                lower = -self.config.max_open_speed_pct_s
                requested_upper = min(requested_upper, -retreat_speed)
                upper = min(upper, requested_upper)
            if (
                observation.penetration_mm is not None
                and observation.penetration_mm >= self.config.max_penetration_mm
            ):
                emergency_release = True
                lower = -self.config.max_open_speed_pct_s
                requested_upper = min(
                    requested_upper,
                    -min(1.0, self.config.contact_speed_max_pct_s),
                )
                upper = min(upper, requested_upper)

        if lower > upper:
            # The newly observed safe envelope lies outside the one-cycle
            # acceleration-reachable set. Apply maximum controlled braking;
            # subsequent frames keep shrinking the reference. Reporting the
            # constraint as active preserves this degraded-but-safe condition
            # for diagnostics instead of faulting on ordinary first contact.
            upper = lower
            emergency_release = True
        constrained_velocity = _clamp(velocity, lower, upper)
        constraint_active = emergency_release or not math.isclose(
            constrained_velocity,
            velocity,
            rel_tol=1e-6,
            abs_tol=1e-6,
        )
        self._previous_velocity_pct_s = constrained_velocity

        candidate_reference = self._reference_opening_pct - constrained_velocity * dt_s
        lead_lower = actual_opening_pct - self.config.max_reference_lead_pct
        lead_upper = actual_opening_pct + self.config.max_reference_lead_pct
        self._reference_opening_pct = _clamp(
            candidate_reference,
            max(command.target_opening_pct, lead_lower),
            min(100.0, lead_upper),
        )

        force_reached_now = (
            c_left >= self.config.both_contact_confidence
            and c_right >= self.config.both_contact_confidence
            and abs(control_force - self._adaptive_force_n) <= self.config.force_tolerance_n
        )
        if force_reached_now:
            if self._stable_since_s is None:
                self._stable_since_s = now_s
        else:
            self._stable_since_s = None
        force_reached = (
            self._stable_since_s is not None
            and now_s - self._stable_since_s >= self.config.force_stable_time_s
        )
        position_reached = (
            actual_opening_pct
            <= command.target_opening_pct + self.config.position_tolerance_pct
        )

        return TactileControlOutput(
            reference_opening_pct=self._reference_opening_pct,
            close_speed_pct_s=constrained_velocity,
            control_force_n=control_force,
            adaptive_force_n=self._adaptive_force_n,
            left_stiffness_n_per_pct=self._left_stiffness.upper,
            right_stiffness_n_per_pct=self._right_stiffness.upper,
            contact_weight=weight,
            slip_probability=slip_probability,
            constraint_active=constraint_active,
            force_reached=force_reached,
            position_reached=position_reached,
            elastic_displacement_pct=self._elastic_displacement_pct,
            elastic_velocity_pct_s=self._elastic_velocity_pct_s,
            force_integral_velocity_pct_s=self._force_integral_velocity_pct_s,
        )
