"""Continuous tactile-force admittance for a rack-and-pinion gripper."""

from __future__ import annotations

import math

from ..control_models import (
    AdmittanceConfig,
    DirectForceControlOutput,
    DirectForceControllerConfig,
    DirectForceGraspCommand,
    DirectForcePhase,
    SlipControlConfig,
    TactileControlError,
    TactileControlErrorCode,
    TactileControllerConfig,
    TactileObservation,
)
from .perception import smoothstep01


def _clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(upper, value))


class DirectForceController:
    """One uninterrupted force-to-motion control law.

    Positive velocity closes the jaws. No contact state is required: zero
    measured force creates a closing command, rising force continuously adds
    damping, force above the target creates an opening command, and removing
    an object immediately restores the free-space closing command.
    """

    def __init__(
        self,
        force_config: DirectForceControllerConfig,
        safety_config: TactileControllerConfig,
    ) -> None:
        self.config = force_config
        self.safety = safety_config
        self._command: DirectForceGraspCommand | None = None
        self._phase = DirectForcePhase.IDLE
        self._last_update_s: float | None = None
        self._reference_opening_pct = 100.0
        self._velocity_pct_s = 0.0
        self._previous_force_n: float | None = None
        self._filtered_force_rate_n_s = 0.0
        self._adaptive_force_n = 0.0
        self._slip_candidate_since_s: float | None = None
        self._stable_since_s: float | None = None
        self._force_reached_latched = False
        self._contact_cycle = 0

    @property
    def active(self) -> bool:
        return self._command is not None

    @property
    def command(self) -> DirectForceGraspCommand | None:
        return self._command

    @property
    def phase(self) -> DirectForcePhase:
        return self._phase

    def start(
        self,
        command: DirectForceGraspCommand,
        *,
        actual_opening_pct: float,
        now_s: float,
        previous_close_torque_nm: float = 0.0,
    ) -> None:
        if not math.isfinite(actual_opening_pct):
            raise TactileControlError(
                TactileControlErrorCode.MOTOR_FAULT,
                "motor opening feedback is not finite",
            )
        if not math.isfinite(now_s):
            raise TactileControlError(
                TactileControlErrorCode.CONTROL_FAULT,
                "controller start time is not finite",
            )
        self._command = command
        self._phase = DirectForcePhase.CONTINUOUS
        self._last_update_s = now_s
        self._reference_opening_pct = _clamp(actual_opening_pct, 0.0, 100.0)
        self._velocity_pct_s = 0.0
        self._previous_force_n = None
        self._filtered_force_rate_n_s = 0.0
        self._adaptive_force_n = command.target_force_n
        self._slip_candidate_since_s = None
        self._stable_since_s = None
        self._force_reached_latched = False
        self._contact_cycle = 0

    def set_force(self, target_force_n: float) -> None:
        command = self._require_active()
        if not math.isfinite(target_force_n) or target_force_n <= 0:
            raise ValueError("target_force_n must be positive and finite")
        self._command = DirectForceGraspCommand(
            target_force_n=float(target_force_n),
            timeout_s=command.timeout_s,
            adaptive_slip=command.adaptive_slip,
            tactile_failure_policy=command.tactile_failure_policy,
        )
        self._adaptive_force_n = float(target_force_n)
        self._slip_candidate_since_s = None
        self._stable_since_s = None
        self._force_reached_latched = False

    def get_admittance_config(self) -> AdmittanceConfig:
        """Return the currently selected outer-loop parameters."""

        return self.config.admittance_config()

    def configure_admittance(self, config: AdmittanceConfig) -> None:
        """Atomically replace outer-loop parameters while control is idle."""

        if self.active:
            raise TactileControlError(
                TactileControlErrorCode.ALREADY_ACTIVE,
                "stop tactile force control before changing admittance parameters",
            )
        self.config = self.config.with_admittance_config(config)

    def get_slip_control_config(self) -> SlipControlConfig:
        """Return the currently selected slip filtering parameters."""

        return self.config.slip_control_config()

    def configure_slip_control(self, config: SlipControlConfig) -> None:
        """Atomically replace slip filtering parameters while control is idle."""

        if self.active:
            raise TactileControlError(
                TactileControlErrorCode.ALREADY_ACTIVE,
                "stop tactile force control before changing slip-control parameters",
            )
        self.config = self.config.with_slip_control_config(config)

    def stop(self) -> None:
        self._command = None
        self._phase = DirectForcePhase.IDLE
        self._last_update_s = None
        self._velocity_pct_s = 0.0
        self._previous_force_n = None
        self._filtered_force_rate_n_s = 0.0
        self._slip_candidate_since_s = None
        self._stable_since_s = None
        self._force_reached_latched = False

    def update(
        self,
        left: TactileObservation,
        right: TactileObservation,
        *,
        actual_opening_pct: float,
        now_s: float,
        actual_close_torque_nm: float | None = None,
    ) -> DirectForceControlOutput:
        command = self._require_active()
        if not math.isfinite(actual_opening_pct):
            raise TactileControlError(
                TactileControlErrorCode.MOTOR_FAULT,
                "motor opening feedback is not finite",
            )
        if self._last_update_s is None or now_s <= self._last_update_s:
            raise TactileControlError(
                TactileControlErrorCode.CONTROL_FAULT,
                "force controller time must increase on every tactile frame",
            )
        dt_s = now_s - self._last_update_s
        self._last_update_s = now_s
        if dt_s > 2.0 * self.safety.max_tactile_age_ms / 1_000.0:
            raise TactileControlError(
                TactileControlErrorCode.SENSOR_TIMEOUT,
                f"tactile update interval is too large: {dt_s * 1000.0:.1f} ms",
            )

        left_force_n = max(0.0, left.normal_force_n)
        right_force_n = max(0.0, right.normal_force_n)
        force_n = 0.5 * (left_force_n + right_force_n)
        raw_force_rate_n_s = (
            0.0
            if self._previous_force_n is None
            else (force_n - self._previous_force_n) / dt_s
        )
        self._previous_force_n = force_n
        rate_alpha = dt_s / (
            self.config.force_rate_filter_time_constant_s + dt_s
        )
        self._filtered_force_rate_n_s += rate_alpha * (
            raw_force_rate_n_s - self._filtered_force_rate_n_s
        )

        slip_probability = max(left.slip_probability, right.slip_probability)
        dynamic_slip_probability = max(
            self._dynamic_slip_probability(left),
            self._dynamic_slip_probability(right),
        )
        bilateral_contact = min(
            _clamp(left.contact_confidence, 0.0, 1.0),
            _clamp(right.contact_confidence, 0.0, 1.0),
        )
        slip_candidate = (
            dynamic_slip_probability >= self.config.slip_probability_threshold
            and bilateral_contact >= 0.8
            and abs(self._velocity_pct_s) <= self.config.slip_motion_gate_pct_s
        )
        if slip_candidate:
            if self._slip_candidate_since_s is None:
                self._slip_candidate_since_s = now_s
        else:
            self._slip_candidate_since_s = None
        persistent_slip = (
            self._slip_candidate_since_s is not None
            and now_s - self._slip_candidate_since_s
            >= self.config.slip_persistence_s
        )
        if command.adaptive_slip:
            if persistent_slip:
                self._adaptive_force_n += (
                    self.safety.slip_force_increase_n_s
                    * dynamic_slip_probability
                    * dt_s
                )
            else:
                self._adaptive_force_n -= (
                    self.safety.stable_force_decrease_n_s * dt_s
                )
        adaptive_max_n = (
            command.target_force_n * self.config.slip_target_multiplier
        )
        self._adaptive_force_n = _clamp(
            self._adaptive_force_n,
            command.target_force_n,
            adaptive_max_n,
        )

        force_error_n = self._adaptive_force_n - force_n
        contact_ratio = force_n / max(self._adaptive_force_n, 1e-9)
        contact_weight = smoothstep01(contact_ratio)
        effective_damping = (
            self.config.free_damping_s_inv
            + self.config.contact_damping_s_inv * contact_weight
            + self.config.force_rate_damping_per_n
            * max(0.0, self._filtered_force_rate_n_s)
        )

        # Implicit Euler keeps the virtual mass-damper stable when Xense frame
        # intervals jitter or a force step arrives in a single frame.
        numerator = (
            self.config.admittance_mass * self._velocity_pct_s
            + dt_s * self.config.force_gain_pct_s2_per_n * force_error_n
        )
        denominator = self.config.admittance_mass + dt_s * effective_damping
        unconstrained_velocity = numerator / denominator
        requested_velocity = _clamp(
            unconstrained_velocity,
            -self.config.max_open_speed_pct_s,
            self.config.max_close_speed_pct_s,
        )
        # Keep the committed compliant branch: the virtual mass, damping and
        # fixed motor-torque ceiling already bound motion. An extra contact
        # speed cap or reversal slew limiter makes externally applied force
        # feel sticky and delays outward motion.
        velocity = requested_velocity

        bounded_opening_pct = _clamp(actual_opening_pct, 0.0, 100.0)
        if bounded_opening_pct <= 0.0 and velocity > 0.0:
            velocity = 0.0
        elif bounded_opening_pct >= 100.0 and velocity < 0.0:
            velocity = 0.0

        candidate_reference = self._reference_opening_pct - velocity * dt_s
        reference_lower = max(
            0.0,
            bounded_opening_pct - self.safety.max_reference_lead_pct,
        )
        reference_upper = min(
            100.0,
            bounded_opening_pct + self.safety.max_reference_lead_pct,
        )
        reference = _clamp(
            candidate_reference,
            reference_lower,
            reference_upper,
        )
        constraint_active = not (
            math.isclose(velocity, unconstrained_velocity, abs_tol=1e-9)
            and math.isclose(reference, candidate_reference, abs_tol=1e-9)
        )
        self._velocity_pct_s = velocity
        self._reference_opening_pct = reference

        within_tolerance = (
            abs(command.target_force_n - force_n)
            <= self.safety.force_tolerance_n
        )
        force_reached = False
        if within_tolerance:
            if self._stable_since_s is None:
                self._stable_since_s = now_s
            elif (
                now_s - self._stable_since_s
                >= self.safety.force_stable_time_s
            ):
                force_reached = True
                if not self._force_reached_latched:
                    self._contact_cycle += 1
                    self._force_reached_latched = True
        else:
            self._stable_since_s = None
            self._force_reached_latched = False

        return DirectForceControlOutput(
            phase=DirectForcePhase.CONTINUOUS,
            reference_opening_pct=reference,
            close_speed_pct_s=velocity,
            control_force_n=force_n,
            adaptive_force_n=self._adaptive_force_n,
            slip_probability=slip_probability,
            constraint_active=constraint_active,
            force_reached=force_reached,
            contact_cycle=self._contact_cycle,
            motor_torque_limit_nm=self.config.motor_torque_limit_nm,
        )

    def _dynamic_slip_probability(self, observation: TactileObservation) -> float:
        """Return marker-motion slip evidence, excluding static shear load."""
        marker_speed = observation.marker_speed
        entropy_rate = observation.marker_entropy_rate
        if marker_speed is None or entropy_rate is None:
            return 0.0
        speed_score = smoothstep01(
            (marker_speed - self.safety.slip_marker_speed_start)
            / (
                self.safety.slip_marker_speed_full
                - self.safety.slip_marker_speed_start
            )
        )
        entropy_score = smoothstep01(
            (entropy_rate - self.safety.slip_entropy_rate_start)
            / (
                self.safety.slip_entropy_rate_full
                - self.safety.slip_entropy_rate_start
            )
        )
        return min(speed_score, entropy_score)

    def _require_active(self) -> DirectForceGraspCommand:
        if self._command is None:
            raise TactileControlError(
                TactileControlErrorCode.CONTROL_FAULT,
                "continuous force controller is not active",
            )
        return self._command
