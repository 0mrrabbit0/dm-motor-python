"""Threaded orchestration of two tactile sources and one DM motor controller."""

from __future__ import annotations

import math
import threading
import time
import warnings
from dataclasses import replace
from typing import Any, Callable

from dm_gripper.domain.control_models import (
    AdmittanceConfig,
    DirectForceGraspCommand,
    DirectForcePhase,
    ForceGraspResult,
    SlipControlConfig,
    TactileControlError,
    TactileControlErrorCode,
    TactileControlLifecycle,
    TactileControlState,
    TactileGraspCommand,
    TactileGraspResult,
    TactileSystemConfig,
)
from dm_gripper.domain.control.continuous import ContinuousTactileController
from dm_gripper.domain.control.direct_force import DirectForceController
from dm_gripper.domain.control.perception import TactileObservationFilter
from dm_gripper.ports.motor import MotorControllerPort
from dm_gripper.ports.tactile import TactileSource
from .synchronization import SynchronizedTactileReader


class TactileGraspService:
    """Own tactile sources and continuously refresh the DM tactile reference."""

    def __init__(
        self,
        motor_controller: MotorControllerPort,
        left_source: TactileSource,
        right_source: TactileSource,
        config: TactileSystemConfig,
        *,
        monotonic: Callable[[], float] = time.monotonic,
        monotonic_ns: Callable[[], int] = time.monotonic_ns,
        sleep: Callable[[float], None] = time.sleep,
        stream_publisher: Any | None = None,
    ) -> None:
        config.require_validated()
        if left_source.sensor_id != config.left.serial_number:
            raise TactileControlError(
                TactileControlErrorCode.SENSOR_MISMATCH,
                f"left source is {left_source.sensor_id}, expected {config.left.serial_number}",
            )
        if right_source.sensor_id != config.right.serial_number:
            raise TactileControlError(
                TactileControlErrorCode.SENSOR_MISMATCH,
                f"right source is {right_source.sensor_id}, expected {config.right.serial_number}",
            )
        self._motor = motor_controller
        self.left_source = left_source
        self.right_source = right_source
        self.config = config
        self._monotonic = monotonic
        self._monotonic_ns = monotonic_ns
        self._sleep = sleep
        self._stream_publisher = stream_publisher
        self._stream_error: str | None = None
        self._reader = SynchronizedTactileReader(
            left_source,
            right_source,
            max_pair_delta_ms=config.controller.max_pair_delta_ms,
            monotonic=monotonic,
        )
        self._controller = ContinuousTactileController(config.controller)
        self._direct_controller = DirectForceController(
            config.direct_force, config.controller
        )
        self._left_filter = TactileObservationFilter(config.left, config.controller)
        self._right_filter = TactileObservationFilter(config.right, config.controller)
        self._lock = threading.RLock()
        self._condition = threading.Condition(self._lock)
        self._running = False
        self._thread: threading.Thread | None = None
        self._command_started_s: float | None = None
        self._command: TactileGraspCommand | None = None
        self._direct_command: DirectForceGraspCommand | None = None
        self._result: TactileGraspResult | ForceGraspResult | None = None
        self._release_target_pct: float | None = None
        self._release_speed_pct_s = config.controller.max_open_speed_pct_s
        self._release_force_reference_n = 0.0
        self._release_position_commanded = False
        self._release_deadline_s: float | None = None
        self._last_pair_time_s: float | None = None
        self._last_control_time_s: float | None = None
        self._last_release_control_time_s: float | None = None
        self._state = TactileControlState(
            connected=False,
            lifecycle=TactileControlLifecycle.DISABLED,
        )

    @property
    def is_running(self) -> bool:
        with self._lock:
            return self._running

    def connect(self) -> None:
        with self._lock:
            if self._running:
                raise TactileControlError(
                    TactileControlErrorCode.ALREADY_ACTIVE,
                    "tactile grasp service is already connected",
                )
        opened_left = False
        opened_right = False
        try:
            self.left_source.open()
            opened_left = True
            self.right_source.open()
            opened_right = True
            self._reader.start()
        except Exception:
            if opened_right:
                self.right_source.close()
            if opened_left:
                self.left_source.close()
            raise
        if self._stream_publisher is not None:
            try:
                self._stream_publisher.start()
            except Exception as exc:
                # Observation is deliberately non-critical: failure to create
                # the local viewer socket must never prevent force control.
                self._stream_error = str(exc) or type(exc).__name__
                self._stream_publisher.close()
                self._stream_publisher = None
                warnings.warn(
                    f"tactile viewer stream is unavailable: {self._stream_error}",
                    RuntimeWarning,
                    stacklevel=2,
                )
        with self._lock:
            self._running = True
            self._state = replace(
                self._state,
                connected=True,
                lifecycle=TactileControlLifecycle.DISABLED,
                fault=None,
            )
            self._thread = threading.Thread(
                target=self._run,
                name="tactile-grasp-service",
                daemon=True,
            )
            self._thread.start()
            deadline = self._monotonic() + 3.0
            while self._last_pair_time_s is None and self._running:
                remaining = deadline - self._monotonic()
                if remaining <= 0:
                    break
                self._condition.wait(remaining)
            if self._last_pair_time_s is None:
                fault = self._state.fault or "timed out waiting for the first paired tactile frame"
                raise TactileControlError(TactileControlErrorCode.SENSOR_TIMEOUT, fault)

    def start_grasp(self, command: TactileGraspCommand) -> None:
        now_s = self._monotonic()
        with self._lock:
            if not self._running:
                raise TactileControlError(
                    TactileControlErrorCode.NOT_CONNECTED,
                    "connect tactile sensors before starting a tactile grasp",
                )
            if (
                self._controller.active
                or self._direct_controller.active
                or self._release_target_pct is not None
            ):
                raise TactileControlError(
                    TactileControlErrorCode.ALREADY_ACTIVE,
                    "a tactile grasp or release is already active",
                )
            if self._last_pair_time_s is None:
                raise TactileControlError(
                    TactileControlErrorCode.SENSOR_TIMEOUT,
                    "no valid paired tactile frame has been received yet",
                )
            if (
                now_s - self._last_pair_time_s
                > self.config.controller.max_tactile_age_ms / 1_000.0
            ):
                raise TactileControlError(
                    TactileControlErrorCode.SENSOR_TIMEOUT,
                    "latest paired tactile frame is stale",
                )
            motor_state = self._motor.get_state()
            opening = motor_state.get("opening_pct")
            if opening is None or not math.isfinite(opening):
                raise TactileControlError(
                    TactileControlErrorCode.MOTOR_FAULT,
                    "motor opening feedback is unavailable",
                )
            assert self._last_control_time_s is not None
            self._controller.start(
                command,
                actual_opening_pct=opening,
                now_s=self._last_control_time_s,
            )
            self._command = command
            self._command_started_s = now_s
            self._result = None
            self._release_target_pct = None
            self._state = replace(
                self._state,
                lifecycle=TactileControlLifecycle.ACTIVE,
                active=True,
                target_opening_pct=command.target_opening_pct,
                target_force_n=command.target_force_n,
                adaptive_force_n=command.target_force_n,
                max_force_n=command.max_force_n,
                elastic_displacement_pct=0.0,
                elastic_velocity_pct_s=0.0,
                force_integral_velocity_pct_s=0.0,
                fault=None,
                control_kind="admittance",
                terminal_reason=None,
            )
            self._condition.notify_all()

    def start_force_grasp(self, command: DirectForceGraspCommand) -> None:
        """Start continuous unknown-width tactile admittance control."""
        now_s = self._monotonic()
        with self._lock:
            if not self._running:
                raise TactileControlError(
                    TactileControlErrorCode.NOT_CONNECTED,
                    "connect tactile sensors before starting a force grasp",
                )
            if (
                self._controller.active
                or self._direct_controller.active
                or self._release_target_pct is not None
            ):
                raise TactileControlError(
                    TactileControlErrorCode.ALREADY_ACTIVE,
                    "a tactile grasp or release is already active",
                )
            if self._last_pair_time_s is None or self._last_control_time_s is None:
                raise TactileControlError(
                    TactileControlErrorCode.SENSOR_TIMEOUT,
                    "no valid paired tactile frame has been received yet",
                )
            if (
                now_s - self._last_pair_time_s
                > self.config.controller.max_tactile_age_ms / 1_000.0
            ):
                raise TactileControlError(
                    TactileControlErrorCode.SENSOR_TIMEOUT,
                    "latest paired tactile frame is stale",
                )
            motor_state = self._motor.get_state()
            opening = motor_state.get("opening_pct")
            if opening is None or not math.isfinite(opening):
                raise TactileControlError(
                    TactileControlErrorCode.MOTOR_FAULT,
                    "motor opening feedback is unavailable",
                )
            previous_close_torque = float(
                motor_state.get("closing_torque") or 0.0
            )
            self._direct_controller.start(
                command,
                actual_opening_pct=opening,
                now_s=self._last_control_time_s,
                previous_close_torque_nm=previous_close_torque,
            )
            self._direct_command = command
            self._command = None
            self._command_started_s = now_s
            self._result = None
            self._release_target_pct = None
            self._state = replace(
                self._state,
                lifecycle=TactileControlLifecycle.ACTIVE,
                active=True,
                target_opening_pct=None,
                target_force_n=command.target_force_n,
                adaptive_force_n=command.target_force_n,
                max_force_n=None,
                close_speed_pct_s=0.0,
                direct_force_phase=DirectForcePhase.CONTINUOUS,
                torque_command_nm=0.0,
                motor_torque_limit_nm=(
                    self.config.direct_force.motor_torque_limit_nm
                ),
                contact_cycle=0,
                control_kind="continuous_admittance",
                force_reached=False,
                position_reached=False,
                fault=None,
                terminal_reason=None,
            )
            self._condition.notify_all()

    def wait_for_result(
        self, timeout_s: float | None = None
    ) -> TactileGraspResult | ForceGraspResult:
        with self._condition:
            if self._command_started_s is None and self._result is None:
                raise TactileControlError(
                    TactileControlErrorCode.CONTROL_FAULT,
                    "no tactile grasp command is pending",
                )
            deadline = None if timeout_s is None else self._monotonic() + timeout_s
            while self._result is None:
                remaining = None if deadline is None else deadline - self._monotonic()
                if remaining is not None and remaining <= 0:
                    raise TimeoutError("timed out while waiting for tactile grasp result")
                # Periodically return to Python bytecode so SIGINT remains
                # responsive on runtimes where a long condition wait is not
                # interrupted promptly by the platform threading primitive.
                wait_slice_s = 0.1 if remaining is None else min(0.1, remaining)
                self._condition.wait(wait_slice_s)
            return self._result

    def set_force(self, target_force_n: float, max_force_n: float | None = None) -> None:
        with self._lock:
            if self._state.lifecycle != TactileControlLifecycle.ACTIVE:
                raise TactileControlError(
                    TactileControlErrorCode.CONTROL_FAULT,
                    "no active tactile grasp",
                )
            if self._direct_controller.active:
                self._direct_controller.set_force(target_force_n)
                direct_command = self._direct_controller.command
                assert direct_command is not None
                self._direct_command = direct_command
                target = direct_command.target_force_n
                maximum = None
            else:
                self._controller.set_force(target_force_n, max_force_n)
                command = self._controller.command
                assert command is not None
                self._command = command
                target = command.target_force_n
                maximum = command.max_force_n
            self._state = replace(
                self._state,
                target_force_n=target,
                max_force_n=maximum,
            )

    def get_admittance_config(self) -> AdmittanceConfig:
        """Return a snapshot of the direct-force outer-loop parameters."""

        with self._lock:
            return self._direct_controller.get_admittance_config()

    def configure_admittance(self, config: AdmittanceConfig) -> AdmittanceConfig:
        """Apply direct-force outer-loop parameters as one idle-only update."""

        if not isinstance(config, AdmittanceConfig):
            raise TypeError("config must be an AdmittanceConfig")
        with self._lock:
            if (
                self._controller.active
                or self._direct_controller.active
                or self._release_target_pct is not None
            ):
                raise TactileControlError(
                    TactileControlErrorCode.ALREADY_ACTIVE,
                    "stop tactile control before changing admittance parameters",
                )
            updated = self.config.direct_force.with_admittance_config(config)
            self._direct_controller.configure_admittance(config)
            self.config = replace(self.config, direct_force=updated)
            return self._direct_controller.get_admittance_config()

    def get_slip_control_config(self) -> SlipControlConfig:
        """Return a snapshot of the direct-force slip parameters."""

        with self._lock:
            return self._direct_controller.get_slip_control_config()

    def configure_slip_control(
        self, config: SlipControlConfig
    ) -> SlipControlConfig:
        """Apply direct-force slip parameters as one idle-only update."""

        if not isinstance(config, SlipControlConfig):
            raise TypeError("config must be a SlipControlConfig")
        with self._lock:
            if (
                self._controller.active
                or self._direct_controller.active
                or self._release_target_pct is not None
            ):
                raise TactileControlError(
                    TactileControlErrorCode.ALREADY_ACTIVE,
                    "stop tactile control before changing slip-control parameters",
                )
            updated = self.config.direct_force.with_slip_control_config(config)
            self._direct_controller.configure_slip_control(config)
            self.config = replace(self.config, direct_force=updated)
            return self._direct_controller.get_slip_control_config()

    def release(self, open_to_pct: float, max_open_speed_pct_s: float) -> None:
        if not math.isfinite(open_to_pct) or not 0 <= open_to_pct <= 100:
            raise ValueError("open_to_pct must be finite and in [0, 100]")
        if not math.isfinite(max_open_speed_pct_s) or max_open_speed_pct_s <= 0:
            raise ValueError("max_open_speed_pct_s must be positive and finite")
        if max_open_speed_pct_s > self.config.controller.max_open_speed_pct_s:
            raise ValueError(
                "max_open_speed_pct_s exceeds the configured limit "
                f"{self.config.controller.max_open_speed_pct_s:.3f}%/s"
            )
        motor_state = self._motor.get_state()
        current_opening = motor_state.get("opening_pct")
        if current_opening is None or not math.isfinite(current_opening):
            raise TactileControlError(
                TactileControlErrorCode.MOTOR_FAULT,
                "motor opening feedback is unavailable",
            )
        if open_to_pct < current_opening - self.config.controller.position_tolerance_pct:
            raise ValueError(
                "release_tactile may only increase opening; use grasp_tactile or "
                "set_position for a closing command"
            )
        with self._lock:
            if not self._running:
                raise TactileControlError(
                    TactileControlErrorCode.NOT_CONNECTED,
                    "tactile grasp service is not connected",
                )
            self._release_target_pct = open_to_pct
            self._release_speed_pct_s = max_open_speed_pct_s
            self._release_force_reference_n = max(0.0, self._state.control_force_n)
            self._release_position_commanded = False
            force_ramp_time_s = (
                self._release_force_reference_n
                / self.config.controller.release_force_ramp_n_s
            )
            position_time_s = abs(open_to_pct - current_opening) / max_open_speed_pct_s
            self._release_deadline_s = self._monotonic() + max(
                2.0,
                force_ramp_time_s + 1.5 * position_time_s + 1.0,
            )
            self._last_release_control_time_s = self._last_control_time_s
            self._cancel_pending_result("released", actual_opening_pct=self._state.actual_opening_pct)
            self._controller.stop()
            self._direct_controller.stop()
            self._command = None
            self._direct_command = None
            self._command_started_s = None
            self._state = replace(
                self._state,
                lifecycle=TactileControlLifecycle.RELEASING,
                active=False,
                target_opening_pct=open_to_pct,
                elastic_displacement_pct=0.0,
                elastic_velocity_pct_s=0.0,
                force_integral_velocity_pct_s=0.0,
            )
            self._condition.notify_all()

    def stop(self, reason: str = "cancelled") -> None:
        with self._lock:
            was_direct_force = self._state.control_kind in {
                "direct_force",
                "continuous_admittance",
            }
            self._cancel_pending_result(reason, actual_opening_pct=self._state.actual_opening_pct)
            self._controller.stop()
            self._direct_controller.stop()
            self._command = None
            self._direct_command = None
            self._command_started_s = None
            self._release_target_pct = None
            self._release_position_commanded = False
            self._release_deadline_s = None
            self._motor.stop_tactile_reference()
            self._state = replace(
                self._state,
                lifecycle=TactileControlLifecycle.DISABLED,
                active=False,
                close_speed_pct_s=0.0,
                elastic_displacement_pct=0.0,
                elastic_velocity_pct_s=0.0,
                force_integral_velocity_pct_s=0.0,
                fault=None,
                direct_force_phase=(
                    DirectForcePhase.STOPPED
                    if was_direct_force
                    else DirectForcePhase.IDLE
                ),
                torque_command_nm=0.0,
                control_kind="none",
                terminal_reason=reason,
            )
            self._condition.notify_all()

    def get_state(self) -> TactileControlState:
        with self._lock:
            return self._state

    @staticmethod
    def _pair_delta_ms(left_sample, right_sample) -> float:
        return abs(left_sample.host_timestamp_ns - right_sample.host_timestamp_ns) / 1_000_000.0

    def _run(self) -> None:
        while True:
            with self._lock:
                if not self._running:
                    break
            try:
                pair = self._reader.read_pair(
                    # One missed inference frame must not tear down the whole
                    # force loop. The motor-side 120 ms reference watchdog
                    # independently drops torque to damped zero while this
                    # bounded second-frame window is open.
                    timeout_s=(
                        2.0
                        * self.config.controller.max_tactile_age_ms
                        / 1_000.0
                    )
                )
                left_sample = pair.left
                right_sample = pair.right
                now_s = self._monotonic()
                control_time_s = self._control_timestamp_s(left_sample, right_sample)
                pair_delta_ms = self._pair_delta_ms(left_sample, right_sample)
                if pair_delta_ms > self.config.controller.max_pair_delta_ms:
                    raise TactileControlError(
                        TactileControlErrorCode.SENSOR_DESYNC,
                        f"tactile pair delta {pair_delta_ms:.1f} ms exceeds limit",
                    )
                latest_host_ns = max(left_sample.host_timestamp_ns, right_sample.host_timestamp_ns)
                tactile_age_ms = max(
                    0.0,
                    (self._monotonic_ns() - latest_host_ns) / 1_000_000.0,
                )
                if tactile_age_ms > self.config.controller.max_tactile_age_ms:
                    raise TactileControlError(
                        TactileControlErrorCode.SENSOR_TIMEOUT,
                        f"tactile data age {tactile_age_ms:.1f} ms exceeds limit",
                    )
                if self._stream_publisher is not None:
                    self._stream_publisher.publish((left_sample, right_sample))
                left = self._left_filter.update(left_sample)
                right = self._right_filter.update(right_sample)
                with self._lock:
                    self._last_pair_time_s = now_s
                    self._last_control_time_s = control_time_s
                    self._condition.notify_all()
                self._process_pair(
                    left,
                    right,
                    now_s,
                    control_time_s,
                    tactile_age_ms,
                    pair_delta_ms,
                )
            except Exception as exc:
                self._fault(exc)
                break

    def _process_pair(
        self,
        left,
        right,
        now_s: float,
        control_time_s: float,
        tactile_age_ms: float,
        pair_delta_ms: float,
    ) -> None:
        motor_state = self._motor.get_state()
        opening = motor_state.get("opening_pct")
        if opening is None or not math.isfinite(opening):
            raise TactileControlError(
                TactileControlErrorCode.MOTOR_FAULT,
                "motor opening feedback is unavailable",
            )
        if motor_state.get("error") not in (0, 1):
            raise TactileControlError(
                TactileControlErrorCode.MOTOR_FAULT,
                f"motor error code {motor_state.get('error')}",
            )
        if motor_state.get("enabled") is False:
            raise TactileControlError(
                TactileControlErrorCode.MOTOR_FAULT,
                "motor is disabled",
            )
        if motor_state.get("calibrated") is False:
            raise TactileControlError(
                TactileControlErrorCode.MOTOR_FAULT,
                "gripper position calibration is not loaded",
            )
        if motor_state.get("loop_alive") is False:
            raise TactileControlError(
                TactileControlErrorCode.MOTOR_FAULT,
                "DM motor control loop is not running",
            )
        opening_mm_value = motor_state.get("opening_mm")
        opening_mm = (
            float(opening_mm_value)
            if opening_mm_value is not None and math.isfinite(opening_mm_value)
            else None
        )

        with self._lock:
            command = self._command
            direct_command = self._direct_command
            lifecycle = self._state.lifecycle
            started_s = self._command_started_s
            result_pending = self._result is None
            release_target = self._release_target_pct
            release_position_commanded = self._release_position_commanded
            release_deadline_s = self._release_deadline_s

        if (
            lifecycle == TactileControlLifecycle.ACTIVE
            and direct_command is not None
        ):
            output = self._direct_controller.update(
                left,
                right,
                actual_opening_pct=opening,
                now_s=control_time_s,
                actual_close_torque_nm=float(
                    motor_state.get("closing_torque") or 0.0
                ),
            )
            self._motor.set_tactile_reference(
                output.reference_opening_pct,
                output.close_speed_pct_s,
                kp=self.config.direct_force.motor_kp,
                kd=self.config.direct_force.motor_kd,
                torque_limit_nm=output.motor_torque_limit_nm,
                timeout_s=self.config.controller.motor_reference_timeout_s,
            )

            with self._lock:
                self._state = replace(
                    self._state,
                    actual_opening_pct=opening,
                    actual_opening_mm=opening_mm,
                    close_speed_pct_s=output.close_speed_pct_s,
                    control_force_n=output.control_force_n,
                    left_force_n=left.normal_force_n,
                    right_force_n=right.normal_force_n,
                    left_contact_confidence=left.contact_confidence,
                    right_contact_confidence=right.contact_confidence,
                    left_contact=(
                        left.contact_confidence >= 0.5
                    ),
                    right_contact=(
                        right.contact_confidence >= 0.5
                    ),
                    force_error_n=(
                        output.adaptive_force_n - output.control_force_n
                    ),
                    slip_probability=output.slip_probability,
                    adaptive_force_n=output.adaptive_force_n,
                    tactile_age_ms=tactile_age_ms,
                    pair_delta_ms=pair_delta_ms,
                    constraint_active=output.constraint_active,
                    force_reached=output.force_reached,
                    position_reached=False,
                    direct_force_phase=output.phase,
                    torque_command_nm=0.0,
                    motor_torque_limit_nm=(
                        output.motor_torque_limit_nm
                    ),
                    actual_motor_torque_nm=float(
                        motor_state.get("closing_torque") or 0.0
                    ),
                    contact_cycle=output.contact_cycle,
                    active_limit=(
                        "motion"
                        if output.constraint_active
                        else None
                    ),
                )

            if result_pending and output.force_reached:
                self._complete_force(
                    True,
                    "target_force_reached",
                    opening,
                    left.normal_force_n,
                    right.normal_force_n,
                    output.control_force_n,
                    output.contact_cycle,
                )
            elif (
                result_pending
                and started_s is not None
                and now_s - started_s >= direct_command.timeout_s
            ):
                self._complete_force(
                    False,
                    "timeout",
                    opening,
                    left.normal_force_n,
                    right.normal_force_n,
                    output.control_force_n,
                    output.contact_cycle,
                )
                self.stop("timeout")

        elif lifecycle == TactileControlLifecycle.ACTIVE and command is not None:
            output = self._controller.update(
                left,
                right,
                actual_opening_pct=opening,
                now_s=control_time_s,
            )
            self._motor.set_tactile_reference(
                output.reference_opening_pct,
                output.close_speed_pct_s,
                kp=self.config.controller.motor_kp,
                kd=self.config.controller.motor_kd,
                timeout_s=self.config.controller.motor_reference_timeout_s,
            )
            with self._lock:
                self._state = replace(
                    self._state,
                    actual_opening_pct=opening,
                    actual_opening_mm=opening_mm,
                    close_speed_pct_s=output.close_speed_pct_s,
                    control_force_n=output.control_force_n,
                    left_force_n=left.normal_force_n,
                    right_force_n=right.normal_force_n,
                    left_contact_confidence=left.contact_confidence,
                    right_contact_confidence=right.contact_confidence,
                    left_contact=(
                        left.contact_confidence
                        >= self.config.controller.both_contact_confidence
                    ),
                    right_contact=(
                        right.contact_confidence
                        >= self.config.controller.both_contact_confidence
                    ),
                    force_error_n=(
                        output.adaptive_force_n - output.control_force_n
                    ),
                    slip_probability=output.slip_probability,
                    adaptive_force_n=output.adaptive_force_n,
                    left_stiffness_n_per_pct=output.left_stiffness_n_per_pct,
                    right_stiffness_n_per_pct=output.right_stiffness_n_per_pct,
                    tactile_age_ms=tactile_age_ms,
                    pair_delta_ms=pair_delta_ms,
                    constraint_active=output.constraint_active,
                    force_reached=output.force_reached,
                    position_reached=output.position_reached,
                    elastic_displacement_pct=output.elastic_displacement_pct,
                    elastic_velocity_pct_s=output.elastic_velocity_pct_s,
                    force_integral_velocity_pct_s=(
                        output.force_integral_velocity_pct_s
                    ),
                    actual_motor_torque_nm=float(
                        motor_state.get("closing_torque") or 0.0
                    ),
                    active_limit=("safety" if output.constraint_active else None),
                )

            if result_pending and output.force_reached:
                self._complete(
                    True,
                    "target_force_reached",
                    opening,
                    left.normal_force_n,
                    right.normal_force_n,
                    output.control_force_n,
                    output.position_reached,
                    True,
                )
            elif result_pending and output.position_reached:
                reason = (
                    "position_limit_reached"
                    if max(left.contact_confidence, right.contact_confidence) > 0.15
                    else "no_contact"
                )
                self._complete(
                    False,
                    reason,
                    opening,
                    left.normal_force_n,
                    right.normal_force_n,
                    output.control_force_n,
                    True,
                    False,
                )
                self.stop(reason)
            elif (
                result_pending
                and started_s is not None
                and now_s - started_s >= command.timeout_s
            ):
                self._complete(
                    False,
                    "timeout",
                    opening,
                    left.normal_force_n,
                    right.normal_force_n,
                    output.control_force_n,
                    output.position_reached,
                    False,
                )
                self.stop("timeout")

        elif lifecycle == TactileControlLifecycle.RELEASING and release_target is not None:
            if release_deadline_s is not None and now_s > release_deadline_s:
                raise TactileControlError(
                    TactileControlErrorCode.TIMEOUT,
                    "tactile release timed out",
                )
            with self._lock:
                previous_release_time = self._last_release_control_time_s
                self._last_release_control_time_s = control_time_s
            dt_s = (
                1.0 / 60.0
                if previous_release_time is None
                else max(0.0, control_time_s - previous_release_time)
            )
            with self._lock:
                self._release_force_reference_n = max(
                    0.0,
                    self._release_force_reference_n
                    - self.config.controller.release_force_ramp_n_s * dt_s,
                )
                release_force_reference = self._release_force_reference_n
            current_force = max(left.normal_force_n, right.normal_force_n)
            if release_position_commanded:
                with self._lock:
                    self._state = replace(
                        self._state,
                        actual_opening_pct=opening,
                        actual_opening_mm=opening_mm,
                        close_speed_pct_s=0.0,
                        control_force_n=current_force,
                        left_force_n=left.normal_force_n,
                        right_force_n=right.normal_force_n,
                        tactile_age_ms=tactile_age_ms,
                        pair_delta_ms=pair_delta_ms,
                    )
                velocity = motor_state.get("velocity", 0.0)
                if (
                    abs(opening - release_target)
                    <= self.config.controller.position_tolerance_pct
                    and (velocity is None or abs(velocity) < 0.1)
                ):
                    with self._lock:
                        self._release_target_pct = None
                        self._release_position_commanded = False
                        self._release_deadline_s = None
                        self._state = replace(
                            self._state,
                            lifecycle=TactileControlLifecycle.DISABLED,
                            active=False,
                            close_speed_pct_s=0.0,
                            force_reached=False,
                            position_reached=True,
                            direct_force_phase=DirectForcePhase.IDLE,
                            torque_command_nm=0.0,
                            control_kind="none",
                            terminal_reason="released",
                        )
            elif current_force > self.config.controller.release_contact_force_n:
                force_release_error = max(
                    0.0,
                    current_force - release_force_reference,
                )
                open_speed = min(
                    self._release_speed_pct_s,
                    max(0.2, 4.0 * force_release_error),
                )
                reference = min(
                    100.0,
                    opening + min(
                        self.config.controller.max_reference_lead_pct,
                        open_speed * max(dt_s, 0.005),
                    ),
                )
                self._motor.set_tactile_reference(
                    reference,
                    -open_speed,
                    kp=self.config.controller.motor_kp,
                    kd=self.config.controller.motor_kd,
                    timeout_s=self.config.controller.motor_reference_timeout_s,
                )
            else:
                self._motor.move_to_pct(
                    release_target,
                    duration=max(
                        0.05,
                        abs(release_target - opening) / self._release_speed_pct_s,
                    ),
                )
                with self._lock:
                    self._release_position_commanded = True
                    self._state = replace(
                        self._state,
                        active=False,
                        close_speed_pct_s=0.0,
                        force_reached=False,
                        position_reached=False,
                    )

        else:
            with self._lock:
                self._state = replace(
                    self._state,
                    actual_opening_pct=opening,
                    actual_opening_mm=opening_mm,
                    left_force_n=left.normal_force_n,
                    right_force_n=right.normal_force_n,
                    left_contact_confidence=left.contact_confidence,
                    right_contact_confidence=right.contact_confidence,
                    left_contact=(left.contact_confidence >= 0.5),
                    right_contact=(right.contact_confidence >= 0.5),
                    slip_probability=max(left.slip_probability, right.slip_probability),
                    tactile_age_ms=tactile_age_ms,
                    pair_delta_ms=pair_delta_ms,
                )

    @staticmethod
    def _control_timestamp_s(left_sample, right_sample) -> float:
        return 0.5 * (
            left_sample.host_timestamp_ns + right_sample.host_timestamp_ns
        ) / 1_000_000_000.0

    def _complete(
        self,
        success: bool,
        reason: str,
        opening: float,
        left_force: float,
        right_force: float,
        control_force: float,
        position_reached: bool,
        force_reached: bool,
    ) -> None:
        with self._condition:
            command = self._command
            started_s = self._command_started_s
            if command is None or started_s is None or self._result is not None:
                return
            self._result = TactileGraspResult(
                success=success,
                reason=reason,
                elapsed_s=max(0.0, self._monotonic() - started_s),
                requested_opening_pct=command.target_opening_pct,
                actual_opening_pct=opening,
                requested_force_n=command.target_force_n,
                actual_force_n=control_force,
                left_force_n=left_force,
                right_force_n=right_force,
                position_reached=position_reached,
                force_reached=force_reached,
            )
            self._condition.notify_all()

    def _complete_force(
        self,
        success: bool,
        reason: str,
        opening: float,
        left_force: float,
        right_force: float,
        control_force: float,
        contact_cycle: int,
    ) -> None:
        with self._condition:
            command = self._direct_command
            started_s = self._command_started_s
            if command is None or started_s is None or self._result is not None:
                return
            self._result = ForceGraspResult(
                success=success,
                reason=reason,
                elapsed_s=max(0.0, self._monotonic() - started_s),
                requested_force_n=command.target_force_n,
                actual_force_n=control_force,
                left_force_n=left_force,
                right_force_n=right_force,
                actual_opening_pct=opening,
                contact_cycle=contact_cycle,
            )
            self._condition.notify_all()

    def _cancel_pending_result(
        self,
        reason: str,
        *,
        actual_opening_pct: float | None,
    ) -> None:
        if self._command_started_s is None or self._result is not None:
            return
        opening = 0.0 if actual_opening_pct is None else actual_opening_pct
        if self._direct_command is not None:
            self._result = ForceGraspResult(
                success=False,
                reason=reason,
                elapsed_s=max(0.0, self._monotonic() - self._command_started_s),
                requested_force_n=self._direct_command.target_force_n,
                actual_force_n=self._state.control_force_n,
                left_force_n=self._state.left_force_n,
                right_force_n=self._state.right_force_n,
                actual_opening_pct=opening,
                contact_cycle=self._state.contact_cycle,
            )
        elif self._command is not None:
            self._result = TactileGraspResult(
                success=False,
                reason=reason,
                elapsed_s=max(0.0, self._monotonic() - self._command_started_s),
                requested_opening_pct=self._command.target_opening_pct,
                actual_opening_pct=opening,
                requested_force_n=self._command.target_force_n,
                actual_force_n=self._state.control_force_n,
                left_force_n=self._state.left_force_n,
                right_force_n=self._state.right_force_n,
                position_reached=False,
                force_reached=False,
            )
        self._condition.notify_all()

    def _fault(self, exc: Exception) -> None:
        message = str(exc) or type(exc).__name__
        with self._lock:
            failure_policy = (
                None
                if self._direct_command is None
                else self._direct_command.tactile_failure_policy.value
            )
        try:
            self._motor.stop_tactile_reference()
        except Exception:
            pass
        if failure_policy == "release":
            try:
                motor_state = self._motor.get_state()
                opening = float(motor_state.get("opening_pct") or 0.0)
                self._motor.move_to_pct(
                    100.0,
                    duration=max(
                        0.1,
                        (100.0 - opening)
                        / self.config.controller.max_open_speed_pct_s,
                    ),
                )
            except Exception:
                pass
        self._reader.stop()
        if self._stream_publisher is not None:
            self._stream_publisher.close()
        with self._condition:
            self._controller.stop()
            self._direct_controller.stop()
            self._running = False
            self._state = replace(
                self._state,
                lifecycle=TactileControlLifecycle.FAULT,
                active=False,
                close_speed_pct_s=0.0,
                force_reached=False,
                position_reached=False,
                elastic_displacement_pct=0.0,
                elastic_velocity_pct_s=0.0,
                force_integral_velocity_pct_s=0.0,
                fault=message,
                terminal_reason="fault",
                direct_force_phase=DirectForcePhase.STOPPED,
                torque_command_nm=0.0,
            )
            if self._direct_command is not None and self._result is None:
                motor_state = self._motor.get_state()
                opening_value = motor_state.get("opening_pct")
                opening = 0.0 if opening_value is None else opening_value
                self._result = ForceGraspResult(
                    success=False,
                    reason="fault",
                    elapsed_s=max(
                        0.0,
                        self._monotonic()
                        - (self._command_started_s or self._monotonic()),
                    ),
                    requested_force_n=self._direct_command.target_force_n,
                    actual_force_n=self._state.control_force_n,
                    left_force_n=self._state.left_force_n,
                    right_force_n=self._state.right_force_n,
                    actual_opening_pct=opening,
                    contact_cycle=self._state.contact_cycle,
                )
            elif self._command is not None and self._result is None:
                motor_state = self._motor.get_state()
                opening_value = motor_state.get("opening_pct")
                opening = 0.0 if opening_value is None else opening_value
                self._result = TactileGraspResult(
                    success=False,
                    reason="fault",
                    elapsed_s=max(
                        0.0,
                        self._monotonic() - (self._command_started_s or self._monotonic()),
                    ),
                    requested_opening_pct=self._command.target_opening_pct,
                    actual_opening_pct=opening,
                    requested_force_n=self._command.target_force_n,
                    actual_force_n=self._state.control_force_n,
                    left_force_n=self._state.left_force_n,
                    right_force_n=self._state.right_force_n,
                    position_reached=False,
                    force_reached=False,
                )
            self._condition.notify_all()

    def close(self) -> None:
        with self._lock:
            self._running = False
            self._release_position_commanded = False
            self._release_deadline_s = None
            self._controller.stop()
            self._direct_controller.stop()
        try:
            self._motor.stop_tactile_reference()
        except Exception:
            pass
        self._reader.stop()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if self._stream_publisher is not None:
            self._stream_publisher.close()
        try:
            self.right_source.close()
        finally:
            self.left_source.close()
        with self._lock:
            self._state = replace(
                self._state,
                connected=False,
                lifecycle=TactileControlLifecycle.DISABLED,
                active=False,
                force_reached=False,
                position_reached=False,
                elastic_displacement_pct=0.0,
                elastic_velocity_pct_s=0.0,
                force_integral_velocity_pct_s=0.0,
            )
