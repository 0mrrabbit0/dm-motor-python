"""
DM4310 Gripper SDK — simple API for robotic arm end-effector.

Usage:
    from dm_gripper import Gripper

    with Gripper() as g:
        g.set_position(50)                    # open to 50%
        g.set_position(0, force_limit=0.5)    # close with 0.5Nm limit
        g.set_torque(0.3)                     # constant grip force
        print(g.get_state())
"""
from __future__ import annotations

import json
import math
import os
import signal
import threading
import time
from dataclasses import replace
from typing import TYPE_CHECKING, Any

from dm_gripper.runtime import (
    open_motor_session,
    open_tactile_service,
    resolve_calibration,
)

if TYPE_CHECKING:
    from dm_gripper.domain.control_models import (
        AdmittanceConfig,
        AdmittanceProfile,
        ForceGraspResult,
        SlipControlConfig,
        TactileControlState,
        TactileGraspResult,
    )

_PKG_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_CALIBRATION_ENV = "DM_GRIPPER_CALIBRATION"
_SOURCE_CALIB = os.path.join(
    os.path.dirname(os.path.dirname(_PKG_DIR)),
    "gripper_calibration.json",
)
_USER_CALIB = os.path.join(
    os.path.expanduser("~"),
    ".config",
    "dm-gripper",
    "gripper_calibration.json",
)
_SYSTEM_CALIB = "/etc/dm-gripper/gripper_calibration.json"


def _default_calibration_path(device_id: str | None = None) -> str:
    """Resolve an external calibration without binding it to the SDK wheel."""
    return resolve_calibration(
        None,
        device_id=device_id,
        source_checkout_path=_SOURCE_CALIB,
    )


def _resolve_calibration_path(
    calib_path: str | None,
    device_id: str | None = None,
) -> str:
    return resolve_calibration(
        calib_path,
        device_id=device_id,
        source_checkout_path=_SOURCE_CALIB,
    )


class Gripper:
    """High-level gripper SDK for robotic arm integration.

    Args:
        can_id: Motor CAN ID (default 0x01)
        mst_id: Motor feedback ID (default 0x11)
        adapter_sn: USB-CANFD adapter serial number (None = auto-detect)
        calib_path: Calibration file for this motor/gripper pair. ``None``
            resolves ``DM_GRIPPER_CALIBRATION``, then the source-checkout,
            per-user and system configuration locations. The binary SDK does
            not contain a motor-specific calibration.
        device_id: Optional device profile under ``devices/<device_id>`` when
            resolving a calibration from a configuration directory.
        friction_path: Optional friction model identified for this mechanism.
        auto_enable: Enable motor on init (default True)

    Example::

        with Gripper() as g:
            g.set_position(0)          # close
            g.set_position(100)        # open
            g.set_position(0, force_limit=0.5)  # close with force limit
            g.set_torque(0.3)          # constant grip
    """

    def __init__(
        self,
        can_id: int = 0x01,
        mst_id: int = 0x11,
        adapter_sn: str | None = None,
        calib_path: str | None = None,
        friction_path: str | None = None,
        auto_enable: bool = True,
        *,
        device_id: str | None = None,
    ) -> None:
        calib = _resolve_calibration_path(calib_path, device_id)
        self._dev, self._ctrl = open_motor_session(
            can_id=can_id,
            master_id=mst_id,
            adapter_serial=adapter_sn,
            calibration_path=calib,
            friction_path=friction_path,
            auto_enable=auto_enable,
        )
        self._tactile_service: Any | None = None
        self._calib_path = calib

    # ── Core API ──

    def set_position(self, percent: float, force_limit: float | None = None,
                     speed: float = 1.0):
        """Move gripper to target opening.

        Args:
            percent: Opening percentage, 0 = fully closed, 100 = fully open.
            force_limit: If None, pure position mode (ignores obstacles).
                         If >0, force-limited mode — pushes with at most
                         this many Nm, stops when blocked.
            speed: Speed multiplier 0.1 (slow) to 1.0 (fastest safe speed).
        """
        self._stop_tactile_for_manual_command()
        percent = max(0.0, min(100.0, percent))
        speed = max(0.1, min(1.0, speed))

        if force_limit is not None:
            force_limit = abs(force_limit)
            self._ctrl.grip_pct(percent, force_limit)
        else:
            duration = self._ctrl.move_duration / speed
            self._ctrl.move_to_pct(percent, duration=duration)

    def set_torque(self, torque: float):
        """Constant torque mode.

        Args:
            torque: Torque in Nm. Positive = close direction,
                    negative = open direction.
        """
        self._stop_tactile_for_manual_command()
        # Map user convention (positive=close) to motor direction
        angle_sign = 1.0 if self._ctrl._angle_open > self._ctrl._angle_close else -1.0
        self._ctrl.set_torque(-angle_sign * abs(torque) if torque > 0 else angle_sign * abs(torque))

    def stop(self):
        """Stop and hold at current position."""
        self._stop_tactile_for_manual_command()
        self._ctrl.stop()

    def get_state(self) -> dict:
        """Get current gripper state.

        Returns:
            dict with keys:
                position: Opening percentage (0-100)
                torque: Current torque (Nm)
                velocity: Current velocity (rad/s)
                mode: "position", "torque", "hybrid", or "tactile"
                is_moving: Whether gripper is in motion
                error: Motor error code (1=OK, 0=disabled, 9=undervoltage)
                temperature: Motor temperature (°C)
        """
        s = self._ctrl.get_state()
        return {
            "position": round(s["opening_pct"], 1) if s["opening_pct"] is not None else None,
            "torque": round(s["torque"], 3),
            "velocity": round(s["velocity"], 3),
            "mode": s["mode"],
            "is_moving": abs(s["velocity"]) > 0.1,
            "error": s["error"],
            "temperature": s["t_mos"],
        }

    def wait_until_reached(self, timeout: float = 5.0) -> bool:
        """Block until gripper reaches target or timeout.

        Returns True if target reached, False if timeout.
        """
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            s = self._ctrl.get_state()
            if s["traj_done"] and abs(s["velocity"]) < 0.1:
                return True
            time.sleep(0.02)
        return False

    # ── Tactile force-position control ──

    def connect_tactile(
        self,
        left_serial: str,
        right_serial: str,
        *,
        config_path: str,
        publish_stream: bool = True,
        stream_path: str | None = None,
    ) -> None:
        """Connect two calibrated Xense sensors for continuous tactile control.

        The configuration must explicitly match both serial numbers and carry
        validated force-axis, scale, bias, and safety parameters. By default,
        a read-only local stream is published so DM Tactile Studio can observe
        the same frames without opening either Xense device.
        """
        # XenseSDK installs a process-wide SIGINT handler while opening its
        # cameras. It only prints "Interrupt signal (2) received" instead of
        # raising KeyboardInterrupt, which can leave an application loop alive.
        # Restore the handler owned by the Python application after all Xense
        # initialization paths. signal.signal() is legal only in the main
        # thread, so worker-thread users retain the platform's current handler.
        previous_sigint_handler = (
            signal.getsignal(signal.SIGINT)
            if threading.current_thread() is threading.main_thread()
            else None
        )
        try:
            self._connect_tactile_impl(
                left_serial,
                right_serial,
                config_path=config_path,
                publish_stream=publish_stream,
                stream_path=stream_path,
            )
        finally:
            if previous_sigint_handler is not None:
                signal.signal(signal.SIGINT, previous_sigint_handler)

    def _connect_tactile_impl(
        self,
        left_serial: str,
        right_serial: str,
        *,
        config_path: str,
        publish_stream: bool,
        stream_path: str | None,
    ) -> None:
        if self._tactile_service is not None:
            raise RuntimeError("tactile sensors are already connected")
        service = open_tactile_service(
            self._ctrl,
            left_serial,
            right_serial,
            config_path=config_path,
            publish_stream=publish_stream,
            stream_path=stream_path,
        )
        self._tactile_service = service

    def grasp_tactile(
        self,
        target_opening_pct: float,
        target_force_n: float,
        max_force_n: float,
        max_close_speed_pct_s: float = 20.0,
        timeout_s: float = 5.0,
        adaptive_slip: bool = True,
    ) -> "TactileGraspResult":
        """Close continuously toward both an opening and tactile-force target.

        The call returns when a stable force is established, the requested
        opening is reached without contact, a timeout occurs, or a fault is
        detected. On success, tactile control remains active in the background.
        """
        from dm_gripper.domain.control_models import TactileGraspCommand

        service = self._require_tactile_service()
        try:
            command = TactileGraspCommand(
                target_opening_pct=float(target_opening_pct),
                target_force_n=float(target_force_n),
                max_force_n=float(max_force_n),
                max_close_speed_pct_s=float(max_close_speed_pct_s),
                timeout_s=float(timeout_s),
                adaptive_slip=bool(adaptive_slip),
            )
        except (TypeError, ValueError) as exc:
            raise ValueError(f"invalid tactile grasp arguments: {exc}") from exc
        service.start_grasp(command)
        return service.wait_for_result(timeout_s=timeout_s + 1.0)

    def grasp_force(
        self,
        target_force_n: float,
        *,
        slip_control: bool = False,
        tactile_failure_policy: str = "release",
        timeout_s: float = 15.0,
    ) -> "ForceGraspResult":
        """Continuously regulate force on an unknown-width object.

        One variable-damping admittance law remains active through free motion,
        first contact, force holding, object deformation and object removal.
        No object width, target opening, contact state or per-call force ceiling
        is required.

        Args:
            target_force_n: Desired mean normal force per finger in newtons.
            slip_control: Continuously increase the target while tactile slip
                evidence is present, bounded by the configured multiplier.
            tactile_failure_policy: ``release`` (default) or ``hold`` when
                tactile acquisition, synchronization, or inference fails.
            timeout_s: Time allowed for the first stable force acquisition.

        Returns:
            The first contact-acquisition result.  On success the force loop
            remains active in the background.
        """
        from dm_gripper.domain.control_models import DirectForceGraspCommand

        service = self._require_tactile_service()
        try:
            command = DirectForceGraspCommand(
                target_force_n=float(target_force_n),
                timeout_s=float(timeout_s),
                adaptive_slip=bool(slip_control),
                tactile_failure_policy=tactile_failure_policy,
            )
        except (TypeError, ValueError) as exc:
            raise ValueError(f"invalid direct-force grasp arguments: {exc}") from exc
        service.start_force_grasp(command)
        try:
            return service.wait_for_result(timeout_s=float(timeout_s) + 1.0)
        except KeyboardInterrupt:
            # Cancel the motor reference before propagating SIGINT to the
            # application. This keeps Ctrl+C responsive even while the first
            # force acquisition is still blocking in this API call.
            try:
                service.stop("interrupted")
            finally:
                raise

    def set_grasp_force(
        self,
        target_force_n: float,
    ) -> None:
        """Continuously update the force target of an active tactile grasp."""
        self._require_tactile_service().set_force(target_force_n)

    def get_admittance_config(self) -> "AdmittanceConfig":
        """Return the active session's immutable admittance configuration."""

        return self._require_tactile_service().get_admittance_config()

    def configure_admittance(
        self,
        profile: "AdmittanceProfile | str | None" = None,
        *,
        mass: float | None = None,
        force_gain: float | None = None,
        free_damping: float | None = None,
        contact_damping: float | None = None,
        force_rate_damping: float | None = None,
        force_rate_filter_time: float | None = None,
        max_close_speed: float | None = None,
        max_open_speed: float | None = None,
    ) -> "AdmittanceConfig":
        """Configure the continuous force-to-motion law before grasping.

        With no profile, unspecified values retain the configuration loaded by
        :meth:`connect_tactile`. With a profile, unspecified values come from
        that profile. The update is session-only and rejected while any
        tactile grasp or release is active.
        """

        from dm_gripper.domain.control_models import AdmittanceConfig

        service = self._require_tactile_service()
        base = (
            service.get_admittance_config()
            if profile is None
            else AdmittanceConfig.from_profile(profile)
        )
        overrides = {
            "mass": mass,
            "force_gain": force_gain,
            "free_damping": free_damping,
            "contact_damping": contact_damping,
            "force_rate_damping": force_rate_damping,
            "force_rate_filter_time": force_rate_filter_time,
            "max_close_speed": max_close_speed,
            "max_open_speed": max_open_speed,
        }
        configured = replace(
            base,
            **{name: value for name, value in overrides.items() if value is not None},
        )
        return service.configure_admittance(configured)

    def get_slip_control_config(self) -> "SlipControlConfig":
        """Return the active session's immutable slip-control configuration."""

        return self._require_tactile_service().get_slip_control_config()

    def configure_slip_control(
        self,
        *,
        target_multiplier: float | None = None,
        motion_gate: float | None = None,
        persistence: float | None = None,
        probability_threshold: float | None = None,
    ) -> "SlipControlConfig":
        """Configure slip filtering before starting tactile force control."""

        service = self._require_tactile_service()
        base = service.get_slip_control_config()
        overrides = {
            "target_multiplier": target_multiplier,
            "motion_gate": motion_gate,
            "persistence": persistence,
            "probability_threshold": probability_threshold,
        }
        configured = replace(
            base,
            **{name: value for name, value in overrides.items() if value is not None},
        )
        return service.configure_slip_control(configured)

    def get_tactile_state(self) -> "TactileControlState":
        """Return an immutable snapshot of tactile control and safety state."""
        if self._tactile_service is None:
            from dm_gripper.domain.control_models import TactileControlState

            return TactileControlState()
        return self._tactile_service.get_state()

    def get_force_state(self) -> "TactileControlState":
        """Return the direct-force phase, force, torque, and safety snapshot."""
        return self.get_tactile_state()

    def release_tactile(
        self,
        open_to_pct: float = 100.0,
        max_open_speed_pct_s: float = 60.0,
    ) -> None:
        """Ramp tactile force down, then open using a bounded position move."""
        self._require_tactile_service().release(open_to_pct, max_open_speed_pct_s)

    def release_force(
        self,
        open_to_pct: float = 100.0,
        max_open_speed_pct_s: float = 60.0,
    ) -> None:
        """Ramp force down and leave direct-force control by opening safely."""
        self.release_tactile(open_to_pct, max_open_speed_pct_s)

    def stop_tactile(self) -> None:
        """Cancel tactile closing and hold the current measured position."""
        if self._tactile_service is not None:
            self._tactile_service.stop()

    def disconnect_tactile(self) -> None:
        """Stop tactile control and release both Xense devices."""
        service, self._tactile_service = self._tactile_service, None
        if service is not None:
            service.close()

    def _require_tactile_service(self):
        if self._tactile_service is None:
            raise RuntimeError("tactile sensors are not connected; call connect_tactile() first")
        return self._tactile_service

    def _stop_tactile_for_manual_command(self) -> None:
        if self._tactile_service is not None:
            state = self._tactile_service.get_state()
            if state.active or state.lifecycle.value == "releasing":
                self._tactile_service.stop("manual command")

    # ── Calibration ──

    def calibrate(self, output_path: str | None = None):
        """Interactive calibration. Finds mechanical limits and sets zero.

        Results replace the active external calibration unless ``output_path``
        selects a different destination.
        """
        destination = (
            self._calib_path
            if output_path is None
            else os.path.abspath(os.path.expanduser(output_path))
        )
        was_enabled = self._ctrl._enabled
        if was_enabled:
            self._ctrl.disable()
        self._ctrl.calibrate_auto()
        self._ctrl.save_calibration(destination)
        self._calib_path = destination
        if was_enabled or True:
            self._ctrl.enable()

    # ── Lifecycle ──

    def close(self):
        """Disable motor and close CAN connection."""
        self.disconnect_tactile()
        if self._ctrl:
            try:
                self._ctrl.disable()
            except Exception:
                pass
        if self._dev:
            self._dev.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass
