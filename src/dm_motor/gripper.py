"""
DM4310 controller for a single-motor rack-and-pinion parallel gripper.

Mechanical structure: motor → central pinion → two opposed racks → jaws.

Position moves use minimum-jerk trajectory shaping. Optional friction
feedforward is loaded only when a model identified for the current mechanism
is explicitly supplied. Direct tactile force control bypasses that position
friction model and uses its own verified transmission map.

Three control modes:
  POSITION — move jaws to target opening (mm/%%/rad)
  TORQUE   — constant grip torque
  HYBRID   — move to target, stop/comply when force exceeds limit
"""
from __future__ import annotations

import json
import math
import os
import threading
import time
from enum import Enum
from typing import Callable

from dm_motor.sdk import DmDevice
from dm_motor.lugre import LuGreModel


class GripperMode(Enum):
    POSITION = "position"
    TORQUE = "torque"
    HYBRID = "hybrid"
    TACTILE = "tactile"
    TACTILE_TORQUE = "tactile_torque"


class GripperState(Enum):
    IDLE = "idle"
    TRACKING = "tracking"
    HOLDING = "holding"
    COMPLYING = "complying"


# --- Defaults ---
_DEFAULT_KP_TRACK = 5.0
_DEFAULT_KD_TRACK = 2.0
_DEFAULT_KP_HOLD = 2.0
_DEFAULT_KD_HOLD = 1.5
_DEFAULT_KD_COMPLY = 2.0
_DEFAULT_KD_TORQUE = 0.5

_DEFAULT_TAU_FRICTION = 0.0   # No mechanism-specific model is assumed by default
_DEFAULT_MOVE_DURATION = 1.0  # full travel duration (s) — validated smooth at 0.6s/60%

_DEFAULT_HYSTERESIS = 0.8
_DEFAULT_TAU_SAFETY = 3.0

_LOOP_PERIOD_S = 0.005  # 200 Hz command/watchdog loop
_TEMP_MOS_MAX = 80
_TEMP_ROTOR_MAX = 100
_FEEDBACK_TIMEOUT_S = 0.5

# Keep normal commands just inside the calibrated mechanical open stop.  The
# calibration endpoint is found by deliberately stalling the mechanism, so it
# must be treated as a hard limit rather than a position-hold target.
_OPEN_LIMIT_MARGIN_RAD = 0.02
_TACTILE_REFERENCE_LEAD_PCT = 2.0
_TACTILE_MAX_CLOSE_SPEED_PCT_S = 100.0
_TACTILE_MAX_OPEN_SPEED_PCT_S = 60.0
_TACTILE_MAX_KP = 5.0
_TACTILE_MAX_KD = 5.0

_CALIBRATION_PROMPT = object()


# --- Minimum-jerk trajectory generator ---

class MinJerkTrajectory:
    """Generates smooth position/velocity profiles with zero accel at endpoints."""

    def __init__(self, q0: float, qf: float, duration: float):
        self.q0 = q0
        self.qf = qf
        self.duration = max(duration, 0.05)
        self.t_start = time.monotonic()

    def sample(self) -> tuple[float, float, bool]:
        """Returns (q_des, dq_des, done)."""
        t = time.monotonic() - self.t_start
        if t >= self.duration:
            return self.qf, 0.0, True

        s = t / self.duration
        # Minimum-jerk: s(t) = 10s³ - 15s⁴ + 6s⁵
        phase = 10 * s**3 - 15 * s**4 + 6 * s**5
        # ds/dt for velocity feedforward
        dphase = (30 * s**2 - 60 * s**3 + 30 * s**4) / self.duration

        q_des = self.q0 + (self.qf - self.q0) * phase
        dq_des = (self.qf - self.q0) * dphase
        return q_des, dq_des, False


class GripperController:
    """High-level gripper controller with trajectory shaping."""

    def __init__(
        self,
        device: DmDevice,
        can_id: int,
        mst_id: int,
        *,
        kp_track: float = _DEFAULT_KP_TRACK,
        kd_track: float = _DEFAULT_KD_TRACK,
        kp_hold: float = _DEFAULT_KP_HOLD,
        kd_hold: float = _DEFAULT_KD_HOLD,
        kd_comply: float = _DEFAULT_KD_COMPLY,
        kd_torque: float = _DEFAULT_KD_TORQUE,
        tau_friction: float = _DEFAULT_TAU_FRICTION,
        move_duration: float = _DEFAULT_MOVE_DURATION,
        hysteresis: float = _DEFAULT_HYSTERESIS,
        tau_safety: float = _DEFAULT_TAU_SAFETY,
        on_state_change: Callable[[GripperState, GripperState], None] | None = None,
    ):
        self._dev = device
        self._can_id = can_id
        self._mst_id = mst_id

        self.kp_track = kp_track
        self.kd_track = kd_track
        self.kp_hold = kp_hold
        self.kd_hold = kd_hold
        self.kd_comply = kd_comply
        self.kd_torque = kd_torque
        self.tau_friction = tau_friction
        self.move_duration = move_duration
        self.hysteresis = hysteresis
        self.tau_safety = tau_safety
        self._on_state_change = on_state_change

        # Calibration
        self._angle_close = None
        self._angle_open = None
        self._stroke_mm = None
        self._calibrated = False

        # Control state
        self._mode = GripperMode.POSITION
        self._state = GripperState.IDLE
        self._target_angle = 0.0
        self._target_tau = 0.0
        self._force_limit = 5.0
        self._hold_angle = 0.0
        self._tactile_reference_angle = 0.0
        self._tactile_reference_velocity = 0.0
        self._tactile_reference_kp = 1.0
        self._tactile_reference_kd = 1.2
        self._tactile_reference_torque_limit_nm: float | None = None
        self._tactile_reference_time = 0.0
        self._tactile_reference_timeout_s = 0.12
        self._tactile_torque_reference_nm = 0.0
        self._tactile_torque_reference_velocity = 0.0
        self._tactile_torque_kd = 0.1
        self._tactile_torque_reference_time = 0.0
        self._tactile_torque_reference_timeout_s = 0.12

        # Trajectory (None when holding at target)
        self._traj: MinJerkTrajectory | None = None
        self._traj_done = True

        self._running = False
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self._enabled = False
        self._fault_reason: str | None = None

        self._last_fb_time = 0.0
        self._last_fb_source_time: float | None = None
        self._pos = 0.0
        self._vel = 0.0
        self._tau = 0.0
        self._err = 0
        self._t_mos = 0
        self._t_rotor = 0
        self._tau_cmd_filtered = 0.0  # low-pass filtered torque command
        self._traj_end_time = 0.0     # time when trajectory finished
        self._kd_motion = 0.5         # Kd during motion

        # Stall detection for hybrid mode
        self._stall_pos = 0.0
        self._stall_time = 0.0
        self._stalled = False

        # LuGre friction compensation (loaded from gripper_friction.json)
        self._lugre: LuGreModel | None = None

    # ── Calibration ──

    def calibrate_auto(self, calib_tau: float = 0.4,
                       stall_confirm_s: float = 0.3,
                       pos_change_threshold: float = 0.01,
                       *,
                       limit_b_is_open: bool | None = None,
                       stroke_mm: float | None | object = _CALIBRATION_PROMPT,
                       abort_requested: Callable[[], bool] | None = None,
                       orientation_resolver: Callable[[], bool] | None = None):
        """Auto calibration via stall detection.

        ``limit_b_is_open`` and ``stroke_mm`` let graphical or automated
        callers supply the two answers that the interactive demo normally
        requests.  Omitting them preserves the original terminal prompts.
        ``abort_requested`` is checked throughout each limit search so an
        application can provide a responsive emergency stop. Graphical callers
        can supply ``orientation_resolver`` to ask the operator only after the
        mechanism has reached Limit B.
        """
        print("\n=== Gripper Auto-Calibration ===")

        previous_stroke_mm = (
            float(self._stroke_mm)
            if self._stroke_mm is not None
            and math.isfinite(float(self._stroke_mm))
            and float(self._stroke_mm) > 0
            else None
        )

        if (
            stroke_mm is not _CALIBRATION_PROMPT
            and stroke_mm is not None
            and (not math.isfinite(stroke_mm) or stroke_mm <= 0)
        ):
            raise ValueError("stroke_mm must be positive and finite")

        self._stop_loop()
        for _ in range(5):
            self._dev.enable(self._can_id)
            time.sleep(0.005)
        self._enabled = True
        time.sleep(0.2)

        for _ in range(100):
            self._dev.control_mit(
                self._can_id, kp=0, kd=1.0, q=0, dq=0, tau=0)
            time.sleep(0.005)

        def _drive_until_stall(tau_cmd: float, label: str) -> float:
            last_check_pos = None
            last_check_time = time.monotonic()
            stable_since = None

            while True:
                if abort_requested is not None and abort_requested():
                    self._dev.control_mit(
                        self._can_id, kp=0, kd=1.0, q=0, dq=0, tau=0)
                    raise RuntimeError("calibration aborted")
                self._dev.control_mit(
                    self._can_id, kp=0, kd=0.5, q=0, dq=0, tau=tau_cmd)
                time.sleep(0.005)
                fb = self._dev.get_feedback(self._mst_id)
                if not fb:
                    continue
                pos = fb["q"]
                if fb["err"] not in (0, 1):
                    print(f"  {label}: {pos:+.4f} rad (motor err={fb['err']})")
                    time.sleep(0.1)
                    for _ in range(5):
                        self._dev.enable(self._can_id)
                        time.sleep(0.005)
                    time.sleep(0.1)
                    return pos
                if fb["err"] == 0:
                    self._dev.enable(self._can_id)
                    time.sleep(0.005)
                    stable_since = None
                    continue
                now = time.monotonic()
                if now - last_check_time >= 0.1:
                    if last_check_pos is not None:
                        if abs(pos - last_check_pos) < pos_change_threshold:
                            if stable_since is None:
                                stable_since = now
                            elif now - stable_since >= stall_confirm_s:
                                print(f"  {label}: {pos:+.4f} rad (stalled)")
                                return pos
                        else:
                            stable_since = None
                    last_check_pos = pos
                    last_check_time = now

        # Find both limits
        print("\n[1/3] Finding limit A (-tau)...")
        angle_neg = _drive_until_stall(-calib_tau, "Limit A")

        for _ in range(50):
            self._dev.control_mit(self._can_id, kp=0, kd=1.0, q=0, dq=0, tau=0)
            time.sleep(0.01)

        print("[2/3] Finding limit B (+tau)...")
        angle_pos = _drive_until_stall(+calib_tau, "Limit B")

        for _ in range(50):
            self._dev.control_mit(self._can_id, kp=0, kd=1.0, q=0, dq=0, tau=0)
            time.sleep(0.01)
        for _ in range(5):
            self._dev.disable(self._can_id)
            time.sleep(0.005)
        self._enabled = False

        travel_rad = abs(angle_pos - angle_neg)
        print(f"\n  Limit A: {angle_neg:+.4f} rad")
        print(f"  Limit B: {angle_pos:+.4f} rad")
        print(f"  Travel:  {travel_rad:.4f} rad ({travel_rad / 6.2832:.2f} turns)")

        print("\n  Gripper is now at Limit B (the +tau end).")
        if limit_b_is_open is None:
            if orientation_resolver is not None:
                limit_b_is_open = bool(orientation_resolver())
            else:
                answer = input(">> Is the gripper currently OPEN or CLOSED? (o/c): ").strip().lower()
                limit_b_is_open = answer.startswith("o")
        if limit_b_is_open:
            angle_open = angle_pos
            close_tau = -abs(calib_tau)
        else:
            angle_open = angle_neg
            close_tau = abs(calib_tau)

        # Re-seek the mechanical closed stop before setting zero.  Limit B may
        # be the open end, and a fixed-duration position move does not
        # guarantee that a full-stroke gripper reaches the opposite end.
        for _ in range(5):
            self._dev.enable(self._can_id)
            time.sleep(0.005)
        self._enabled = True
        time.sleep(0.1)

        print("[3/3] Confirming closed limit before setting zero...")
        angle_close = _drive_until_stall(close_tau, "Closed limit")
        travel = angle_open - angle_close

        # The last stall-seek command continues applying a small closing
        # torque, keeping the jaws on the mechanical stop while zero is saved.
        self._dev.set_zero(self._can_id)
        time.sleep(0.1)
        # Persist zero to motor flash — survives power cycles
        self._dev.save_params(self._can_id)
        time.sleep(0.2)
        for _ in range(5):
            self._dev.disable(self._can_id)
            time.sleep(0.005)
        self._enabled = False

        # Recalculate angles relative to new zero (closed = 0)
        self._angle_close = 0.0
        self._angle_open = travel

        print(f"  Zero saved to motor flash (persists across power cycles).")
        print(f"  Closed: {self._angle_close:+.4f} rad (= 0)")
        print(f"  Open:   {self._angle_open:+.4f} rad")

        if stroke_mm is _CALIBRATION_PROMPT:
            try:
                keep_text = (
                    f"keep {previous_stroke_mm:g} mm"
                    if previous_stroke_mm is not None
                    else "skip"
                )
                s = input(
                    ">> Jaw opening at fully open (mm), or Enter to "
                    f"{keep_text}: "
                ).strip()
                self._stroke_mm = (
                    float(s) if s else previous_stroke_mm
                )
            except ValueError:
                self._stroke_mm = previous_stroke_mm
        else:
            self._stroke_mm = stroke_mm

        self._calibrated = True
        print("Calibration complete.\n")

    def auto_home(self, path: str = None):
        """Auto-home on startup: find closed limit, set zero, apply saved travel.

        Only needs the travel distance from a previous full calibration.
        Takes ~3-5 seconds. No user interaction required.
        """
        if path is None:
            path = self._default_calib_path()
        if not os.path.exists(path):
            raise RuntimeError(
                "No calibration file. Run calibrate_auto() first to establish travel distance.")

        with open(path) as f:
            data = json.load(f)
        travel = data["angle_open"] - data["angle_close"]
        stroke_mm = data.get("stroke_mm")

        print("[AUTO-HOME] Finding closed limit...")
        self._stop_loop()

        # Enable motor
        for _ in range(5):
            self._dev.enable(self._can_id)
            time.sleep(0.005)
        self._enabled = True
        time.sleep(0.2)

        # Warm up feedback
        for _ in range(50):
            self._dev.control_mit(
                self._can_id, kp=0, kd=1.0, q=0, dq=0, tau=0)
            time.sleep(0.005)

        # Drive toward closed limit with small torque
        # Determine direction: close is at the smaller-travel end
        # If travel < 0, close is at higher angle → drive positive
        # If travel > 0, close is at lower angle → drive negative
        close_tau = 0.4 if travel < 0 else -0.4

        last_pos = None
        last_check = time.monotonic()
        stable_since = None

        while True:
            self._dev.control_mit(
                self._can_id, kp=0, kd=0.5, q=0, dq=0, tau=close_tau)
            time.sleep(0.005)
            fb = self._dev.get_feedback(self._mst_id)
            if not fb:
                continue
            if fb["err"] not in (0, 1):
                # Hit limit hard enough to trigger error → use this as limit
                pos = fb["q"]
                print(f"  Closed limit: {pos:+.4f} rad (motor err={fb['err']})")
                time.sleep(0.1)
                for _ in range(5):
                    self._dev.enable(self._can_id)
                    time.sleep(0.005)
                time.sleep(0.1)
                break
            if fb["err"] == 0:
                self._dev.enable(self._can_id)
                time.sleep(0.005)
                stable_since = None
                continue
            pos = fb["q"]
            now = time.monotonic()
            if now - last_check >= 0.1:
                if last_pos is not None and abs(pos - last_pos) < 0.01:
                    if stable_since is None:
                        stable_since = now
                    elif now - stable_since >= 0.3:
                        print(f"  Closed limit: {pos:+.4f} rad (stalled)")
                        break
                else:
                    stable_since = None
                last_pos = pos
                last_check = now

        # Set zero at closed position and persist to flash
        for _ in range(50):
            self._dev.control_mit(
                self._can_id, kp=0, kd=1.0, q=0, dq=0, tau=0)
            time.sleep(0.005)
        self._dev.set_zero(self._can_id)
        time.sleep(0.1)
        self._dev.save_params(self._can_id)
        time.sleep(0.2)

        # Disable
        for _ in range(5):
            self._dev.disable(self._can_id)
            time.sleep(0.005)
        self._enabled = False

        self._angle_close = 0.0
        self._angle_open = travel
        self._stroke_mm = stroke_mm
        self._calibrated = True

        # Save updated calibration
        self.save_calibration(path)

        print(f"[AUTO-HOME] Done. close=0, open={travel:+.4f} rad")

    def save_calibration(self, path: str = None):
        if not self._calibrated:
            raise RuntimeError("Not calibrated")
        if path is None:
            path = self._default_calib_path()
        data = {"angle_close": self._angle_close, "angle_open": self._angle_open,
                "stroke_mm": self._stroke_mm}
        with open(path, "w") as f:
            json.dump(data, f, indent=2)
        print(f"Saved to {path}")

    def load_calibration(self, path: str = None):
        if path is None:
            path = self._default_calib_path()
        with open(path) as f:
            data = json.load(f)
        self._angle_close = data["angle_close"]
        self._angle_open = data["angle_open"]
        self._stroke_mm = data.get("stroke_mm")
        self._calibrated = True
        print(f"Calibration loaded: close={self._angle_close:.4f}, open={self._angle_open:.4f}")

    def load_friction(self, path: str = None):
        if path is None:
            pkg_dir = os.path.dirname(os.path.abspath(__file__))
            path = os.path.join(os.path.dirname(os.path.dirname(pkg_dir)),
                                "gripper_friction.json")
        if not os.path.exists(path):
            return False
        self._lugre = LuGreModel.load(path)
        print(f"Friction model loaded: Fc={self._lugre.fc:.4f}, Fs={self._lugre.fs:.4f}, "
              f"vs={self._lugre.vs:.2f}")
        return True

    def _default_calib_path(self):
        pkg_dir = os.path.dirname(os.path.abspath(__file__))
        return os.path.join(os.path.dirname(os.path.dirname(pkg_dir)),
                            "gripper_calibration.json")

    def _mm_to_rad(self, mm: float) -> float:
        if not self._calibrated or self._stroke_mm is None:
            raise RuntimeError("Calibration with stroke_mm required")
        ratio = (self._angle_open - self._angle_close) / self._stroke_mm
        return self._angle_close + mm * ratio

    def _rad_to_mm(self, rad: float) -> float | None:
        if not self._calibrated or self._stroke_mm is None:
            return None
        return (rad - self._angle_close) / (self._angle_open - self._angle_close) * self._stroke_mm

    def _pct_to_rad(self, pct: float) -> float:
        if not self._calibrated:
            raise RuntimeError("Calibration required")
        return self._angle_close + (self._angle_open - self._angle_close) * pct / 100.0

    def _rad_to_pct(self, rad: float) -> float | None:
        if not self._calibrated:
            return None
        return (rad - self._angle_close) / (self._angle_open - self._angle_close) * 100.0

    # ── Lifecycle ──

    def enable(self):
        feedback_start_s = time.monotonic()
        for _ in range(5):
            self._dev.enable(self._can_id)
            time.sleep(0.005)
        self._enabled = True
        time.sleep(0.1)
        for _ in range(100):
            self._dev.control_mit(
                self._can_id, kp=0, kd=self.kd_track, q=0, dq=0, tau=0)
            time.sleep(_LOOP_PERIOD_S)
        fb, received_s = self._feedback_snapshot()
        if fb is None or received_s is None or received_s < feedback_start_s:
            self._enabled = False
            try:
                for _ in range(3):
                    self._dev.disable(self._can_id)
                    time.sleep(_LOOP_PERIOD_S)
            except Exception:
                pass
            raise RuntimeError(self._feedback_timeout_detail("enable failed"))
        self._pos = fb["q"]
        self._target_angle = fb["q"]
        self._last_fb_source_time = received_s
        self._mode = GripperMode.POSITION
        self._traj = None
        self._traj_done = True
        self._ensure_loop()

    def disable(self):
        self._stop_loop()
        if self._enabled:
            for _ in range(10):
                self._dev.control_mit(
                    self._can_id, kp=0, kd=self.kd_track, q=0, dq=0, tau=0)
                time.sleep(0.01)
            for _ in range(5):
                self._dev.disable(self._can_id)
                time.sleep(0.005)
            self._enabled = False
        self._set_state(GripperState.IDLE)

    def _stop_loop(self):
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)

    def __enter__(self):
        self.enable()
        return self

    def __exit__(self, *exc):
        self.disable()

    # ── High-level commands ──

    def move_to_angle(self, angle_rad: float, duration: float | None = None):
        """Position mode: smooth move to target angle."""
        angle_rad = self._clamp_angle(angle_rad)
        dur = duration or self._compute_duration(angle_rad)
        with self._lock:
            # Replaying an already active target must not restart its
            # trajectory.  In particular, repeated "open" button events at
            # 100% must remain a no-op at the open limit.
            if (
                self._mode == GripperMode.POSITION
                and math.isclose(angle_rad, self._target_angle, abs_tol=1e-6)
            ):
                return
            self._mode = GripperMode.POSITION
            self._target_angle = angle_rad
            self._traj = MinJerkTrajectory(self._pos, angle_rad, dur)
            self._traj_done = False
            self._tau_cmd_filtered = 0.0
            if self._lugre is not None:
                self._lugre.reset()
        self._ensure_loop()

    def move_to_mm(self, opening_mm: float, duration: float | None = None):
        self.move_to_angle(self._mm_to_rad(opening_mm), duration)

    def move_to_pct(self, pct: float, duration: float | None = None):
        pct = max(0.0, min(100.0, pct))
        self.move_to_angle(self._pct_to_rad(pct), duration)

    def set_torque(self, torque: float):
        torque = max(-self.tau_safety, min(self.tau_safety, torque))
        with self._lock:
            self._mode = GripperMode.TORQUE
            self._target_tau = torque
            self._traj = None
            self._traj_done = True
            self._tau_cmd_filtered = 0.0
            if self._lugre is not None:
                self._lugre.reset()
        self._ensure_loop()

    def set_tactile_reference(
        self,
        opening_pct: float,
        close_speed_pct_s: float,
        *,
        kp: float = 1.0,
        kd: float = 1.2,
        torque_limit_nm: float | None = None,
        timeout_s: float = 0.12,
    ):
        """Execute a continuous tactile reference without changing motor mode.

        ``close_speed_pct_s`` is positive while closing. The reference must be
        refreshed by the tactile supervisor; a stale reference is converted to
        a damped hold by the 200 Hz motor loop.
        """
        if not self._calibrated:
            raise RuntimeError("Calibrate first")
        values = (opening_pct, close_speed_pct_s, kp, kd, timeout_s)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("tactile reference values must be finite")
        if torque_limit_nm is not None and not math.isfinite(torque_limit_nm):
            raise ValueError("tactile torque limit must be finite")
        if not 0 <= kp <= _TACTILE_MAX_KP:
            raise ValueError(f"kp must be in [0, {_TACTILE_MAX_KP}]")
        if not 0 < kd <= _TACTILE_MAX_KD:
            raise ValueError(f"kd must be in (0, {_TACTILE_MAX_KD}]")
        if timeout_s <= 0:
            raise ValueError("timeout_s must be positive")
        if torque_limit_nm is not None and not 0 < torque_limit_nm <= self.tau_safety:
            raise ValueError(
                "tactile torque limit must be positive and no greater than "
                f"{self.tau_safety:.3f} Nm"
            )
        if not (
            -_TACTILE_MAX_OPEN_SPEED_PCT_S
            <= close_speed_pct_s
            <= _TACTILE_MAX_CLOSE_SPEED_PCT_S
        ):
            raise ValueError(
                "tactile speed must remain in "
                f"[-{_TACTILE_MAX_OPEN_SPEED_PCT_S}, "
                f"{_TACTILE_MAX_CLOSE_SPEED_PCT_S}]%/s"
            )
        opening_pct = max(0.0, min(100.0, opening_pct))
        angle = self._clamp_angle(self._pct_to_rad(opening_pct))
        angle_per_pct = (self._angle_open - self._angle_close) / 100.0
        max_reference_lead_rad = (
            abs(angle_per_pct) * _TACTILE_REFERENCE_LEAD_PCT
        )
        angle = max(
            self._pos - max_reference_lead_rad,
            min(self._pos + max_reference_lead_rad, angle),
        )
        angle = self._clamp_angle(angle)
        velocity = -close_speed_pct_s * angle_per_pct
        with self._lock:
            self._mode = GripperMode.TACTILE
            self._tactile_reference_angle = angle
            self._tactile_reference_velocity = velocity
            self._tactile_reference_kp = kp
            self._tactile_reference_kd = kd
            self._tactile_reference_torque_limit_nm = torque_limit_nm
            self._tactile_reference_timeout_s = timeout_s
            self._tactile_reference_time = time.monotonic()
            self._traj = None
            self._traj_done = True
            self._tau_cmd_filtered = 0.0
            if self._lugre is not None:
                self._lugre.reset()
        self._ensure_loop()

    def stop_tactile_reference(self):
        """Leave tactile mode and hold the current measured position."""
        with self._lock:
            if self._mode not in (GripperMode.TACTILE, GripperMode.TACTILE_TORQUE):
                return
            self._mode = GripperMode.POSITION
            self._target_angle = self._pos
            self._traj = None
            self._traj_done = True
            self._tactile_reference_time = 0.0
            self._tactile_reference_torque_limit_nm = None
            self._tactile_torque_reference_nm = 0.0
            self._tactile_torque_reference_velocity = 0.0
            self._tactile_torque_reference_time = 0.0
            self._tau_cmd_filtered = 0.0

    def set_tactile_torque_reference(
        self,
        close_torque_nm: float,
        *,
        close_speed_pct_s: float = 0.0,
        kd: float = 0.1,
        timeout_s: float = 0.12,
    ):
        """Refresh one closing-positive tactile torque reference.

        The reference is converted to the calibrated motor direction here so
        the tactile controller never needs to hard-code the motor sign.  A
        stale reference becomes zero torque with damping in the 200 Hz loop.
        """
        if not self._calibrated:
            raise RuntimeError("Calibrate first")
        values = (close_torque_nm, close_speed_pct_s, kd, timeout_s)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("tactile torque reference values must be finite")
        if abs(close_torque_nm) > self.tau_safety:
            raise ValueError(
                f"tactile torque must remain within +/-{self.tau_safety:.3f} Nm"
            )
        if not 0 <= kd <= _TACTILE_MAX_KD:
            raise ValueError(f"kd must be in [0, {_TACTILE_MAX_KD}]")
        if not (
            -_TACTILE_MAX_OPEN_SPEED_PCT_S
            <= close_speed_pct_s
            <= _TACTILE_MAX_CLOSE_SPEED_PCT_S
        ):
            raise ValueError(
                "tactile torque speed must remain in "
                f"[-{_TACTILE_MAX_OPEN_SPEED_PCT_S}, "
                f"{_TACTILE_MAX_CLOSE_SPEED_PCT_S}]%/s"
            )
        if timeout_s <= 0:
            raise ValueError("timeout_s must be positive")
        open_direction = 1.0 if self._angle_open > self._angle_close else -1.0
        motor_torque = -open_direction * close_torque_nm
        angle_per_pct = (self._angle_open - self._angle_close) / 100.0
        motor_velocity = -close_speed_pct_s * angle_per_pct
        with self._lock:
            self._mode = GripperMode.TACTILE_TORQUE
            self._tactile_torque_reference_nm = motor_torque
            self._tactile_torque_reference_velocity = motor_velocity
            self._tactile_torque_kd = kd
            self._tactile_torque_reference_timeout_s = timeout_s
            self._tactile_torque_reference_time = time.monotonic()
            self._traj = None
            self._traj_done = True
            if self._lugre is not None:
                self._lugre.reset()
        self._ensure_loop()

    def stop_tactile_torque_reference(self):
        """Leave direct tactile torque mode and hold measured position."""
        with self._lock:
            if self._mode != GripperMode.TACTILE_TORQUE:
                return
            self._mode = GripperMode.POSITION
            self._target_angle = self._pos
            self._traj = None
            self._traj_done = True
            self._tactile_torque_reference_nm = 0.0
            self._tactile_torque_reference_velocity = 0.0
            self._tactile_torque_reference_time = 0.0
            self._tau_cmd_filtered = 0.0

    def grip(self, angle_rad: float, force_limit: float, duration: float | None = None):
        """Hybrid mode: move to angle with force limit (always positive Nm)."""
        angle_rad = self._clamp_angle(angle_rad)
        force_limit = max(0.01, min(abs(force_limit), self.tau_safety))
        with self._lock:
            self._mode = GripperMode.HYBRID
            self._target_angle = angle_rad
            self._force_limit = force_limit
            self._set_state(GripperState.TRACKING)
        self._ensure_loop()

    def grip_pct(self, pct: float, force_limit: float, duration: float | None = None):
        pct = max(0.0, min(100.0, pct))
        self.grip(self._pct_to_rad(pct), force_limit, duration)

    def open_gripper(self, force_limit: float | None = None):
        if not self._calibrated:
            raise RuntimeError("Calibrate first")
        if force_limit is not None:
            self.grip(self._angle_open, force_limit)
        else:
            self.move_to_angle(self._angle_open)

    def close_gripper(self, force_limit: float | None = None):
        if not self._calibrated:
            raise RuntimeError("Calibrate first")
        if force_limit is not None:
            self.grip(self._angle_close, force_limit)
        else:
            self.move_to_angle(self._angle_close)

    def stop(self):
        with self._lock:
            self._mode = GripperMode.POSITION
            self._target_angle = self._pos
            self._traj = None
            self._traj_done = True
            self._tau_cmd_filtered = 0.0
            if self._lugre is not None:
                self._lugre.reset()

    def get_state(self) -> dict:
        with self._lock:
            is_holding = self._state in (GripperState.HOLDING, GripperState.COMPLYING)
            loop_alive = self._thread.is_alive() if self._thread else False
            open_direction = (
                1.0 if self._angle_open > self._angle_close else -1.0
            )
            return dict(
                loop_alive=loop_alive,
                fault_reason=self._fault_reason,
                mode=self._mode.value,
                state=self._state.value,
                angle_rad=self._pos,
                opening_mm=self._rad_to_mm(self._pos),
                opening_pct=self._rad_to_pct(self._pos),
                velocity=self._vel,
                torque=self._tau,
                closing_torque=-open_direction * self._tau,
                target_angle=self._target_angle,
                hold_angle=self._hold_angle if is_holding else None,
                target_torque=(
                    self._target_tau
                    if self._mode == GripperMode.TORQUE
                    else (
                        self._tactile_torque_reference_nm
                        if self._mode == GripperMode.TACTILE_TORQUE
                        else None
                    )
                ),
                force_limit=self._force_limit if self._mode == GripperMode.HYBRID else None,
                tactile_reference_age_ms=(
                    max(0.0, (time.monotonic() - self._tactile_reference_time) * 1000.0)
                    if self._mode == GripperMode.TACTILE
                    and self._tactile_reference_time > 0
                    else (
                        max(
                            0.0,
                            (
                                time.monotonic()
                                - self._tactile_torque_reference_time
                            )
                            * 1000.0,
                        )
                        if self._mode == GripperMode.TACTILE_TORQUE
                        and self._tactile_torque_reference_time > 0
                        else None
                    )
                ),
                traj_done=self._traj_done,
                error=self._err,
                t_mos=self._t_mos,
                t_rotor=self._t_rotor,
                enabled=self._enabled,
                calibrated=self._calibrated,
            )

    # ── Control loop ──

    def _ensure_loop(self):
        with self._lock:
            if self._running:
                return
            self._fault_reason = None
            self._running = True
        self._thread = threading.Thread(target=self._control_loop, daemon=True)
        self._thread.start()

    def _control_loop(self):
        self._last_fb_time = time.monotonic()

        while self._running:
            t_start = time.monotonic()
            fb, received_s = self._feedback_snapshot()

            if (
                fb is not None
                and received_s is not None
                and received_s != self._last_fb_source_time
            ):
                self._last_fb_source_time = received_s
                self._last_fb_time = t_start
                self._pos = fb["q"]
                self._vel = fb["dq"]
                self._tau = fb["tau"]
                self._err = fb["err"]
                self._t_mos = fb["t_mos"]
                self._t_rotor = fb["t_rotor"]
                if self._err == 0 and self._enabled:
                    try:
                        self._dev.enable(self._can_id)
                    except Exception as exc:
                        self._handle_fault(
                            "motor enable communication failed: "
                            f"{type(exc).__name__}: {exc}"
                        )
                        break
                    time.sleep(0.002)
            elif t_start - self._last_fb_time > _FEEDBACK_TIMEOUT_S:
                self._handle_fault(self._feedback_timeout_detail("feedback timeout"))
                break

            if not self._check_safety():
                break

            with self._lock:
                mode = self._mode
                target_angle = self._target_angle
                target_tau = self._target_tau
                force_limit = self._force_limit
                traj = self._traj
                tactile_reference = (
                    self._tactile_reference_angle,
                    self._tactile_reference_velocity,
                    self._tactile_reference_kp,
                    self._tactile_reference_kd,
                    self._tactile_reference_torque_limit_nm,
                    self._tactile_reference_time,
                    self._tactile_reference_timeout_s,
                )
                tactile_torque_reference = (
                    self._tactile_torque_reference_nm,
                    self._tactile_torque_kd,
                    self._tactile_torque_reference_time,
                    self._tactile_torque_reference_timeout_s,
                    self._tactile_torque_reference_velocity,
                )

            try:
                if mode == GripperMode.POSITION:
                    self._step_position(target_angle, traj)
                elif mode == GripperMode.TORQUE:
                    self._step_torque(target_tau)
                elif mode == GripperMode.HYBRID:
                    self._step_hybrid(target_angle, force_limit, traj)
                elif mode == GripperMode.TACTILE:
                    self._step_tactile(*tactile_reference)
                elif mode == GripperMode.TACTILE_TORQUE:
                    self._step_tactile_torque(*tactile_torque_reference)
            except Exception as exc:
                self._handle_fault(
                    "motor command communication failed: "
                    f"{type(exc).__name__}: {exc}"
                )
                break

            elapsed = time.monotonic() - t_start
            sleep_time = _LOOP_PERIOD_S - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

    def _filter_tau(self, tau_raw: float, alpha: float = 0.15) -> float:
        """Exponential moving average on torque command.
        alpha=0.15 at 200Hz ≈ 5Hz cutoff, removes high-freq torque steps."""
        self._tau_cmd_filtered += alpha * (tau_raw - self._tau_cmd_filtered)
        return self._tau_cmd_filtered

    def _send_mit(self, kp: float, kd: float, q: float = 0,
                  dq: float = 0, tau: float = 0):
        self._dev.control_mit(self._can_id, kp=kp, kd=kd, q=q, dq=dq, tau=tau)

    def _friction_ff(self, dq_des: float) -> float:
        """Coulomb friction feedforward with smooth sign transition."""
        if abs(dq_des) < 0.001:
            return 0.0
        return self.tau_friction * math.tanh(dq_des / 0.5)

    def _step_position(self, target: float, traj: MinJerkTrajectory | None):
        self._set_state(GripperState.TRACKING)
        trajectory_active = traj is not None and not self._traj_done
        trajectory_finished_now = False
        if trajectory_active:
            q_des, dq_des, done = traj.sample()
            if done:
                with self._lock:
                    self._traj_done = True
                self._traj_end_time = time.monotonic()
                q_des = target
                dq_des = 0.0
                trajectory_active = False
                trajectory_finished_now = True
            kd = self._kd_motion
        else:
            q_des = target
            dq_des = 0.0
            # Smooth Kd ramp: 0.5 → 2.0 over 300ms after trajectory ends
            t_since_end = time.monotonic() - self._traj_end_time if self._traj_end_time > 0 else 10.0
            ramp = min(1.0, t_since_end / 0.3)
            kd = self._kd_motion + (self.kd_track - self._kd_motion) * ramp

        error = q_des - self._pos
        tau_pd = self.kp_track * error

        # Friction feedforward is only valid while following a moving
        # trajectory.  LuGre's bristle state otherwise retains the last motion
        # direction at zero velocity and can keep pushing against an end stop.
        if self._lugre is not None and trajectory_active and abs(dq_des) > 1e-4:
            f_friction = self._lugre.step(self._vel, _LOOP_PERIOD_S)
            tau_raw = tau_pd + f_friction
        else:
            if self._lugre is not None:
                self._lugre.reset()
            tau_raw = tau_pd

        if trajectory_finished_now:
            self._tau_cmd_filtered = 0.0

        tau_raw = max(-self.tau_safety, min(self.tau_safety, tau_raw))
        tau_cmd = self._filter_tau(tau_raw)
        tau_cmd = self._guard_open_limit(tau_cmd)
        self._send_mit(0, kd, dq=dq_des, tau=tau_cmd)

    def _step_torque(self, target_tau: float):
        self._set_state(GripperState.TRACKING)
        self._send_mit(0, self.kd_torque, tau=self._guard_open_limit(target_tau))

    def _step_hybrid(self, target_angle: float, force_limit: float,
                     traj: MinJerkTrajectory | None):
        """Force-limited position control.

        Pushes toward target with at most ±force_limit torque.
        Stops when blocked, resumes when released.
        """
        self._set_state(GripperState.TRACKING)
        error = target_angle - self._pos
        tau = self.kp_track * error
        tau = max(-force_limit, min(force_limit, tau))
        self._send_mit(0, self.kd_track, tau=self._guard_open_limit(tau))

    def _step_tactile(
        self,
        reference_angle: float,
        reference_velocity: float,
        kp: float,
        kd: float,
        torque_limit_nm: float | None,
        reference_time: float,
        timeout_s: float,
    ):
        """Track one continuously refreshed compliant q+dq reference."""
        age_s = time.monotonic() - reference_time
        if reference_time <= 0 or age_s > timeout_s:
            self._set_state(GripperState.HOLDING)
            self._send_mit(0, max(kd, self.kd_track), q=self._pos, dq=0.0, tau=0.0)
            return
        self._set_state(GripperState.TRACKING)
        reference_angle = self._clamp_angle(reference_angle)
        # A position reference at the open limit is safe only when its
        # velocity is not pointing farther outward.
        safe_open = self._safe_open_angle()
        travel_sign = 1.0 if self._angle_open > self._angle_close else -1.0
        if (self._pos - safe_open) * travel_sign >= -1e-6:
            reference_velocity = min(0.0, reference_velocity * travel_sign) * travel_sign
        if torque_limit_nm is None:
            self._send_mit(kp, kd, q=reference_angle, dq=reference_velocity, tau=0.0)
            return
        # A position-mode MIT command does not expose the motor's total
        # Kp/Kd effort to the host.  R0 probing forms the same compliant PD
        # law here so its complete command, including damping, can be clipped
        # to the verified contact torque cap.
        torque = (
            kp * (reference_angle - self._pos)
            + kd * (reference_velocity - self._vel)
        )
        torque = max(-torque_limit_nm, min(torque_limit_nm, torque))
        torque = self._guard_calibrated_limits(torque)
        self._send_mit(0, 0, dq=0.0, tau=torque)

    def _step_tactile_torque(
        self,
        motor_torque_nm: float,
        kd: float,
        reference_time: float,
        timeout_s: float,
        motor_velocity_rad_s: float = 0.0,
    ):
        """Execute a watchdog-protected direct tactile torque command."""
        age_s = time.monotonic() - reference_time
        if reference_time <= 0 or age_s > timeout_s:
            self._set_state(GripperState.HOLDING)
            self._send_mit(0, kd, dq=0.0, tau=0.0)
            return
        self._set_state(GripperState.TRACKING)
        torque = self._guard_calibrated_limits(motor_torque_nm)
        motor_velocity_rad_s = self._guard_calibrated_velocity(
            motor_velocity_rad_s
        )
        self._send_mit(0, kd, dq=motor_velocity_rad_s, tau=torque)

    # ── Safety ──

    def _check_safety(self) -> bool:
        if self._t_mos > _TEMP_MOS_MAX:
            self._handle_fault(f"MOS overtemp: {self._t_mos}°C")
            return False
        if self._t_rotor > _TEMP_ROTOR_MAX:
            self._handle_fault(f"rotor overtemp: {self._t_rotor}°C")
            return False
        if self._err not in (0, 1):
            self._handle_fault(f"motor error code: {self._err}")
            return False
        return True

    def _handle_fault(self, reason: str):
        print(f"[Gripper FAULT] {reason} — disabling motor", flush=True)
        self._fault_reason = reason
        self._running = False
        try:
            self._dev.control_mit(
                self._can_id, kp=0, kd=self.kd_track, q=0, dq=0, tau=0)
        except Exception:
            pass
        time.sleep(0.02)
        try:
            self._dev.disable(self._can_id)
        except Exception:
            pass
        self._enabled = False
        self._set_state(GripperState.IDLE)

    def _feedback_snapshot(self):
        """Read feedback with freshness metadata when the backend supports it."""
        snapshot = getattr(self._dev, "get_feedback_snapshot", None)
        if callable(snapshot):
            return snapshot(self._mst_id)
        fb = self._dev.get_feedback(self._mst_id)
        # Legacy/fake backends do not expose receive timestamps. Preserve their
        # historical behavior while real DmDevice instances enforce freshness.
        return fb, time.monotonic() if fb is not None else None

    def _feedback_timeout_detail(self, prefix: str) -> str:
        return (
            f"{prefix} on MST_ID 0x{self._mst_id:X}: no fresh motor feedback; "
            "check motor 24 V power, CAN H/L/GND and termination, 1M/5M CAN-FD "
            "settings, the configured MST_ID, and exclusive USB-adapter ownership"
        )

    # ── Helpers ──

    def _set_state(self, new: GripperState):
        old = self._state
        if old != new:
            self._state = new
            if self._on_state_change:
                try:
                    self._on_state_change(old, new)
                except Exception:
                    pass

    def _clamp_angle(self, angle: float) -> float:
        if not self._calibrated:
            return angle
        safe_open = self._safe_open_angle()
        lo = min(self._angle_close, safe_open)
        hi = max(self._angle_close, safe_open)
        return max(lo, min(hi, angle))

    def _safe_open_angle(self) -> float:
        """Return the operational open limit inside the calibrated hard stop."""
        if not self._calibrated:
            return self._angle_open
        travel = self._angle_open - self._angle_close
        if abs(travel) <= 1e-9:
            return self._angle_open
        margin = min(_OPEN_LIMIT_MARGIN_RAD, abs(travel) * 0.05)
        return self._angle_open - math.copysign(margin, travel)

    def _guard_open_limit(self, torque: float) -> float:
        """Suppress torque that would drive farther outward at the safe limit."""
        if not self._calibrated:
            return torque
        open_direction = 1.0 if self._angle_open > self._angle_close else -1.0
        at_open_limit = open_direction * (self._pos - self._safe_open_angle()) >= 0.0
        drives_outward = open_direction * torque > 0.0
        if at_open_limit and drives_outward:
            self._tau_cmd_filtered = 0.0
            return 0.0
        return torque

    def _guard_calibrated_limits(self, torque: float) -> float:
        """Block tactile torque that points beyond either calibrated stop."""
        torque = self._guard_open_limit(torque)
        if not self._calibrated:
            return torque
        open_direction = 1.0 if self._angle_open > self._angle_close else -1.0
        close_direction = -open_direction
        at_close_limit = open_direction * (self._pos - self._angle_close) <= 0.0
        drives_closed = close_direction * torque > 0.0
        if at_close_limit and drives_closed:
            return 0.0
        return torque

    def _guard_calibrated_velocity(self, velocity: float) -> float:
        """Block a velocity reference that points beyond a calibrated stop."""
        if not self._calibrated:
            return velocity
        open_direction = 1.0 if self._angle_open > self._angle_close else -1.0
        at_open_limit = open_direction * (self._pos - self._safe_open_angle()) >= 0.0
        at_close_limit = open_direction * (self._pos - self._angle_close) <= 0.0
        if at_open_limit and open_direction * velocity > 0.0:
            return 0.0
        if at_close_limit and open_direction * velocity < 0.0:
            return 0.0
        return velocity

    def _compute_duration(self, target: float) -> float:
        """Scale move duration by distance, capping peak velocity."""
        dist = abs(target - self._pos)
        if dist < 0.01:
            return 0.1
        if not self._calibrated:
            return self.move_duration
        total_travel = abs(self._angle_open - self._angle_close)
        if total_travel < 0.01:
            return self.move_duration
        # Proportional scaling
        dur_proportional = self.move_duration * dist / total_travel
        # Min-jerk peak velocity = dist * 1.875 / duration
        # Cap peak velocity at 14 rad/s — prevents settling oscillation on short moves
        dur_vel_limit = dist * 1.875 / 14.0
        return max(dur_proportional, dur_vel_limit, 0.15)
