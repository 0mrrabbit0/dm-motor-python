"""
Interactive CLI demo for the DM4310 force-position hybrid gripper.

Motor → central pinion → opposed racks → parallel jaws.
First run requires calibration to map motor angles to jaw opening.
"""
import os
import select
import sys
import time

# When this repository example is run directly, prefer the matching source
# tree over an older dm_motor package installed in the active interpreter.
_PROJECT_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
_SOURCE_ROOT = os.path.join(_PROJECT_ROOT, "src")
if _SOURCE_ROOT not in sys.path:
    sys.path.insert(0, _SOURCE_ROOT)

from dm_motor import DmDevice, GripperController, GripperMode, GripperState

CAN_ID = 0x01
MST_ID = 0x11
ADAPTER_SN = "14AA044B241402B10DDBDAFE448040BB"

CALIB_PATH = os.path.join(os.path.dirname(__file__), "..", "gripper_calibration.json")


def _percentile(values, percentile):
    """Linearly interpolated percentile without adding a runtime dependency."""
    ordered = sorted(values)
    if not ordered:
        raise ValueError("cannot calculate a percentile from no samples")
    position = (len(ordered) - 1) * percentile / 100.0
    lower = int(position)
    upper = min(lower + 1, len(ordered) - 1)
    fraction = position - lower
    return ordered[lower] + fraction * (ordered[upper] - ordered[lower])


def _summarize_opening_speed(samples, angle_travel_rad, stroke_mm=None):
    """Summarize timestamp/opening/velocity samples from one opening stroke."""
    if len(samples) < 3:
        raise RuntimeError("not enough motor feedback samples to measure speed")
    if abs(angle_travel_rad) <= 1e-9:
        raise RuntimeError("calibrated angular travel is zero")

    opening_velocities_pct_s = [
        velocity_rad_s / angle_travel_rad * 100.0
        for _, opening_pct, velocity_rad_s in samples
        if velocity_rad_s / angle_travel_rad > 0 and 2.0 <= opening_pct <= 98.0
    ]
    if not opening_velocities_pct_s:
        raise RuntimeError("no positive opening velocity was measured")

    start_pct = samples[0][1]
    end_pct = max(sample[1] for sample in samples)
    span_pct = end_pct - start_pct
    if span_pct < 50.0:
        raise RuntimeError(
            f"measured opening travel is only {span_pct:.1f}%; "
            "check calibration and motor motion"
        )

    # Average over the central 90% of the measured stroke. This excludes the
    # endpoint settling windows while retaining acceleration and deceleration.
    lower_pct = start_pct + 0.05 * span_pct
    upper_pct = start_pct + 0.95 * span_pct

    def crossing_time(threshold_pct):
        previous = samples[0]
        for current in samples[1:]:
            if previous[1] <= threshold_pct <= current[1]:
                delta_pct = current[1] - previous[1]
                if delta_pct <= 1e-9:
                    return current[0]
                fraction = (threshold_pct - previous[1]) / delta_pct
                return previous[0] + fraction * (current[0] - previous[0])
            previous = current
        raise RuntimeError(
            f"opening feedback never crossed {threshold_pct:.1f}%"
        )

    lower_time = crossing_time(lower_pct)
    upper_time = crossing_time(upper_pct)
    central_elapsed_s = upper_time - lower_time
    if central_elapsed_s <= 0:
        raise RuntimeError("invalid timestamps while measuring opening speed")

    peak_pct_s = max(opening_velocities_pct_s)
    p95_pct_s = _percentile(opening_velocities_pct_s, 95.0)
    central_average_pct_s = (upper_pct - lower_pct) / central_elapsed_s
    elapsed_s = samples[-1][0] - samples[0][0]
    if elapsed_s <= 0:
        raise RuntimeError("invalid elapsed time while measuring opening speed")
    full_stroke_average_pct_s = span_pct / elapsed_s
    result = {
        "start_opening_pct": start_pct,
        "end_opening_pct": end_pct,
        "measured_travel_pct": span_pct,
        "elapsed_s": elapsed_s,
        "average_opening_speed_pct_s": full_stroke_average_pct_s,
        "central_average_opening_speed_pct_s": central_average_pct_s,
        "p95_opening_speed_pct_s": p95_pct_s,
        "peak_opening_speed_pct_s": peak_pct_s,
        "peak_motor_speed_rad_s": peak_pct_s * abs(angle_travel_rad) / 100.0,
        "sample_count": len(samples),
    }
    if stroke_mm is not None:
        result["average_opening_speed_mm_s"] = (
            full_stroke_average_pct_s * stroke_mm / 100.0
        )
        result["central_average_opening_speed_mm_s"] = (
            central_average_pct_s * stroke_mm / 100.0
        )
        result["p95_opening_speed_mm_s"] = p95_pct_s * stroke_mm / 100.0
        result["peak_opening_speed_mm_s"] = peak_pct_s * stroke_mm / 100.0
    return result


def _wait_for_position(ctrl, target_pct, timeout_s=5.0):
    """Wait for a pure-position command and reject motor/control faults."""
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        state = ctrl.get_state()
        if state["error"] not in (0, 1):
            raise RuntimeError(f"motor error {state['error']} while positioning")
        if not state["loop_alive"]:
            raise RuntimeError("motor control loop stopped while positioning")
        if (
            state["traj_done"]
            and abs(state["velocity"]) < 0.1
            and abs(state["opening_pct"] - target_pct) <= 1.0
        ):
            return state
        time.sleep(0.01)
    raise RuntimeError(f"timed out moving to {target_pct:.1f}%")


def measure_max_opening_speed(ctrl):
    """Move empty jaws from closed to operational full-open and measure speed."""
    if not ctrl._calibrated:
        raise RuntimeError("gripper calibration is required")
    angle_travel = ctrl._angle_open - ctrl._angle_close

    print("\n=== Maximum Opening Speed Measurement ===")
    print("  Remove every object from between the jaws.")
    answer = input(
        "  The gripper will close to 0%, then open at maximum position speed. "
        "Type RUN to continue: "
    ).strip()
    if answer != "RUN":
        print("  measurement cancelled")
        return None

    print("  [1/2] Moving to 0%...")
    ctrl.move_to_pct(0.0, duration=ctrl.move_duration)
    _wait_for_position(ctrl, 0.0, timeout_s=max(5.0, 4.0 * ctrl.move_duration))
    time.sleep(0.2)

    print("  [2/2] Opening at maximum configured position speed...")
    samples = []
    start_s = time.monotonic()
    ctrl.move_to_pct(100.0, duration=ctrl.move_duration)
    deadline = start_s + max(5.0, 4.0 * ctrl.move_duration)
    while True:
        now_s = time.monotonic()
        state = ctrl.get_state()
        if state["error"] not in (0, 1):
            ctrl.stop()
            raise RuntimeError(f"motor error {state['error']} during speed measurement")
        if not state["loop_alive"]:
            raise RuntimeError("motor control loop stopped during speed measurement")
        samples.append((now_s - start_s, state["opening_pct"], state["velocity"]))
        if (
            state["traj_done"]
            and abs(state["velocity"]) < 0.1
            and state["opening_pct"] >= 95.0
        ):
            break
        if now_s >= deadline:
            ctrl.stop()
            raise RuntimeError("maximum-speed opening measurement timed out")
        time.sleep(0.005)

    result = _summarize_opening_speed(samples, angle_travel, ctrl._stroke_mm)
    print(
        f"  Travel: {result['start_opening_pct']:.2f}% -> "
        f"{result['end_opening_pct']:.2f}% in {result['elapsed_s']:.3f}s"
    )
    print(
        f"  Opening speed: full-average={result['average_opening_speed_pct_s']:.1f}%/s  "
        f"central-average={result['central_average_opening_speed_pct_s']:.1f}%/s\n"
        f"                 "
        f"P95={result['p95_opening_speed_pct_s']:.1f}%/s  "
        f"peak={result['peak_opening_speed_pct_s']:.1f}%/s"
    )
    print(f"  Peak motor speed: {result['peak_motor_speed_rad_s']:.3f} rad/s")
    if ctrl._stroke_mm is not None:
        print(
            f"  Jaw speed: full-average={result['average_opening_speed_mm_s']:.1f}mm/s  "
            f"central-average={result['central_average_opening_speed_mm_s']:.1f}mm/s\n"
            f"             "
            f"P95={result['p95_opening_speed_mm_s']:.1f}mm/s  "
            f"peak={result['peak_opening_speed_mm_s']:.1f}mm/s"
        )
    print(
        "  Note: this is the empty-jaw opening speed. It is not the safe "
        "tactile closing speed with an object."
    )
    return result


def print_state(ctrl: GripperController):
    s = ctrl.get_state()
    pct_str = f"{s['opening_pct']:5.1f}%" if s['opening_pct'] is not None else "  N/A"
    mm_str = f"{s['opening_mm']:5.1f}mm" if s['opening_mm'] is not None else "  N/A"
    print(f"  {s['state']:10s}  angle={s['angle_rad']:+7.3f} rad  "
          f"open={pct_str} {mm_str}  "
          f"tau={s['torque']:+5.2f} Nm  err={s['error']}  "
          f"loop={'OK' if s['loop_alive'] else 'DEAD'}")


def read_menu_choice(ctrl: GripperController) -> str:
    """Wait for terminal input while still reacting to control-loop faults."""
    print(">>> ", end="", flush=True)
    while True:
        readable, _, _ = select.select([sys.stdin], [], [], 0.1)
        if readable:
            line = sys.stdin.readline()
            if not line:
                raise EOFError
            return line.strip()
        state = ctrl.get_state()
        fault_reason = state.get("fault_reason")
        if fault_reason:
            raise RuntimeError(fault_reason)


def on_state_change(old: GripperState, new: GripperState):
    print(f"  [state] {old.value} -> {new.value}")


def main():
    dev = DmDevice()
    ctrl = None

    try:
        print("[INIT] Opening CAN-FD 1M/5M ...")
        dev.open(nom_baud_hz=1_000_000, dat_baud_hz=5_000_000, sn=ADAPTER_SN)

        # Quick motor check — reset CAN if in error state
        for _ in range(5):
            dev.enable(CAN_ID)
            time.sleep(0.005)
        time.sleep(0.2)
        for _ in range(20):
            dev.control_mit(CAN_ID, kp=0, kd=1.0, q=0, dq=0, tau=0)
            time.sleep(0.005)
        fb = dev.get_feedback(MST_ID)
        if not fb or fb["err"] not in (0, 1):
            print("[RECOVER] Motor error, resetting CAN bus...")
            dev.reset()
        for _ in range(3):
            dev.disable(CAN_ID)
            time.sleep(0.005)
        time.sleep(0.1)

        ctrl = GripperController(
            dev, CAN_ID, MST_ID,
            on_state_change=on_state_change,
        )

        # Load calibration (zero point persisted in motor flash via save_params)
        if os.path.exists(CALIB_PATH):
            ctrl.load_calibration(CALIB_PATH)
        else:
            print("\n[CALIB] First-time setup. Running full calibration...")
            ctrl.calibrate_auto()
            ctrl.save_calibration(CALIB_PATH)

        # Load LuGre friction model if available
        ctrl.load_friction()

        print("[INIT] Enabling motor ...")
        ctrl.enable()
        time.sleep(0.1)

        print()
        print("=== DM4310 Gripper Demo ===")
        print()

        while True:
            print("[1] Move to angle (rad)")
            print("[2] Move to opening (%%)")
            if ctrl._stroke_mm:
                print("[3] Move to opening (mm)")
            print("[4] Torque mode")
            print("[5] Hybrid: close with force limit")
            print("[6] Open gripper")
            print("[7] Close gripper")
            print("[8] Monitor state")
            print("[9] Re-calibrate")
            print("[10] Measure maximum opening speed (empty jaws)")
            print("[0] Exit")
            print()

            try:
                choice = read_menu_choice(ctrl)
            except (EOFError, KeyboardInterrupt):
                break

            if choice == "1":
                try:
                    angle = float(input("  angle (rad): "))
                except ValueError:
                    print("  invalid"); continue
                ctrl.move_to_angle(angle)
                print(f"  -> moving to {angle:.3f} rad")

            elif choice == "2":
                try:
                    pct = float(input("  opening %% (0=closed, 100=open): "))
                except ValueError:
                    print("  invalid"); continue
                ctrl.move_to_pct(pct)
                print(f"  -> moving to {pct:.0f}%%")

            elif choice == "3" and ctrl._stroke_mm:
                try:
                    mm = float(input("  opening (mm): "))
                except ValueError:
                    print("  invalid"); continue
                ctrl.move_to_mm(mm)
                print(f"  -> moving to {mm:.1f} mm")

            elif choice == "4":
                try:
                    tau = float(input("  torque (Nm): "))
                except ValueError:
                    print("  invalid"); continue
                ctrl.set_torque(tau)
                print(f"  -> torque mode: {tau:.2f} Nm")

            elif choice == "5":
                try:
                    pct = float(input("  target opening %% (0=closed): "))
                    force = float(input("  force limit (Nm): "))
                except ValueError:
                    print("  invalid"); continue
                ctrl.grip_pct(pct, force)
                print(f"  -> hybrid: {pct:.0f}%%, limit={force:.2f} Nm")

            elif choice == "6":
                use_force = input("  force limit? (Enter=none, or Nm value): ").strip()
                if use_force:
                    try:
                        ctrl.open_gripper(force_limit=float(use_force))
                    except ValueError:
                        print("  invalid"); continue
                else:
                    ctrl.open_gripper()
                print("  -> opening")

            elif choice == "7":
                use_force = input("  force limit? (Enter=none, or Nm value): ").strip()
                if use_force:
                    try:
                        ctrl.close_gripper(force_limit=float(use_force))
                    except ValueError:
                        print("  invalid"); continue
                else:
                    ctrl.close_gripper()
                print("  -> closing")

            elif choice == "8":
                try:
                    dur = float(input("  duration (s, default 3): ").strip() or "3")
                except ValueError:
                    dur = 3.0
                t0 = time.monotonic()
                while time.monotonic() - t0 < dur:
                    print_state(ctrl)
                    time.sleep(0.1)

            elif choice == "9":
                ctrl.disable()
                ctrl.calibrate_auto()
                ctrl.save_calibration(CALIB_PATH)
                ctrl.enable()

            elif choice == "10":
                measure_max_opening_speed(ctrl)

            elif choice == "0":
                break
            else:
                print("  unknown option")
            print()

    except Exception as e:
        print(f"[ERROR] {e}", file=sys.stderr)
        raise
    finally:
        print("[SHUTDOWN] Disabling ...")
        if ctrl is not None:
            try:
                ctrl.disable()
            except Exception:
                pass
        dev.close()
        print("[SHUTDOWN] Done.")


if __name__ == "__main__":
    main()
