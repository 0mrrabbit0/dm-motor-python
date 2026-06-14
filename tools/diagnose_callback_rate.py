"""
Diagnose dmcan SDK callback delivery rate.

Hooks into DmDevice._on_rx to record timestamps of every received frame,
then analyzes timing: mean/min/max interval, effective Hz, burst detection,
and stale-read ratio vs a simulated 200Hz polling loop.

Usage:
    python tools/diagnose_callback_rate.py [duration_seconds]
"""
import csv
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
from dm_motor import DmDevice

ADAPTER_SN = "14AA044B241402B10DDBDAFE448040BB"
CAN_ID = 0x01
MST_ID = 0x11
OUT_DIR = os.path.join(os.path.dirname(__file__), "..", "diag_data")


def main():
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0

    dev = DmDevice()
    rx_times = []
    rx_ids = []

    original_on_rx = dev._on_rx

    def instrumented_on_rx(device, frame):
        rx_times.append(time.monotonic())
        rx_ids.append(frame.head.can_id)
        original_on_rx(device, frame)

    try:
        print(f"[DIAG] Opening CAN-FD adapter ...")
        dev.open(nom_baud_hz=1_000_000, dat_baud_hz=5_000_000, sn=ADAPTER_SN)

        # Replace callback with instrumented version
        dev._dev.hook_recv_callback(instrumented_on_rx)

        print(f"[DIAG] Enabling motor ...")
        for _ in range(5):
            dev.enable(CAN_ID)
            time.sleep(0.005)
        time.sleep(0.3)

        # Warm up
        for _ in range(50):
            dev.control_mit(CAN_ID, kp=0, kd=1.0, q=0, dq=0, tau=0)
            time.sleep(0.005)

        fb = dev.get_feedback(MST_ID)
        hold_pos = fb["q"] if fb else 0
        print(f"[DIAG] Hold position: {hold_pos:.4f} rad")

        # --- Phase 1: passive listen (no commands, just count incoming frames) ---
        print(f"\n[PHASE 1] Passive listen ({duration:.0f}s, no commands) ...")
        rx_times.clear()
        rx_ids.clear()
        time.sleep(duration)
        passive_times = list(rx_times)
        passive_ids = list(rx_ids)

        # --- Phase 2: active control loop at 200Hz ---
        print(f"[PHASE 2] Active MIT control at 200Hz ({duration:.0f}s) ...")
        rx_times.clear()
        rx_ids.clear()

        poll_log = []
        period = 1.0 / 200
        t0 = time.monotonic()
        last_fb_q = None

        while time.monotonic() - t0 < duration:
            t = time.monotonic() - t0
            dev.control_mit(CAN_ID, kp=5, kd=2, q=hold_pos, dq=0, tau=0)
            fb = dev.get_feedback(MST_ID)
            if fb:
                is_stale = (fb["q"] == last_fb_q) if last_fb_q is not None else False
                poll_log.append({
                    "t": round(t, 5),
                    "q": fb["q"],
                    "stale": is_stale,
                })
                last_fb_q = fb["q"]
            time.sleep(period)

        active_times = list(rx_times)
        active_ids = list(rx_ids)

        # Disable
        for _ in range(50):
            dev.control_mit(CAN_ID, kp=0, kd=2, q=0, dq=0, tau=0)
            time.sleep(0.005)
        for _ in range(5):
            dev.disable(CAN_ID)
            time.sleep(0.005)

    except Exception as e:
        print(f"[ERROR] {e}", file=sys.stderr)
        import traceback; traceback.print_exc()
        return
    finally:
        try:
            for _ in range(5):
                dev.disable(CAN_ID)
                time.sleep(0.005)
        except Exception:
            pass
        dev.close()

    # --- Analysis ---
    print("\n" + "=" * 70)
    print("  CALLBACK RATE DIAGNOSTIC REPORT")
    print("=" * 70)

    for label, times, ids in [("PASSIVE", passive_times, passive_ids),
                               ("ACTIVE 200Hz", active_times, active_ids)]:
        print(f"\n  [{label}]")
        mst_times = [t for t, cid in zip(times, ids) if cid == MST_ID]
        print(f"    Total frames: {len(times)}  (MST_ID 0x{MST_ID:02X}: {len(mst_times)})")

        if len(mst_times) < 2:
            print("    Insufficient MST frames for analysis")
            continue

        dts = [mst_times[i] - mst_times[i - 1] for i in range(1, len(mst_times))]
        mean_ms = sum(dts) / len(dts) * 1000
        min_ms = min(dts) * 1000
        max_ms = max(dts) * 1000
        freq = 1000.0 / mean_ms if mean_ms > 0 else 0

        print(f"    Duration: {mst_times[-1] - mst_times[0]:.2f}s")
        print(f"    Callback rate: {freq:.1f} Hz (mean interval {mean_ms:.2f} ms)")
        print(f"    Interval range: {min_ms:.2f} .. {max_ms:.2f} ms")

        # Percentiles
        dts_sorted = sorted(dts)
        n = len(dts_sorted)
        p50 = dts_sorted[n // 2] * 1000
        p95 = dts_sorted[int(n * 0.95)] * 1000
        p99 = dts_sorted[int(n * 0.99)] * 1000
        print(f"    Percentiles: p50={p50:.2f}ms  p95={p95:.2f}ms  p99={p99:.2f}ms")

        # Burst detection: frames arriving < 0.1ms apart
        burst_count = sum(1 for d in dts if d < 0.0001)
        burst_pct = burst_count / len(dts) * 100
        if burst_pct > 5:
            print(f"    !! BURST DETECTED: {burst_count}/{len(dts)} intervals < 0.1ms "
                  f"({burst_pct:.1f}%) — frames arriving in batches")
        else:
            print(f"    Burst check: OK ({burst_count}/{len(dts)} < 0.1ms)")

        # Gap detection: intervals > 10ms
        gap_count = sum(1 for d in dts if d > 0.010)
        gap_pct = gap_count / len(dts) * 100
        if gap_count > 0:
            gap_max = max(d for d in dts if d > 0.010) * 1000
            print(f"    !! GAPS: {gap_count} intervals > 10ms "
                  f"(max {gap_max:.1f}ms) — callback delivery stalls")

        # Jitter
        jitter = (sum((d - mean_ms / 1000) ** 2 for d in dts) / len(dts)) ** 0.5 * 1000
        print(f"    Jitter (std): {jitter:.2f} ms")

    # Stale read analysis
    if poll_log:
        stale_count = sum(1 for p in poll_log if p["stale"])
        total = len(poll_log)
        stale_pct = stale_count / total * 100
        print(f"\n  [STALE READ ANALYSIS] (200Hz polling loop)")
        print(f"    Total polls: {total}")
        print(f"    Stale reads: {stale_count} ({stale_pct:.1f}%)")
        if stale_pct > 20:
            effective_hz = (total - stale_count) / duration
            print(f"    !! HIGH STALE RATE — effective unique feedback: {effective_hz:.0f} Hz")
            print(f"    >> This directly causes staircase artifacts in plotted curves")
        else:
            print(f"    OK — feedback updates are keeping up with polling rate")

        # Consecutive stale streaks
        max_streak = 0
        streak = 0
        for p in poll_log:
            if p["stale"]:
                streak += 1
                max_streak = max(max_streak, streak)
            else:
                streak = 0
        if max_streak > 1:
            print(f"    Max consecutive stale reads: {max_streak} "
                  f"(→ {max_streak * 5:.0f}ms flat segment in curve)")

    # Diagnosis
    print(f"\n{'=' * 70}")
    print("  DIAGNOSIS")
    print("=" * 70)

    if poll_log:
        stale_pct = sum(1 for p in poll_log if p["stale"]) / len(poll_log) * 100

    if len(active_times) < 2:
        print("  Insufficient data for diagnosis.")
    elif stale_pct > 40:
        print("  ROOT CAUSE: Callback delivery rate far below 200Hz polling rate.")
        print("  The dmcan SDK hook_recv_callback is delivering frames in batches")
        print("  or at a lower frequency than the old usb_class setFrameCallback.")
        print("")
        print("  RECOMMENDED FIX:")
        print("    1. Add EMA/Kalman filter on feedback (see research report 5.3/5.4)")
        print("    2. Or switch to synchronous send-then-read (see report 5.5)")
        print("    3. Or add time.sleep(0.5) after hook_recv_callback in open()")
    elif stale_pct > 10:
        print("  LIKELY CAUSE: Moderate feedback staleness — callback rate is close")
        print("  to but below the 200Hz polling rate. Occasional stale reads produce")
        print("  subtle staircase steps.")
        print("")
        print("  RECOMMENDED FIX:")
        print("    1. Add timestamp to feedback, skip stale reads in collector")
        print("    2. Light EMA filter (alpha=0.5) to smooth transitions")
    else:
        print("  Callback rate appears sufficient. Staircase may be caused by:")
        print("    - CAN-FD mode mismatch (try canfd=False in dev.open())")
        print("    - Quantization at 16-bit position resolution")
        print("    - Different CAN bus timing under new SDK")

    print("=" * 70)

    # Save raw data
    os.makedirs(OUT_DIR, exist_ok=True)

    csv_path = os.path.join(OUT_DIR, "callback_rate.csv")
    if poll_log:
        with open(csv_path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=["t", "q", "stale"])
            w.writeheader()
            w.writerows(poll_log)
        print(f"\nPoll log saved to {csv_path}")

    ts_path = os.path.join(OUT_DIR, "rx_timestamps.csv")
    if active_times:
        with open(ts_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["monotonic", "can_id"])
            for t, cid in zip(active_times, active_ids):
                w.writerow([f"{t:.6f}", f"0x{cid:02X}"])
        print(f"RX timestamps saved to {ts_path}")

    print("[DONE]")


if __name__ == "__main__":
    main()
