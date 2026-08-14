"""Hardware- and transport-independent diagnostics used by the tactile studio."""

from __future__ import annotations

from collections.abc import Sequence


def summarize_opening_speed(
    samples: Sequence[tuple[float, float, float]],
    angle_travel_rad: float,
    stroke_mm: float | None,
) -> dict[str, float | int]:
    """Summarize timestamp/opening/velocity samples from one opening stroke."""
    if len(samples) < 3 or abs(angle_travel_rad) <= 1e-9:
        raise RuntimeError("insufficient speed measurement data")
    positive = [
        velocity / angle_travel_rad * 100.0
        for _, opening, velocity in samples
        if velocity / angle_travel_rad > 0 and 2.0 <= opening <= 98.0
    ]
    if not positive:
        raise RuntimeError("no positive opening velocity was measured")
    start = samples[0][1]
    end = max(item[1] for item in samples)
    span = end - start
    if span < 50.0:
        raise RuntimeError(f"measured opening travel is only {span:.1f}%")
    lower, upper = start + span * 0.05, start + span * 0.95

    def crossing(threshold: float) -> float:
        previous = samples[0]
        for current in samples[1:]:
            if previous[1] <= threshold <= current[1]:
                delta = current[1] - previous[1]
                return current[0] if delta <= 1e-9 else previous[0] + (
                    (threshold - previous[1]) / delta * (current[0] - previous[0])
                )
            previous = current
        raise RuntimeError(f"opening feedback did not cross {threshold:.1f}%")

    central_elapsed = crossing(upper) - crossing(lower)
    elapsed = samples[-1][0] - samples[0][0]
    if elapsed <= 0 or central_elapsed <= 0:
        raise RuntimeError("invalid speed measurement timestamps")
    ordered = sorted(positive)
    p95_position = (len(ordered) - 1) * 0.95
    p95_low = int(p95_position)
    p95 = ordered[p95_low] + (p95_position - p95_low) * (
        ordered[min(p95_low + 1, len(ordered) - 1)] - ordered[p95_low]
    )
    result: dict[str, float | int] = {
        "elapsed_s": elapsed,
        "measured_travel_pct": span,
        "average_opening_speed_pct_s": span / elapsed,
        "central_average_opening_speed_pct_s": (upper - lower) / central_elapsed,
        "p95_opening_speed_pct_s": p95,
        "peak_opening_speed_pct_s": max(positive),
        "peak_motor_speed_rad_s": max(positive) * abs(angle_travel_rad) / 100.0,
        "sample_count": len(samples),
    }
    if stroke_mm is not None:
        for key in (
            "average_opening_speed",
            "central_average_opening_speed",
            "p95_opening_speed",
            "peak_opening_speed",
        ):
            result[f"{key}_mm_s"] = float(result[f"{key}_pct_s"]) * stroke_mm / 100.0
    return result


__all__ = ["summarize_opening_speed"]
