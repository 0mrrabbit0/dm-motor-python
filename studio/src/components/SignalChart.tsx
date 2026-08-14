import { useId, useMemo } from "react";
import type { HistoryPoint } from "../types";

const COLORS = ["#606c38", "#d87955", "#a06a42", "#8b9d83", "#635147", "#a5a986"];
const MAX_RENDERED_POINTS = 160;

export function SignalChart({
  points,
  indices = [0, 1, 2],
  labels = ["Fx", "Fy", "Fz"],
  height = 160,
}: {
  points: HistoryPoint[];
  indices?: number[];
  labels?: string[];
  height?: number;
}) {
  const gradientId = useId().replaceAll(":", "");
  const paths = useMemo(() => {
    if (points.length < 2) return [];
    const renderedPoints =
      points.length <= MAX_RENDERED_POINTS
        ? points
        : Array.from({ length: MAX_RENDERED_POINTS }, (_, index) =>
            points[Math.round((index / (MAX_RENDERED_POINTS - 1)) * (points.length - 1))],
          );
    const all = renderedPoints.flatMap((point) => indices.map((index) => point.values[index] || 0));
    const low = Math.min(...all);
    const high = Math.max(...all);
    const span = Math.max(high - low, 0.01);
    return indices.map((index) =>
      renderedPoints
        .map((point, pointIndex) => {
          const x = (pointIndex / (renderedPoints.length - 1)) * 100;
          const y = 92 - (((point.values[index] || 0) - low) / span) * 78;
          return `${pointIndex === 0 ? "M" : "L"}${x.toFixed(2)},${y.toFixed(2)}`;
        })
        .join(" "),
    );
  }, [indices, points]);

  return (
    <div className="signal-chart" style={{ height }}>
      <div className="signal-chart__legend">
        {labels.map((label, index) => (
          <span key={label}>
            <i style={{ background: COLORS[index] }} />
            {label}
          </span>
        ))}
      </div>
      <svg viewBox="0 0 100 100" preserveAspectRatio="none" aria-label="最近十二秒实时曲线">
        <defs>
          <linearGradient id={gradientId} x1="0" x2="0" y1="0" y2="1">
            <stop offset="0" stopColor="#606c38" stopOpacity="0.18" />
            <stop offset="1" stopColor="#606c38" stopOpacity="0" />
          </linearGradient>
        </defs>
        {[18, 42, 66, 90].map((y) => (
          <line key={y} x1="0" x2="100" y1={y} y2={y} className="chart-grid" />
        ))}
        {paths[0] && <path d={`${paths[0]} L100,96 L0,96 Z`} fill={`url(#${gradientId})`} />}
        {paths.map((path, index) => (
          <path
            key={indices[index]}
            d={path}
            fill="none"
            stroke={COLORS[index]}
            strokeWidth={index === 0 ? 1.45 : 1.1}
            vectorEffect="non-scaling-stroke"
          />
        ))}
      </svg>
      {points.length < 2 && <span className="signal-chart__empty">等待连续数据</span>}
      <div className="signal-chart__axis">
        <span>−12s</span>
        <span>现在</span>
      </div>
    </div>
  );
}
