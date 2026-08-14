import { motion } from "motion/react";

export function GripperVisual({ opening = 52, torque = 0 }: { opening?: number | null; torque?: number | null }) {
  const normalized = Math.max(0, Math.min(100, opening ?? 52));
  const travel = 32 + normalized * 0.62;
  return (
    <div className="gripper-visual" aria-label={`夹爪开度 ${normalized.toFixed(1)}%`}>
      <div className="gripper-visual__halo" />
      <motion.div
        className="jaw jaw--left"
        animate={{ x: -travel }}
        transition={{ type: "spring", stiffness: 150, damping: 22 }}
      />
      <motion.div
        className="jaw jaw--right"
        animate={{ x: travel }}
        transition={{ type: "spring", stiffness: 150, damping: 22 }}
      />
      <div className="gripper-visual__object">
        <span>{normalized.toFixed(1)}</span>
        <small>%</small>
      </div>
      <div className="gripper-visual__rail" />
      <div className="gripper-visual__caption">
        <span>实测开度</span>
        <strong>{(torque ?? 0).toFixed(2)} Nm</strong>
      </div>
    </div>
  );
}
