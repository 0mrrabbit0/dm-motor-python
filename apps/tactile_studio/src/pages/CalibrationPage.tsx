import {
  ArrowClockwise,
  Check,
  FolderOpen,
  Gauge,
  HandPalm,
  Path,
  ShieldCheck,
  Warning,
} from "@phosphor-icons/react";
import { motion } from "motion/react";
import { useEffect, useState } from "react";
import { sendCommand } from "../bridge";
import { Button, Field, SelectField } from "../components/ui";
import { useStudioStore } from "../store";
import type { MechanismType } from "../types";
import { TactileCalibrationPanel } from "./TactileCalibrationPanel";

const calibrationSteps = [
  { phase: "finding_limits", title: "寻找两侧机械限位", detail: "低扭矩依次触碰 A / B 端点并检测堵转。" },
  { phase: "confirming_orientation", title: "确认可见方向", detail: "夹爪停在 B 端后，由操作者判断当前开合。" },
  { phase: "confirming_closed_limit", title: "复寻闭合端与置零", detail: "回到机械闭合端并将零点写入电机。" },
  { phase: "saving_mapping", title: "保存行程映射", detail: "角度、毫米行程与方向写入标定文件。" },
];

const phaseOrder = ["idle", ...calibrationSteps.map((item) => item.phase), "complete"];

export function CalibrationPage() {
  const [area, setArea] = useState<"mechanical" | "tactile">(() => (
    new URLSearchParams(window.location.search).get("calibration") === "tactile"
      ? "tactile"
      : "mechanical"
  ));
  return (
    <motion.section className="workspace calibration-page" initial={{ opacity: 0, y: 8 }} animate={{ opacity: 1, y: 0 }}>
      <div className="calibration-area-switch" role="tablist" aria-label="标定类型">
        <button role="tab" aria-selected={area === "mechanical"} className={area === "mechanical" ? "is-active" : ""} onClick={() => setArea("mechanical")}>机械标定</button>
        <button role="tab" aria-selected={area === "tactile"} className={area === "tactile" ? "is-active" : ""} onClick={() => setArea("tactile")}>双触觉标定</button>
      </div>
      {area === "mechanical" ? <MechanicalCalibrationPanel /> : <TactileCalibrationPanel />}
    </motion.section>
  );
}

function MechanicalCalibrationPanel() {
  const {
    calibrationDirectory,
    calibrationPhase,
    calibrationRecord,
    motor,
    motorConnected,
    speedResult,
    speedTestPhase,
  } = useStudioStore();
  const [stroke, setStroke] = useState(motor.stroke_mm ?? 70);
  const [mechanism, setMechanism] = useState<MechanismType | "">("");
  const [armed, setArmed] = useState(false);
  const currentIndex = phaseOrder.indexOf(calibrationPhase);
  const running = currentIndex > 0 && calibrationPhase !== "complete";
  const mechanismLocked = Boolean(motor.calibrated && motor.mechanism);
  const displayedMechanism = motor.calibrated ? motor.mechanism : mechanism;
  const recordFile = calibrationRecord?.path.split(/[\\/]/).at(-1) || null;

  useEffect(() => {
    if (motor.stroke_mm != null) setStroke(motor.stroke_mm);
  }, [motor.stroke_mm]);

  useEffect(() => {
    if (motor.calibrated && motor.mechanism) setMechanism(motor.mechanism);
  }, [motor.calibrated, motor.mechanism]);

  return (
    <>
      <div className="workspace-heading">
        <div className="workspace-actions"><Button intent="danger" icon={<HandPalm weight="fill" />} disabled={!running} onClick={() => void sendCommand("stop")}>中止当前动作</Button></div>
      </div>

      <div className="calibration-layout">
        <div className="calibration-path panel">
          <div className="panel-toolbar"><div className="panel-title"><span className="panel-title__icon"><Path size={18} /></span><div><strong>机械限位标定</strong><span>{motor.calibrated ? "已存在有效标定" : "尚未建立行程映射"}</span></div></div><span className={`connection-badge ${motor.calibrated ? "is-online" : ""}`}>{motor.calibrated ? "CALIBRATED" : "UNMAPPED"}</span></div>
          <div className="calibration-steps">
            {calibrationSteps.map((step, index) => {
              const stepIndex = index + 1;
              const complete = calibrationPhase === "complete" || currentIndex > stepIndex;
              const active = currentIndex === stepIndex;
              return (
                <div className={`calibration-step ${complete ? "is-complete" : ""} ${active ? "is-active" : ""}`} key={step.phase}>
                  <div className="calibration-step__marker">{complete ? <Check weight="bold" /> : stepIndex}</div>
                  <div><strong>{step.title}</strong><p>{step.detail}</p></div>
                  <span>{active ? "进行中" : complete ? "完成" : "等待"}</span>
                </div>
              );
            })}
          </div>
          <div className="calibration-map">
            <div><span>机械构型</span><strong>{displayedMechanism === "lead_screw" ? "丝杠" : displayedMechanism === "rack_and_pinion" ? "齿轮齿条" : "--"}</strong></div>
            <div><span>闭合角</span><strong>{motor.angle_close?.toFixed(4) ?? "--"}</strong><small>rad</small></div>
            <div><span>打开角</span><strong>{motor.angle_open?.toFixed(4) ?? "--"}</strong><small>rad</small></div>
            <div><span>物理行程</span><strong>{motor.stroke_mm?.toFixed(1) ?? "--"}</strong><small>mm</small></div>
          </div>
          <div className="calibration-record">
            <span className="calibration-record__icon"><FolderOpen size={18} weight="duotone" /></span>
            <div>
              <span>当前机械标定</span>
              <strong>{recordFile || "尚未生成归档标定"}</strong>
              <small>{calibrationDirectory || "等待 Studio 后端提供保存目录"}</small>
            </div>
            <span className={`connection-badge ${calibrationRecord && !calibrationRecord.legacy ? "is-online" : ""}`}>
              {calibrationRecord?.legacy ? "待归档" : calibrationRecord ? "当前" : "无记录"}
            </span>
          </div>
        </div>

        <aside className="calibration-launch panel">
          <div className="safety-seal"><ShieldCheck size={28} weight="duotone" /><div><strong>动作前检查</strong><span>标定将主动接触机械硬限位</span></div></div>
          <ul className="safety-list">
            <li><Check /> 夹爪工作区内没有物体或手指</li>
            <li><Check /> 电机供电与 CAN 适配器连接稳定</li>
            <li><Check /> 可以立即切断物理电源</li>
          </ul>
          <SelectField
            label="机械传动构型"
            value={mechanism}
            placeholder="请选择当前夹爪构型"
            disabled={running || mechanismLocked}
            options={[
              { value: "rack_and_pinion", label: "齿轮齿条平行夹爪" },
              { value: "lead_screw", label: "丝杠平行夹爪" },
            ]}
            help={mechanismLocked ? "构型已写入当前标定文件；重新标定沿用该构型。" : "首次标定必须选择，选择结果会写入标定文件。"}
            onValueChange={(value) => setMechanism(value as MechanismType)}
          />
          <Field label="完全打开时的夹口宽度" type="number" min="1" step="0.1" value={stroke} suffix="mm" onChange={(event) => setStroke(Number(event.target.value))} />
          <label className="arm-check"><input type="checkbox" checked={armed} onChange={(event) => setArmed(event.target.checked)} /><span><strong>工作区已经清空</strong><small>确认后才允许启动机械动作</small></span></label>
          <Button intent="primary" icon={<ArrowClockwise />} disabled={!motorConnected || !armed || !mechanism || running} onClick={() => void sendCommand("calibrate", { mechanism, stroke_mm: stroke })}>{running ? "正在标定" : "开始完整标定"}</Button>
          {!motorConnected && <p className="inline-note"><Warning /> 请先在夹爪控制页连接电机。</p>}
          {motorConnected && !mechanism && <p className="inline-note"><Warning /> 请先选择机械传动构型。</p>}
        </aside>

        <div className="speed-test panel">
          <div className="speed-test__intro"><span className="panel-title__icon"><Gauge size={20} /></span><div><span className="eyebrow">EMPTY-JAW TEST</span><h2>最大打开速度</h2><p>先闭合到 0%，再按当前运动参数全程打开，计算中央区间和峰值速度。</p></div></div>
          <Button intent="quiet" icon={<Gauge />} disabled={!motorConnected || !motor.calibrated || speedTestPhase === "opening" || speedTestPhase === "closing"} onClick={() => void sendCommand("measure_speed")}>{speedTestPhase === "opening" || speedTestPhase === "closing" ? "测试进行中" : "运行空载测速"}</Button>
          <div className="speed-results">
            <div><span>中央平均</span><strong>{speedResult?.central_average_opening_speed_pct_s?.toFixed(1) ?? "--"}</strong><small>%/s</small></div>
            <div><span>P95 速度</span><strong>{speedResult?.p95_opening_speed_pct_s?.toFixed(1) ?? "--"}</strong><small>%/s</small></div>
            <div><span>电机峰值</span><strong>{speedResult?.peak_motor_speed_rad_s?.toFixed(3) ?? "--"}</strong><small>rad/s</small></div>
            <div><span>夹口峰值</span><strong>{speedResult?.peak_opening_speed_mm_s?.toFixed(1) ?? "--"}</strong><small>mm/s</small></div>
          </div>
        </div>
      </div>
    </>
  );
}
