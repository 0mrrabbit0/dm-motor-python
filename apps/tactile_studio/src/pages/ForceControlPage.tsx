import {
  ArrowCounterClockwise,
  ArrowRight,
  ArrowsIn,
  Gauge,
  HandGrabbing,
  PlugsConnected,
  ShieldCheck,
  SlidersHorizontal,
  Stop,
  WarningCircle,
  WaveSine,
} from "@phosphor-icons/react";
import { motion } from "motion/react";
import { useEffect, useState } from "react";
import { sendCommand } from "../bridge";
import { GripperVisual } from "../components/GripperVisual";
import { SignalChart } from "../components/SignalChart";
import { Button, Field, Range, SelectField, StatusDot, Toggle, cx } from "../components/ui";
import { useStudioStore } from "../store";
import type { AdmittanceConfig } from "../types";

const phaseLabels: Record<string, string> = {
  idle: "待命",
  continuous_admittance: "连续导纳",
  stopped: "已停止",
};

const lifecycleLabels: Record<string, string> = {
  disabled: "待命",
  connecting: "正在接管触觉通道",
  active: "恒力控制中",
  releasing: "柔顺释放中",
  fault: "控制故障",
};

const admittanceFields: Array<{
  key: keyof AdmittanceConfig;
  label: string;
  description: string;
  suffix: string;
  min: number;
  max?: number;
  step: number;
}> = [
  { key: "mass", label: "虚拟质量", description: "越小响应越快，振荡裕量越低", suffix: "—", min: 0.001, step: 0.01 },
  { key: "force_gain", label: "力误差增益", description: "力误差到虚拟加速度的增益", suffix: "%/(s²·N)", min: 1, step: 10 },
  { key: "free_damping", label: "自由空间阻尼", description: "无接触快速闭合时的阻尼", suffix: "1/s", min: 0.01, step: 0.1 },
  { key: "contact_damping", label: "接触阻尼", description: "接触力增大时连续加入的阻尼", suffix: "1/s", min: 0.01, step: 0.5 },
  { key: "force_rate_damping", label: "力变化率制动", description: "受力快速上升时抑制冲击", suffix: "1/N", min: 0.001, step: 0.01 },
  { key: "force_rate_filter_time", label: "力变化率滤波", description: "力变化率低通滤波时间常数", suffix: "s", min: 0.001, step: 0.01 },
  { key: "max_close_speed", label: "最大闭合速度", description: "连续导纳输出的闭合速度上限", suffix: "%/s", min: 0.1, max: 100, step: 1 },
  { key: "max_open_speed", label: "最大回退速度", description: "过力时柔顺张开的速度上限", suffix: "%/s", min: 0.1, max: 60, step: 1 },
];

export function ForceControlPage() {
  const {
    admittanceConfig,
    backendOnline,
    forceControl,
    forceControlCapability,
    forceHistory,
    motor,
    motorConnected,
    motorRuntimeError,
    sensors,
    setSourceDialogOpen,
    setWorkspace,
  } = useStudioStore();
  const [targetForce, setTargetForce] = useState(0.3);
  const [timeout, setTimeoutValue] = useState(30);
  const [slipControl, setSlipControl] = useState(true);
  const [failurePolicy, setFailurePolicy] = useState("release");
  const [releaseOpening, setReleaseOpening] = useState(100);
  const [releaseSpeed, setReleaseSpeed] = useState(20);
  const [admittanceProfile, setAdmittanceProfile] = useState("current");
  const [admittanceDraft, setAdmittanceDraft] = useState(admittanceConfig);

  const forceLimit = Math.max(0.05, forceControlCapability.max_force_n ?? 3);
  const releaseSpeedLimit = Math.max(1, forceControlCapability.max_open_speed_pct_s ?? 30);
  useEffect(() => {
    setTargetForce((value) => Math.min(value, forceLimit));
    setReleaseSpeed((value) => Math.min(value, releaseSpeedLimit));
  }, [forceLimit, releaseSpeedLimit]);
  useEffect(() => {
    setAdmittanceDraft(admittanceConfig);
    setAdmittanceProfile("current");
  }, [admittanceConfig]);

  const active = forceControl.lifecycle === "active";
  const releasing = forceControl.lifecycle === "releasing";
  const connecting = forceControl.lifecycle === "connecting";
  const ready = backendOnline && motorConnected && forceControlCapability.available;
  const actual = Math.max(0, forceControl.control_force_n);
  const liveTarget = forceControl.adaptive_force_n ?? forceControl.target_force_n ?? targetForce;
  const forceError = forceControl.force_error_n ?? liveTarget - actual;
  const opening = forceControl.actual_opening_pct ?? motor.opening_pct;
  const maxCloseSpeed = Math.max(0.1, admittanceDraft.max_close_speed);
  const maxOpenSpeed = Math.max(0.1, admittanceDraft.max_open_speed);
  const boundedSpeed = Math.max(
    -maxOpenSpeed,
    Math.min(maxCloseSpeed, forceControl.close_speed_pct_s),
  );
  const zeroPosition = (maxOpenSpeed / (maxOpenSpeed + maxCloseSpeed)) * 100;
  const responsePosition = ((boundedSpeed + maxOpenSpeed) / (maxOpenSpeed + maxCloseSpeed)) * 100;
  const lifecycleLabel = lifecycleLabels[forceControl.lifecycle] || forceControl.lifecycle;
  const readiness = [
    { label: "DM 控制循环", value: motorConnected ? "已连接" : "未连接", ready: motorConnected },
    { label: "双触觉通道", value: sensors.length === 2 ? "2 / 2 在线" : `${sensors.length} / 2 在线`, ready: sensors.length === 2 },
    { label: "触觉力标定", value: forceControlCapability.config_path ? "已载入" : "未载入", ready: Boolean(forceControlCapability.config_path) },
  ];

  const selectAdmittanceProfile = (profile: string) => {
    setAdmittanceProfile(profile);
    if (profile === "current") {
      setAdmittanceDraft(admittanceConfig);
      return;
    }
    const selected = forceControlCapability.admittance_profiles?.[profile];
    if (selected) setAdmittanceDraft(selected);
  };
  const updateAdmittance = (key: keyof AdmittanceConfig, value: number) => {
    setAdmittanceProfile("custom");
    setAdmittanceDraft((current) => ({ ...current, [key]: value }));
  };

  return (
    <motion.section className="workspace force-control-page" initial={{ opacity: 0, y: 8 }} animate={{ opacity: 1, y: 0 }}>
      <div className="workspace-heading">
        <div className="workspace-actions">
          {!motorConnected && (
            <Button intent="primary" icon={<PlugsConnected weight="fill" />} disabled={!backendOnline || Boolean(motorRuntimeError)} onClick={() => void sendCommand("connect")}>连接并使能夹爪</Button>
          )}
          {forceControl.connected && (
            <Button intent="ghost" disabled={active || releasing} onClick={() => void sendCommand("force_disconnect")}>退出力控接管</Button>
          )}
          <Button intent="danger" icon={<Stop weight="fill" />} disabled={!forceControl.connected} onClick={() => void sendCommand("force_stop")}>停止力控</Button>
        </div>
      </div>

      {!forceControlCapability.available && (
        <div className="force-prerequisite panel">
          <WarningCircle size={24} weight="duotone" />
          <div><strong>触觉恒力控制尚未就绪</strong><span>{forceControlCapability.reason || "请完成硬件连接与触觉标定"}</span></div>
          <div><Button intent="quiet" onClick={() => setWorkspace("calibration")}>进入标定中心</Button><Button intent="primary" onClick={() => setSourceDialogOpen(true, "live")}>连接双触觉</Button></div>
        </div>
      )}

      <div className="force-control-layout">
        <section className="force-stage panel">
          <div className="panel-toolbar">
            <div className="panel-title"><span className="panel-title__icon"><HandGrabbing size={18} /></span><div><strong>夹爪与连续响应</strong><span>{lifecycleLabel} · {phaseLabels[forceControl.direct_force_phase] || forceControl.direct_force_phase}</span></div></div>
            <span className={cx("connection-badge", forceControl.connected && "is-online")}>{forceControl.connected ? "CONTROL 200 HZ" : "NOT ARMED"}</span>
          </div>
          <GripperVisual opening={opening} torque={forceControl.actual_motor_torque_nm} />
          <div className="force-stage-readings">
            <div><span>每指平均力</span><strong>{actual.toFixed(3)}</strong><small>N</small></div>
            <div><span>当前目标</span><strong>{liveTarget.toFixed(3)}</strong><small>N</small></div>
            <div className={cx(Math.abs(forceError) < 0.02 && "is-balanced")}><span>实时力误差</span><strong>{forceError >= 0 ? "+" : ""}{forceError.toFixed(3)}</strong><small>N</small></div>
          </div>
          <div className="admittance-response">
            <div className="admittance-response__equation">
              <span><small>目标力 − 实际力</small><strong>{forceError >= 0 ? "+" : ""}{forceError.toFixed(3)} N</strong></span>
              <ArrowRight />
              <span><small>连续运动输出</small><strong>{forceControl.close_speed_pct_s >= 0 ? "+" : ""}{forceControl.close_speed_pct_s.toFixed(2)} %/s</strong></span>
            </div>
            <div className="admittance-response__track">
              <i className="admittance-response__zero" style={{ left: `${zeroPosition}%` }} />
              <i className="admittance-response__cursor" style={{ left: `${responsePosition}%` }} />
            </div>
            <div className="admittance-response__labels"><span>张开 −{maxOpenSpeed.toFixed(0)} %/s</span><span>零速</span><span>闭合 +{maxCloseSpeed.toFixed(0)} %/s</span></div>
          </div>
        </section>

        <aside className="force-command panel">
          <div className="panel-toolbar panel-toolbar--compact"><div className="panel-title"><span className="panel-title__icon"><Gauge size={18} /></span><div><strong>夹取命令</strong><span>每指期望法向力</span></div></div></div>
          <div className="force-command__body">
            <Range label="目标力" value={targetForce} min={0.01} max={forceLimit} step={0.01} suffix="N" onValueChange={setTargetForce} />
            <Field label="建立目标力超时" type="number" min="1" max="120" step="1" value={timeout} suffix="s" onChange={(event) => setTimeoutValue(Number(event.target.value))} />
            <SelectField label="触觉链路异常策略" value={failurePolicy} placeholder="选择安全策略" options={[{ value: "release", label: "立即卸力（推荐）" }, { value: "hold", label: "阻尼保持" }]} disabled={active || releasing} onValueChange={setFailurePolicy} />
            <Toggle checked={slipControl} onCheckedChange={setSlipControl} label="启用滑移自适应增力" />
            <div className="force-command__actions">
              <Button intent="primary" icon={<ArrowsIn weight="bold" />} disabled={!ready || active || releasing || connecting} onClick={() => void sendCommand("force_grasp", { target_force_n: targetForce, timeout_s: timeout, slip_control: slipControl, tactile_failure_policy: failurePolicy })}>开始恒力夹取</Button>
              <Button intent="quiet" disabled={!active} onClick={() => void sendCommand("force_set_target", { target_force_n: targetForce })}>应用新目标力</Button>
            </div>
          </div>
          <div className="force-readiness">
            {readiness.map((item) => <div key={item.label}><StatusDot state={item.ready ? "online" : "offline"} /><span><strong>{item.label}</strong><small>{item.value}</small></span></div>)}
          </div>
        </aside>

        <section className="admittance-panel panel">
          <div className="panel-toolbar panel-toolbar--compact">
            <div className="panel-title"><span className="panel-title__icon"><SlidersHorizontal size={18} /></span><div><strong>导纳参数</strong><span>仅修改本次触觉连接的外环控制律</span></div></div>
            <div className="admittance-panel__tools">
              <SelectField label="参数预设" value={admittanceProfile} placeholder="选择预设" options={[{ value: "current", label: "当前配置" }, { value: "default", label: "通用" }, { value: "delicate", label: "易碎物体" }, { value: "tweezer", label: "镊子" }, ...(admittanceProfile === "custom" ? [{ value: "custom", label: "自定义" }] : [])]} disabled={active || releasing || connecting} onValueChange={selectAdmittanceProfile} />
              <Button intent="primary" icon={<SlidersHorizontal />} disabled={!ready || active || releasing || connecting} onClick={() => void sendCommand("force_configure_admittance", { ...admittanceDraft })}>应用导纳参数</Button>
            </div>
          </div>
          <div className="admittance-grid">
            {admittanceFields.map((field) => (
              <div className="admittance-field" key={field.key}>
                <Field label={field.label} type="number" min={field.min} max={field.max} step={field.step} value={admittanceDraft[field.key]} suffix={field.suffix} disabled={active || releasing || connecting} onChange={(event) => updateAdmittance(field.key, Number(event.target.value))} />
                <small>{field.description}</small>
              </div>
            ))}
          </div>
          <div className="admittance-panel__note"><ShieldCheck size={17} weight="duotone" /><span>运行中的抓取不允许修改参数；电机 Kp、Kd 与转矩上限仍由已验证的设备配置约束。</span></div>
        </section>

        <section className="force-live panel">
          <div className="panel-toolbar panel-toolbar--compact"><div className="panel-title"><span className="panel-title__icon"><WaveSine size={18} /></span><div><strong>实时力反馈</strong><span>目标、双指法向力与导纳输出</span></div></div><span className="live-chip"><i />12 秒窗口</span></div>
          <SignalChart points={forceHistory} indices={[0, 1, 2, 3]} labels={["平均", "目标", "左指", "右指"]} height={220} />
          <div className="force-live__metrics">
            <div><span>左指</span><strong>{forceControl.left_force_n.toFixed(3)}</strong><small>N</small></div><div><span>右指</span><strong>{forceControl.right_force_n.toFixed(3)}</strong><small>N</small></div><div><span>开合速度</span><strong>{forceControl.close_speed_pct_s.toFixed(2)}</strong><small>%/s</small></div><div><span>夹爪开度</span><strong>{opening?.toFixed(1) ?? "—"}</strong><small>%</small></div><div><span>滑移概率</span><strong>{(forceControl.slip_probability * 100).toFixed(1)}</strong><small>%</small></div><div><span>接触轮次</span><strong>{forceControl.contact_cycle}</strong><small>cycle</small></div>
          </div>
        </section>

        <aside className="force-release panel">
          <div className="panel-toolbar panel-toolbar--compact"><div className="panel-title"><span className="panel-title__icon"><ArrowCounterClockwise size={18} /></span><div><strong>柔顺释放</strong><span>先卸力，再打开到目标开度</span></div></div></div>
          <div className="force-release__body">
            <Range label="释放后开度" value={releaseOpening} min={0} max={100} step={1} suffix="%" onValueChange={setReleaseOpening} />
            <Range label="最大打开速度" value={releaseSpeed} min={1} max={releaseSpeedLimit} step={1} suffix="%/s" onValueChange={setReleaseSpeed} />
            <Button intent="quiet" icon={<ArrowCounterClockwise />} disabled={!forceControl.connected || releasing} onClick={() => void sendCommand("force_release", { open_to_pct: releaseOpening, max_open_speed_pct_s: releaseSpeed })}>柔顺释放</Button>
            <div className="force-safety-note"><ShieldCheck size={19} weight="duotone" /><span><strong>控制所有权互斥</strong><small>力控活动时，位置、扭矩与标定命令会被后端拒绝。</small></span></div>
            {(forceControl.fault || forceControl.terminal_reason) && <div className="force-terminal"><WarningCircle size={17} /><span>{forceControl.fault || forceControl.terminal_reason}</span></div>}
            {forceControl.constraint_active && <div className="force-terminal is-limit"><PlugsConnected size={17} /><span>当前受限：{forceControl.active_limit || "控制输出限幅"}</span></div>}
          </div>
        </aside>
      </div>
    </motion.section>
  );
}
