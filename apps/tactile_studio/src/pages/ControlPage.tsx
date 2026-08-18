import {
  ArrowLineDown,
  ArrowLineUp,
  ArrowsClockwise,
  CheckCircle,
  Gauge,
  GearSix,
  HandGrabbing,
  Lightning,
  ShieldCheck,
  SlidersHorizontal,
  Stop,
  WarningCircle,
} from "@phosphor-icons/react";
import { motion } from "motion/react";
import { useEffect, useMemo, useState } from "react";
import { sendCommand } from "../bridge";
import { GripperVisual } from "../components/GripperVisual";
import { SignalChart } from "../components/SignalChart";
import { Button, Field, Modal, Range, Segmented } from "../components/ui";
import { useStudioStore } from "../store";

const unitOptions = [
  { value: "pct", label: "%" },
  { value: "mm", label: "mm" },
  { value: "angle", label: "rad" },
];

const parameterLabels: Record<string, string> = {
  kp_track: "运动 Kp",
  kd_track: "运动 Kd",
  kp_hold: "保持 Kp",
  kd_hold: "保持 Kd",
  tau_friction: "摩擦补偿",
  move_duration: "全行程时间",
  tau_safety: "安全扭矩",
};

const modeLabels: Record<string, string> = {
  position: "位置模式",
  torque: "扭矩模式",
  force_limited_position: "力矩限幅位置模式",
  tactile: "触觉位置模式",
};

const stateLabels: Record<string, string> = {
  idle: "空闲",
  tracking: "运动中",
  holding: "保持中",
  complying: "柔顺接触",
};

export function ControlPage() {
  const {
    backendOnline,
    forceControl,
    motor,
    motorAdapter,
    motorCommissioning,
    motorConnected,
    motorHistory,
    motorRuntimeConfig,
    motorRuntimeError,
  } = useStudioStore();
  const [commissionOpen, setCommissionOpen] = useState(false);
  const [unit, setUnit] = useState("pct");
  const [target, setTarget] = useState(50);
  const [duration, setDuration] = useState(1);
  const [torque, setTorque] = useState(0.35);
  const [limitedOpening, setLimitedOpening] = useState(8);
  const [forceLimit, setForceLimit] = useState(0.6);
  const [parameters, setParameters] = useState<Record<string, number>>({});
  useEffect(() => {
    if (motor.parameters) setParameters(motor.parameters);
  }, [motor.parameters]);
  const valueSuffix = unit === "pct" ? "%" : unit === "mm" ? "mm" : "rad";
  const stateLabel = useMemo(() => {
    if (!motorConnected) return "等待夹爪连接";
    return `${motor.mode || "position"} · ${motor.state || "idle"}`;
  }, [motor.mode, motor.state, motorConnected]);
  const modeLabel = motorConnected ? modeLabels[motor.mode || "position"] || motor.mode || "未知模式" : "未连接";
  const motionStateLabel = motorConnected ? stateLabels[motor.state || "idle"] || motor.state || "未知状态" : "离线";
  const trajectoryLabel = !motorConnected ? "离线" : motor.traj_done === false ? "运动中" : "已到位";
  const openingProgress = Math.max(0, Math.min(100, motor.opening_pct ?? 0));
  const positionError = motor.target_angle != null && motor.angle_rad != null
    ? motor.target_angle - motor.angle_rad
    : null;
  const motorHealthy = motor.error == null || motor.error === 0 || motor.error === 1;
  const forceControlLocked = forceControl.lifecycle === "active" || forceControl.lifecycle === "releasing";

  const move = () => void sendCommand(`move_${unit}`, { value: target, duration });
  const applyParameters = () => void sendCommand("apply_parameters", parameters);
  const formatCanId = (value: number) => `0x${value.toString(16).toUpperCase().padStart(3, "0")}`;
  const openCommissioning = () => {
    if (!motorCommissioning.running) {
      useStudioStore.setState({
        motorCommissioning: {
          phase: "idle",
          message: "等待开始",
          running: false,
          result: null,
        },
      });
    }
    setCommissionOpen(true);
  };
  const startCommissioning = () => {
    useStudioStore.setState({
      motorCommissioning: {
        phase: "queued",
        message: "初始化请求已提交，等待硬件引擎执行",
        running: true,
        result: null,
      },
    });
    void sendCommand("commission_motor").catch((error) => {
      useStudioStore.setState({
        motorCommissioning: {
          phase: "failed",
          message: String(error),
          running: false,
          result: null,
        },
      });
    });
  };
  const commissionComplete = motorCommissioning.phase === "complete";
  const commissionFailed = motorCommissioning.phase === "failed";
  const commissionedProfile = motorCommissioning.result?.target_profile
    ? String(motorCommissioning.result.target_profile)
    : null;

  return (
    <motion.section className="workspace control-page" initial={{ opacity: 0, y: 8 }} animate={{ opacity: 1, y: 0 }}>
      <div className="workspace-heading">
        <div className="workspace-actions">
          <Button disabled={Boolean(motorRuntimeError) || forceControlLocked} intent={motorConnected ? "quiet" : "primary"} icon={<Lightning weight="fill" />} onClick={() => void sendCommand(motorConnected ? "disconnect" : "connect")}>
            {motorRuntimeError ? "电机环境不兼容" : motorConnected ? "断开夹爪" : "连接并使能"}
          </Button>
          <Button intent="danger" icon={<Stop weight="fill" />} onClick={() => void sendCommand("emergency")}>立即停机</Button>
          <Button
            intent="quiet"
            icon={<GearSix weight="fill" />}
            disabled={!backendOnline || Boolean(motorRuntimeError) || motorCommissioning.running || forceControlLocked}
            onClick={openCommissioning}
          >
            初始化新电机
          </Button>
        </div>
      </div>

      {forceControlLocked && (
        <div className="control-force-lock">
          <ShieldCheck size={18} weight="duotone" />
          <span><strong>触觉力控已接管电机</strong><small>请在“触觉力控”页停止或释放后，再执行位置与扭矩命令。</small></span>
        </div>
      )}

      <Modal
        open={commissionOpen}
        onOpenChange={setCommissionOpen}
        title="初始化新电机"
        description="写入 Studio 当前项目所需的标准通信参数，并保存到电机 Flash。"
        dismissible={!motorCommissioning.running}
        footer={
          <>
            <Button
              intent="ghost"
              disabled={motorCommissioning.running}
              onClick={() => setCommissionOpen(false)}
            >
              {commissionComplete ? "完成" : "取消"}
            </Button>
            {!commissionComplete && (
              <Button
                intent="primary"
                icon={
                  <ArrowsClockwise
                    className={motorCommissioning.running ? "is-spinning" : ""}
                  />
                }
                disabled={motorConnected || motorCommissioning.running || !backendOnline}
                onClick={startCommissioning}
              >
                {motorCommissioning.running
                  ? "正在初始化"
                  : commissionFailed
                    ? "重新尝试"
                    : "确认并开始"}
              </Button>
            )}
          </>
        }
      >
        <div className="commissioning-summary">
          <div className="commissioning-targets">
            <div><span>电机 CAN ID</span><strong>{formatCanId(motorRuntimeConfig.canId)}</strong></div>
            <div><span>反馈 MST ID</span><strong>{formatCanId(motorRuntimeConfig.masterId)}</strong></div>
            <div><span>控制模式</span><strong>MIT · 1</strong></div>
            <div><span>适配器</span><strong>自动识别</strong></div>
            <div><span>目标总线</span><strong>{commissionedProfile || "随适配器配置"}</strong></div>
          </div>
          <div className="commissioning-scope">
            <GearSix size={20} weight="duotone" />
            <div>
              <strong>只配置通信，不执行机械动作</strong>
              <span>不会设置零位、不会移动夹爪，也不会覆盖夹爪标定文件。</span>
            </div>
          </div>
          {motorConnected && (
            <div className="commissioning-notice is-warning">
              <WarningCircle size={18} weight="fill" />
              <span>当前夹爪仍处于连接状态。请先关闭此窗口并点击“断开夹爪”。</span>
            </div>
          )}
          {motorCommissioning.phase !== "idle" && (
            <div className={`commissioning-progress ${commissionFailed ? "is-failed" : commissionComplete ? "is-complete" : ""}`}>
              <span className="commissioning-progress__icon">
                {commissionComplete ? (
                  <CheckCircle size={20} weight="fill" />
                ) : commissionFailed ? (
                  <WarningCircle size={20} weight="fill" />
                ) : (
                  <ArrowsClockwise size={20} className="is-spinning" />
                )}
              </span>
              <div>
                <strong>
                  {commissionComplete
                    ? "初始化完成"
                    : commissionFailed
                      ? "初始化未完成"
                      : "正在配置电机"}
                </strong>
                <span>{motorCommissioning.message}</span>
              </div>
            </div>
          )}
          <p className="commissioning-footnote">
            请只连接一个待配置电机并保持上电。USB2CAN 会配置为经典 CAN 1M，USB2FDCAN 会配置为 CAN-FD 1M/5M。初始化成功后，再进入“机械标定”建立行程映射。
          </p>
        </div>
      </Modal>

      <div className="control-layout">
        <div className="gripper-stage panel">
          <div className="panel-toolbar">
            <div className="panel-title"><span className="panel-title__icon"><HandGrabbing size={18} /></span><div><strong>DM4310 夹爪</strong><span>{stateLabel}{motorAdapter ? ` · ${motorAdapter.adapterType.toUpperCase()} · ${motorAdapter.canProfile}` : ""}</span></div></div>
            <span className={`connection-badge ${motorConnected ? "is-online" : ""}`}>{motorConnected ? "LOOP 200 HZ" : "OFFLINE"}</span>
          </div>
          <GripperVisual opening={motor.opening_pct} torque={motor.torque} />
          <div className="gripper-metrics">
            <div><span>位置</span><strong>{(motor.angle_rad ?? 0).toFixed(3)}</strong><small>rad</small></div>
            <div><span>速度</span><strong>{(motor.velocity ?? 0).toFixed(3)}</strong><small>rad/s</small></div>
            <div><span>MOS</span><strong>{motor.t_mos ?? 0}</strong><small>°C</small></div>
            <div><span>转子</span><strong>{motor.t_rotor ?? 0}</strong><small>°C</small></div>
          </div>
        </div>

        <div className="command-deck panel">
            <div className="command-section command-section--position">
              <div className="section-title"><div><span className="eyebrow">POSITION</span><h2>目标位置</h2></div><Segmented value={unit} options={unitOptions} onChange={setUnit} /></div>
              <div className="target-editor">
                <Field label="目标值" type="number" value={target} suffix={valueSuffix} onChange={(event) => setTarget(Number(event.target.value))} />
                <Field label="运动时间" type="number" min="0.05" step="0.05" value={duration} suffix="s" onChange={(event) => setDuration(Number(event.target.value))} />
              </div>
              <div className="button-row">
                <Button intent="quiet" icon={<ArrowLineDown />} disabled={!motorConnected || forceControlLocked} onClick={() => void sendCommand("close")}>完全闭合</Button>
                <Button intent="primary" icon={<ArrowLineUp />} disabled={!motorConnected || forceControlLocked} onClick={move}>移动到目标</Button>
                <Button intent="quiet" icon={<ArrowLineUp />} disabled={!motorConnected || forceControlLocked} onClick={() => void sendCommand("open")}>完全打开</Button>
              </div>
            </div>

            <div className="command-section split-controls">
              <div>
                <div className="section-title"><div><span className="eyebrow">TORQUE</span><h2>恒定扭矩</h2></div></div>
                <Range label="电机扭矩" value={torque} min={-2} max={2} step={0.05} suffix="Nm" onValueChange={setTorque} />
                <Button intent="quiet" disabled={!motorConnected || forceControlLocked} onClick={() => void sendCommand("torque", { value: torque })}>施加扭矩</Button>
              </div>
              <div>
                <div className="section-title"><div><span className="eyebrow">EFFORT LIMIT</span><h2>接触闭合</h2></div></div>
                <Range label="目标开度" value={limitedOpening} min={0} max={100} step={1} suffix="%" onValueChange={setLimitedOpening} />
                <Range label="扭矩上限" value={forceLimit} min={0.05} max={2} step={0.05} suffix="Nm" onValueChange={setForceLimit} />
                <Button intent="quiet" disabled={!motorConnected || forceControlLocked} onClick={() => void sendCommand("force_limited_position", { opening: limitedOpening, force_limit: forceLimit })}>力限位闭合</Button>
              </div>
            </div>
            <div className="hold-row">
              <Button intent="quiet" icon={<Stop />} disabled={!motorConnected || forceControlLocked} onClick={() => void sendCommand("stop")}>保持当前位置</Button>
              <Button intent="ghost" disabled={!motorConnected || forceControlLocked} onClick={() => void sendCommand(motor.enabled ? "disable" : "enable")}>{motor.enabled ? "解除使能" : "重新使能"}</Button>
            </div>
        </div>

        <div className="motion-status panel">
          <div className="panel-toolbar panel-toolbar--compact">
            <div className="panel-title"><span className="panel-title__icon"><Gauge size={18} /></span><div><strong>执行状态</strong><span>目标与实时反馈</span></div></div>
            <span className={`connection-badge ${motorConnected ? "is-online" : ""}`}>{trajectoryLabel}</span>
          </div>
          <div className="motion-status__body">
            <div className={`motion-status__state ${motorConnected && motor.traj_done === false ? "is-moving" : ""}`}>
              <i />
              <div><span>当前状态</span><strong>{motionStateLabel}</strong></div>
              <small>{modeLabel}</small>
            </div>
            <div className="opening-progress">
              <div><span>实时开度</span><strong>{motorConnected && motor.opening_pct != null ? `${motor.opening_pct.toFixed(1)}%` : "--"}</strong></div>
              <span><i style={{ width: `${openingProgress}%` }} /></span>
            </div>
            <div className="motion-readings">
              <div><span>物理开度</span><strong>{motorConnected && motor.opening_mm != null ? motor.opening_mm.toFixed(2) : "--"}</strong><small>mm</small></div>
              <div><span>目标角度</span><strong>{motorConnected && motor.target_angle != null ? motor.target_angle.toFixed(3) : "--"}</strong><small>rad</small></div>
              <div><span>位置偏差</span><strong>{motorConnected && positionError != null ? positionError.toFixed(3) : "--"}</strong><small>rad</small></div>
              <div><span>目标扭矩</span><strong>{motorConnected && motor.target_torque != null ? motor.target_torque.toFixed(2) : "--"}</strong><small>Nm</small></div>
              <div><span>扭矩上限</span><strong>{motorConnected && motor.force_limit != null ? motor.force_limit.toFixed(2) : "--"}</strong><small>Nm</small></div>
              <div><span>控制器</span><strong>{motorConnected ? motorHealthy ? "正常" : `故障 ${motor.error}` : "--"}</strong></div>
            </div>
          </div>
        </div>

        <div className="parameters panel">
          <div className="panel-toolbar panel-toolbar--compact"><div className="panel-title"><span className="panel-title__icon"><SlidersHorizontal size={18} /></span><div><strong>控制参数</strong><span>应用到当前控制器</span></div></div></div>
          <div className="parameter-grid">
            {Object.entries(parameters).map(([key, value]) => (
              <Field key={key} label={parameterLabels[key] || key} type="number" min="0.001" step="0.05" value={value} onChange={(event) => setParameters((current) => ({ ...current, [key]: Number(event.target.value) }))} />
            ))}
            {!Object.keys(parameters).length && <p className="empty-copy">连接夹爪后载入实时参数。</p>}
          </div>
          <Button intent="quiet" icon={<SlidersHorizontal />} disabled={!motorConnected || forceControlLocked || !Object.keys(parameters).length} onClick={applyParameters}>应用参数</Button>
        </div>

        <div className="motor-trends panel">
          <div className="panel-toolbar panel-toolbar--compact"><div className="panel-title"><span className="panel-title__icon"><SlidersHorizontal size={18} /></span><div><strong>运动响应</strong><span>开度 / 速度 / 扭矩</span></div></div></div>
          <SignalChart points={motorHistory} indices={[0, 1, 2]} labels={["开度", "速度", "扭矩"]} height={190} />
        </div>
      </div>
    </motion.section>
  );
}
