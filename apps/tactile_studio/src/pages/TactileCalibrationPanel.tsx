import {
  ArrowClockwise,
  Check,
  Fingerprint,
  FolderOpen,
  HandTap,
  ShieldCheck,
  Warning,
  Waves,
} from "@phosphor-icons/react";
import { useState } from "react";
import { sendCommand } from "../bridge";
import { Button } from "../components/ui";
import { useStudioStore } from "../store";

const steps = [
  {
    title: "双侧无接触基线",
    detail: "执行 Xense 校零并采集同步力与深度基线。",
  },
  {
    title: "左侧法向响应",
    detail: "只按压左侧中心，识别法向轴、方向和信噪比。",
  },
  {
    title: "右侧法向响应",
    detail: "释放左侧并只按压右侧，验证右侧安装。",
  },
  {
    title: "释放回零与归档",
    detail: "双侧完全释放，检查回零并保存唯一完整配置。",
  },
];

const phaseStep: Record<string, number> = {
  calibrating_reference: 0,
  capturing_baseline: 0,
  awaiting_left_press: 1,
  capturing_left_press: 1,
  awaiting_right_press: 2,
  capturing_right_press: 2,
  awaiting_release: 3,
  capturing_release: 3,
  saving: 3,
  complete: 4,
};

export function TactileCalibrationPanel() {
  const {
    sensors,
    setSourceDialogOpen,
    sourceOptions,
    tactileCalibration,
    tactileCalibrationDirectory,
    tactileCalibrationRecord,
    tactileState,
  } = useStudioStore();
  const [surfacesClear, setSurfacesClear] = useState(false);
  const [sidesConfirmed, setSidesConfirmed] = useState(false);
  const left = sensors[0];
  const right = sensors[1];
  const liveReady = sourceOptions.mode === "live"
    && sourceOptions.inference
    && tactileState === "online"
    && sensors.length === 2;
  const currentStep = phaseStep[tactileCalibration.phase] ?? -1;
  const awaitingStage = tactileCalibration.phase === "awaiting_left_press"
    ? "left"
    : tactileCalibration.phase === "awaiting_right_press"
      ? "right"
      : tactileCalibration.phase === "awaiting_release"
        ? "release"
        : null;
  const recordFile = tactileCalibrationRecord?.path.split(/[\\/]/).at(-1) || null;
  const result = tactileCalibration.result || {};
  const leftResult = (result.left || {}) as Record<string, unknown>;
  const rightResult = (result.right || {}) as Record<string, unknown>;
  const releaseResult = (result.release_validation || {}) as Record<string, Record<string, unknown>>;
  const releaseOk = Boolean(
    releaseResult.left?.returned_to_baseline
      && releaseResult.right?.returned_to_baseline,
  );

  const start = () => void sendCommand("calibrate_tactile", {
    left_serial: left?.sensor_id,
    right_serial: right?.sensor_id,
    samples: 120,
  });
  const capture = (stage: string) => void sendCommand(
    "capture_tactile_calibration",
    { stage, samples: 120 },
  );

  return (
    <div className="tactile-calibration-layout">
      <div className="tactile-calibration-path panel">
        <div className="panel-toolbar">
          <div className="panel-title">
            <span className="panel-title__icon"><Fingerprint size={19} /></span>
            <div>
              <strong>双触觉安装与基线标定</strong>
              <span>绑定左右序列号，识别零偏、法向轴与深度零点</span>
            </div>
          </div>
          <span className={`connection-badge ${tactileCalibrationRecord ? "is-online" : ""}`}>
            {tactileCalibrationRecord ? "CALIBRATED" : "UNMAPPED"}
          </span>
        </div>

        <div className="tactile-calibration-sensors">
          <div className={left ? "is-online" : ""}>
            <span>LEFT</span>
            <strong>{left?.sensor_id || "未连接"}</strong>
            <small>{left ? `${left.fps.toFixed(1)} FPS · ${left.age_ms.toFixed(1)} ms` : "等待分配左侧传感器"}</small>
          </div>
          <span className="sensor-pair-link"><Waves size={19} /></span>
          <div className={right ? "is-online" : ""}>
            <span>RIGHT</span>
            <strong>{right?.sensor_id || "未连接"}</strong>
            <small>{right ? `${right.fps.toFixed(1)} FPS · ${right.age_ms.toFixed(1)} ms` : "等待分配右侧传感器"}</small>
          </div>
        </div>

        <div className="calibration-steps tactile-calibration-steps">
          {steps.map((step, index) => {
            const complete = currentStep > index;
            const active = currentStep === index;
            return (
              <div
                className={`calibration-step ${complete ? "is-complete" : ""} ${active ? "is-active" : ""}`}
                key={step.title}
              >
                <div className="calibration-step__marker">{complete ? <Check weight="bold" /> : index + 1}</div>
                <div><strong>{step.title}</strong><p>{step.detail}</p></div>
                <span>{active ? "当前" : complete ? "完成" : "等待"}</span>
              </div>
            );
          })}
        </div>

        {tactileCalibration.running && (
          <div className="tactile-calibration-progress">
            <div>
              <span>{tactileCalibration.message}</span>
              <strong>{tactileCalibration.progress == null ? "等待操作" : `${Math.round(tactileCalibration.progress * 100)}%`}</strong>
            </div>
            <span><i style={{ width: `${(tactileCalibration.progress || 0) * 100}%` }} /></span>
          </div>
        )}

        <div className="calibration-record">
          <span className="calibration-record__icon"><FolderOpen size={18} weight="duotone" /></span>
          <div>
            <span>当前完整触觉配置</span>
            <strong>{recordFile || "尚未生成触觉标定"}</strong>
            <small>{tactileCalibrationDirectory || "等待 Studio 后端提供保存目录"}</small>
          </div>
          <span className={`connection-badge ${tactileCalibrationRecord && !tactileCalibrationRecord.legacy ? "is-online" : ""}`}>
            {tactileCalibrationRecord?.legacy ? "待归档" : tactileCalibrationRecord ? "当前" : "无记录"}
          </span>
        </div>
      </div>

      <aside className="tactile-calibration-launch panel">
        <div className="safety-seal">
          <ShieldCheck size={28} weight="duotone" />
          <div><strong>触觉标定准备</strong><span>流程不会连接或驱动夹爪电机</span></div>
        </div>

        {!tactileCalibration.running && tactileCalibration.phase !== "complete" && (
          <>
            <div className="tactile-calibration-guidance">
              <span><Check /> 两块传感器必须由 Studio 主动连接</span>
              <span><Check /> 数据源必须启用深度与力推理</span>
              <span><Check /> 开始时两侧表面完全无接触</span>
            </div>
            <label className="arm-check">
              <input type="checkbox" checked={sidesConfirmed} onChange={(event) => setSidesConfirmed(event.target.checked)} />
              <span><strong>左右安装顺序正确</strong><small>左侧为 {left?.sensor_id || "未连接"}，右侧为 {right?.sensor_id || "未连接"}</small></span>
            </label>
            <label className="arm-check">
              <input type="checkbox" checked={surfacesClear} onChange={(event) => setSurfacesClear(event.target.checked)} />
              <span><strong>双侧触觉面没有接触</strong><small>校零期间不要触碰传感器或夹爪</small></span>
            </label>
            <Button
              intent="primary"
              icon={<ArrowClockwise />}
              disabled={!liveReady || !surfacesClear || !sidesConfirmed}
              onClick={start}
            >
              开始触觉标定
            </Button>
          </>
        )}

        {awaitingStage && (
          <div className="tactile-stage-action">
            <span className="tactile-stage-action__icon"><HandTap size={26} weight="duotone" /></span>
            <div>
              <strong>{awaitingStage === "left" ? "稳定按压左侧" : awaitingStage === "right" ? "稳定按压右侧" : "完全释放双侧"}</strong>
              <p>{tactileCalibration.message}</p>
            </div>
            <Button intent="primary" onClick={() => capture(awaitingStage)}>
              {awaitingStage === "release" ? "验证并保存" : "采集当前响应"}
            </Button>
          </div>
        )}

        {tactileCalibration.phase === "complete" && (
          <div className="tactile-calibration-result">
            <span><Check weight="bold" /></span>
            <div>
              <strong>完整配置已启用</strong>
              <small>左侧 axis {String(leftResult.normal_axis ?? "--")} · SNR {Number(leftResult.response_snr || 0).toFixed(1)}</small>
              <small>右侧 axis {String(rightResult.normal_axis ?? "--")} · SNR {Number(rightResult.response_snr || 0).toFixed(1)}</small>
              <small>释放回零：{releaseOk ? "正常" : "存在偏移，请查看力曲线"}</small>
            </div>
            <Button intent="quiet" onClick={() => {
              setSurfacesClear(false);
              setSidesConfirmed(false);
              useStudioStore.setState({
                tactileCalibration: { phase: "idle", message: "等待开始", running: false, progress: null, result: null },
              });
            }}>重新标定</Button>
          </div>
        )}

        {!liveReady && (
          <div className="tactile-calibration-connect">
            <p className="inline-note"><Warning /> 请主动连接两块 Xense 并启用推理输出。</p>
            <Button intent="quiet" onClick={() => setSourceDialogOpen(true, "live")}>配置触觉数据源</Button>
          </div>
        )}
        {tactileCalibration.running && (
          <Button intent="danger" onClick={() => void sendCommand("abort_tactile_calibration")}>
            中止触觉标定
          </Button>
        )}
      </aside>
    </div>
  );
}
