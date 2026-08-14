import { ArrowsOutSimple, Broom, CircleNotch, Pause, Record, WaveSine } from "@phosphor-icons/react";
import { motion } from "motion/react";
import { useEffect, useMemo, useRef, useState } from "react";
import { sendCommand } from "../bridge";
import { SignalChart } from "../components/SignalChart";
import { Button, Segmented, StatusDot } from "../components/ui";
import { useStudioStore } from "../store";
import type { SensorFrame, VisualMode } from "../types";

const MODES = [
  { value: "rectify", label: "表面" },
  { value: "depth", label: "深度" },
  { value: "force", label: "力场" },
  { value: "vectors", label: "矢量" },
];

const forceLabels = ["Fx", "Fy", "Fz", "Mx", "My", "Mz"];
const historyModes = [
  { value: "force", label: "力" },
  { value: "moment", label: "力矩" },
];

const requiredOutputs: Record<VisualMode, string[]> = {
  rectify: ["Rectify"],
  depth: ["Depth"],
  force: ["Force"],
  vectors: ["Marker2D", "Force"],
};

function RealtimeImage({ dataUrl, alt }: { dataUrl: string; alt: string }) {
  const imageRef = useRef<HTMLImageElement>(null);
  useEffect(() => {
    const separator = dataUrl.indexOf(",");
    if (separator < 0 || !imageRef.current) return;
    const mime = dataUrl.slice(5, separator).split(";")[0] || "image/jpeg";
    const binary = window.atob(dataUrl.slice(separator + 1));
    const bytes = new Uint8Array(binary.length);
    for (let index = 0; index < binary.length; index += 1) {
      bytes[index] = binary.charCodeAt(index);
    }
    const objectUrl = URL.createObjectURL(new Blob([bytes], { type: mime }));
    imageRef.current.src = objectUrl;
    return () => URL.revokeObjectURL(objectUrl);
  }, [dataUrl]);
  return <img ref={imageRef} alt={alt} decoding="async" draggable={false} />;
}

function SensorSurface({ sensor, mode, index }: { sensor?: SensorFrame; mode: VisualMode; index: number }) {
  const image = sensor?.images[mode];
  const outputRequested = requiredOutputs[mode].some((output) => sensor?.outputs.includes(output));
  return (
    <article className="sensor-surface">
      <header>
        <div>
          <span className="sensor-surface__side">{index === 0 ? "LEFT PALM" : "RIGHT PALM"}</span>
          <strong>{sensor?.sensor_id || `等待${index === 0 ? "左侧" : "右侧"}通道`}</strong>
        </div>
        <div className="sensor-surface__rate">
          <StatusDot state={sensor ? "online" : "offline"} />
          <span>{sensor ? `${sensor.fps.toFixed(1)} FPS` : "未连接"}</span>
        </div>
      </header>
      <div className="sensor-surface__viewport">
        {image ? (
          <RealtimeImage
            key={`${sensor?.sensor_id}-${mode}`}
            dataUrl={image}
            alt={`${sensor?.sensor_id || "触觉传感器"} ${mode} 图像`}
          />
        ) : (
          <div className="sensor-surface__empty">
            <CircleNotch size={28} />
            <span>
              {!sensor
                ? "正在等待触觉帧"
                : outputRequested
                  ? "已收到输出，正在生成画面"
                  : "当前会话未请求该推理输出"}
            </span>
          </div>
        )}
        {sensor && (
          <div className="sensor-surface__overlay">
            <span>FRAME {sensor.frame_seq}</span>
            <span>{sensor.age_ms.toFixed(1)} MS</span>
            <span>{sensor.backend.toUpperCase()}</span>
          </div>
        )}
      </div>
    </article>
  );
}

function SensorHistory({ sensor, points }: { sensor: SensorFrame; points: { time: number; values: number[] }[] }) {
  const [group, setGroup] = useState("force");
  const moment = group === "moment";
  return (
    <article className="sensor-history">
      <header>
        <div>
          <span>{sensor.sensor_id}</span>
          <strong>{moment ? "三轴合力矩" : "三轴合力"}</strong>
        </div>
        <Segmented value={group} options={historyModes} onChange={setGroup} />
      </header>
      <SignalChart
        points={points}
        indices={moment ? [3, 4, 5] : [0, 1, 2]}
        labels={moment ? ["Mx", "My", "Mz"] : ["Fx", "Fy", "Fz"]}
        height={172}
      />
    </article>
  );
}

export function MonitorPage() {
  const mode = useStudioStore((state) => state.visualMode);
  const setMode = useStudioStore((state) => state.setVisualMode);
  const sensors = useStudioStore((state) => state.sensors);
  const histories = useStudioStore((state) => state.histories);
  const tactileState = useStudioStore((state) => state.tactileState);
  const paused = useStudioStore((state) => state.paused);
  const recording = useStudioStore((state) => state.recording);
  const clearHistories = useStudioStore((state) => state.clearHistories);
  const primary = sensors[0];
  const resultant = primary?.force_resultant || [0, 0, 0, 0, 0, 0];
  const resultantMagnitude = useMemo(
    () => Math.sqrt(resultant.slice(0, 3).reduce((sum, value) => sum + value * value, 0)),
    [resultant],
  );
  const togglePause = () => void sendCommand("pause_tactile", { paused: !paused });
  const toggleRecord = () => void sendCommand(recording ? "record_stop" : "record_start");

  return (
    <motion.section className="workspace monitor-page" initial={{ opacity: 0, y: 8 }} animate={{ opacity: 1, y: 0 }}>
      <div className="monitor-actionbar">
        <div className="workspace-actions">
          <Button intent="ghost" icon={<Broom />} onClick={clearHistories}>清空曲线</Button>
          <Button intent="quiet" icon={paused ? <WaveSine /> : <Pause />} onClick={togglePause}>
            {paused ? "继续采集" : "暂停画面"}
          </Button>
          <Button intent={recording ? "danger" : "primary"} icon={<Record weight="fill" />} onClick={toggleRecord}>
            {recording ? "结束记录" : "记录样本"}
          </Button>
        </div>
      </div>

      <div className="monitor-grid">
        <div className="tactile-stage panel">
          <div className="panel-toolbar">
            <div className="panel-title">
              <span className="panel-title__icon"><ArrowsOutSimple size={18} /></span>
              <div><strong>双侧触觉标本台</strong><span>{tactileState === "online" ? "采集中" : tactileState}</span></div>
            </div>
            <Segmented value={mode} options={MODES} onChange={(value) => setMode(value as VisualMode)} />
          </div>
          <div className="sensor-pair">
            <SensorSurface sensor={sensors[0]} mode={mode} index={0} />
            <div className="sensor-pair__seam"><span /></div>
            <SensorSurface sensor={sensors[1]} mode={mode} index={1} />
          </div>
          <div className="stage-footer">
            <span><i /> 数据年龄 {primary ? `${primary.age_ms.toFixed(1)} ms` : "--"}</span>
            <span>推理 {primary?.backend?.toUpperCase() || "--"}</span>
            <span>{primary?.outputs.length || 0} 路输出</span>
          </div>
        </div>

        <aside className="force-inspector panel">
          <div className="inspector-head">
            <span className="eyebrow">RESULTANT</span>
            <strong>当前合力</strong>
          </div>
          <div className="force-orbit">
            <div className="force-orbit__rings" />
            <motion.div
              className="force-orbit__vector"
              animate={{ rotate: Math.atan2(resultant[1], resultant[0] || 0.001) * (180 / Math.PI), scaleX: Math.min(1.3, 0.6 + resultantMagnitude / 5) }}
            />
            <div className="force-orbit__value">
              <strong>{resultantMagnitude.toFixed(2)}</strong>
              <span>N</span>
            </div>
          </div>
          <div className="force-components">
            {forceLabels.map((label, index) => (
              <div key={label}>
                <span>{label}</span>
                <strong>{(resultant[index] || 0).toFixed(3)}</strong>
                <small>{index < 3 ? "N" : "Nm"}</small>
              </div>
            ))}
          </div>
          <div className="contact-reading">
            <span>接触判读</span>
            <strong>{resultantMagnitude > 0.35 ? "稳定接触" : "未接触"}</strong>
            <i style={{ width: `${Math.min(100, resultantMagnitude * 22)}%` }} />
          </div>
        </aside>

        <div className="force-history panel">
          <div className="panel-toolbar panel-toolbar--compact">
            <div className="panel-title"><span className="panel-title__icon"><WaveSine size={18} /></span><div><strong>双通道时间窗</strong><span>每个传感器独立曲线 · 最近 12 秒</span></div></div>
            <span className="live-chip"><i /> LIVE</span>
          </div>
          <div className={`sensor-history-grid ${sensors.length === 1 ? "is-single" : ""}`}>
            {sensors.map((sensor) => (
              <SensorHistory
                key={sensor.sensor_id}
                sensor={sensor}
                points={histories[sensor.sensor_id] || []}
              />
            ))}
            {!sensors.length && <div className="sensor-history-empty">等待左右传感器数据</div>}
          </div>
        </div>
      </div>
    </motion.section>
  );
}
