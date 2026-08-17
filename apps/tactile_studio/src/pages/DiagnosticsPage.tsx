import {
  ArrowClockwise,
  CheckCircle,
  Cpu,
  Database,
  HardDrives,
  PlugsConnected,
  Sliders,
  Trash,
  WarningCircle,
} from "@phosphor-icons/react";
import { motion } from "motion/react";
import { Button, StatusDot } from "../components/ui";
import { useStudioStore } from "../store";

const formatTime = (value: number) =>
  new Intl.DateTimeFormat("zh-CN", { hour: "2-digit", minute: "2-digit", second: "2-digit" }).format(value * 1000);

export function DiagnosticsPage() {
  const {
    backendOnline,
    backendPython,
    tactileState,
    motorConnected,
    motorRuntimeError,
    sensors,
    motor,
    logs,
    clearLogs,
    setSourceDialogOpen,
  } = useStudioStore();
  const health = [
    { icon: <Cpu />, label: "Python 硬件引擎", value: backendOnline ? backendPython || "协议在线" : "未运行", online: backendOnline },
    { icon: <HardDrives />, label: "Xense 触觉通道", value: sensors.length ? `${sensors.length} 个通道 · ${tactileState}` : tactileState, online: tactileState === "online" || tactileState === "paused" },
    { icon: <PlugsConnected />, label: "DM4310 控制循环", value: motorRuntimeError ? "Python ABI 不兼容" : motorConnected ? `${motor.mode || "position"} · 200 Hz` : "未连接", online: motorConnected && Boolean(motor.loop_alive) },
    { icon: <Database />, label: "夹爪行程映射", value: motor.calibrated ? `${motor.stroke_mm?.toFixed(1) || "--"} mm` : "未标定", online: Boolean(motor.calibrated) },
  ];

  return (
    <motion.section className="workspace diagnostics-page" initial={{ opacity: 0, y: 8 }} animate={{ opacity: 1, y: 0 }}>
      <div className="workspace-heading">
        <div className="workspace-actions"><Button intent="primary" icon={<Sliders />} onClick={() => setSourceDialogOpen(true)}>配置数据源</Button></div>
      </div>

      <div className="diagnostics-layout">
        <div className="health-grid">
          {health.map((item) => (
            <article className="health-card panel" key={item.label}>
              <div className="health-card__icon">{item.icon}</div>
              <div><span>{item.label}</span><strong>{item.value}</strong></div>
              <StatusDot state={item.online ? "online" : "offline"} />
            </article>
          ))}
        </div>

        <div className="channel-details panel">
          <div className="panel-toolbar"><div className="panel-title"><span className="panel-title__icon"><HardDrives size={18} /></span><div><strong>通道明细</strong><span>输出契约与实时延迟</span></div></div></div>
          <div className="channel-list">
            {sensors.map((sensor) => (
              <article key={sensor.sensor_id}>
                <div className="channel-list__head"><div><StatusDot state={sensor.inference_error ? "warning" : "online"} /><strong>{sensor.sensor_id}</strong></div><span>{sensor.fps.toFixed(1)} FPS · {sensor.age_ms.toFixed(1)} ms</span></div>
                <div className="output-tags">{sensor.outputs.map((output) => <span key={output}>{output}</span>)}</div>
                <p>{sensor.inference_error ? `推理异常：${sensor.inference_error}` : `${sensor.backend.toUpperCase()} 推理后端工作正常`}</p>
              </article>
            ))}
            {!sensors.length && <div className="empty-state"><WarningCircle size={28} /><strong>没有可诊断的触觉通道</strong><span>检查 USB 连接或切换到显式模拟源。</span></div>}
          </div>
        </div>

        <div className="event-log panel">
          <div className="panel-toolbar"><div className="panel-title"><span className="panel-title__icon"><CheckCircle size={18} /></span><div><strong>最近事件</strong><span>{logs.length} 条 · 最新在前</span></div></div><Button intent="ghost" icon={<Trash />} onClick={clearLogs}>清空</Button></div>
          <div className="event-stream">
            {[...logs].reverse().map((entry) => (
              <article key={entry.id} className={`event event--${entry.level}`}>
                <time>{formatTime(entry.time)}</time><span className="event__marker" /><p>{entry.message}</p>
              </article>
            ))}
            {!logs.length && <div className="empty-state"><ArrowClockwise size={28} /><strong>事件流还是空的</strong><span>设备连接、命令结果与异常会在这里留下时间线。</span></div>}
          </div>
        </div>
      </div>
    </motion.section>
  );
}
