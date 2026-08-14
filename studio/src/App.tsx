import {
  ArrowsClockwise,
  Bug,
  CaretRight,
  CircleHalf,
  Crosshair,
  FilmStrip,
  FloppyDisk,
  GearSix,
  HandGrabbing,
  Minus,
  Pulse,
  Record,
  SlidersHorizontal,
  Stop,
  Wrench,
  X,
} from "@phosphor-icons/react";
import { AnimatePresence, motion } from "motion/react";
import { useCallback, useEffect, useState } from "react";
import { toPng } from "html-to-image";
import {
  isTauri,
  listenBackend,
  saveSnapshot,
  sendCommand,
  spawnBackend,
  startBrowserPreview,
} from "./bridge";
import { Button, Field, IconButton, Modal, StatusDot, Toggle, cx } from "./components/ui";
import { CalibrationPage } from "./pages/CalibrationPage";
import { ControlPage } from "./pages/ControlPage";
import { DiagnosticsPage } from "./pages/DiagnosticsPage";
import { MonitorPage } from "./pages/MonitorPage";
import { useStudioStore } from "./store";
import type { SourceOptions, Workspace } from "./types";

const workspaces: Array<{
  id: Workspace;
  label: string;
  caption: string;
  icon: typeof Pulse;
}> = [
  { id: "monitor", label: "触觉场", caption: "双侧实时感知", icon: Pulse },
  { id: "control", label: "夹爪控制", caption: "位置与力控制", icon: HandGrabbing },
  { id: "calibration", label: "机械标定", caption: "行程与速度", icon: Wrench },
  { id: "diagnostics", label: "系统诊断", caption: "链路与事件", icon: Bug },
];

function WindowControls() {
  const callWindow = async (action: "minimize" | "maximize" | "close") => {
    if (!isTauri()) return;
    const { getCurrentWindow } = await import("@tauri-apps/api/window");
    const window = getCurrentWindow();
    if (action === "minimize") await window.minimize();
    if (action === "maximize") await window.toggleMaximize();
    if (action === "close") await window.close();
  };
  return (
    <div className="window-controls">
      <button aria-label="最小化窗口" onClick={() => void callWindow("minimize")}><Minus /></button>
      <button aria-label="最大化窗口" onClick={() => void callWindow("maximize")}><span className="maximize-icon" /></button>
      <button aria-label="关闭窗口" onClick={() => void callWindow("close")}><X /></button>
    </div>
  );
}

function SourceDialog() {
  const sourceDialogOpen = useStudioStore((state) => state.sourceDialogOpen);
  const setSourceDialogOpen = useStudioStore((state) => state.setSourceDialogOpen);
  const sourceOptions = useStudioStore((state) => state.sourceOptions);
  const setSourceOptions = useStudioStore((state) => state.setSourceOptions);
  const [draft, setDraft] = useState<SourceOptions>(sourceOptions);
  useEffect(() => setDraft(sourceOptions), [sourceOptions, sourceDialogOpen]);
  const canApply = draft.mode !== "replay" || draft.replays.some((path) => path.trim());
  const apply = async () => {
    setSourceOptions(draft);
    setSourceDialogOpen(false);
    if (isTauri()) await spawnBackend(draft);
  };
  return (
    <Modal
      open={sourceDialogOpen}
      onOpenChange={setSourceDialogOpen}
      title="配置触觉数据源"
      description="重启 Python 硬件引擎并建立新的采集会话。"
      footer={<><Button intent="ghost" onClick={() => setSourceDialogOpen(false)}>取消</Button><Button intent="primary" icon={<ArrowsClockwise />} disabled={!canApply} onClick={() => void apply()}>重新连接</Button></>}
    >
      <div className="source-mode">
        <button className={cx(draft.mode === "live" && "is-selected")} onClick={() => setDraft({ ...draft, mode: "live" })}><Crosshair size={24} /><span><strong>实时硬件</strong><small>自动检测或指定一到两个序列号</small></span></button>
        <button className={cx(draft.mode === "mock" && "is-selected")} onClick={() => setDraft({ ...draft, mode: "mock" })}><SlidersHorizontal size={24} /><span><strong>确定性模拟</strong><small>无需硬件，用于界面与流程验证</small></span></button>
        <button className={cx(draft.mode === "replay" && "is-selected")} onClick={() => setDraft({ ...draft, mode: "replay" })}><FilmStrip size={24} /><span><strong>记录回放</strong><small>载入一个或两个样本目录</small></span></button>
      </div>
      {draft.mode === "live" ? (
        <div className="source-fields">
          <Field label="左侧 Xense 序列号" placeholder="留空自动检测" value={draft.serials[0] || ""} onChange={(event) => setDraft({ ...draft, serials: [event.target.value, draft.serials[1] || ""] })} />
          <Field label="右侧 Xense 序列号" placeholder="可选" value={draft.serials[1] || ""} onChange={(event) => setDraft({ ...draft, serials: [draft.serials[0] || "", event.target.value] })} />
        </div>
      ) : draft.mode === "mock" ? (
        <div className="sensor-count"><span>模拟通道数</span><div><button className={cx(draft.sensorCount === 1 && "is-selected")} onClick={() => setDraft({ ...draft, sensorCount: 1 })}>1</button><button className={cx(draft.sensorCount === 2 && "is-selected")} onClick={() => setDraft({ ...draft, sensorCount: 2 })}>2</button></div></div>
      ) : (
        <div className="source-fields">
          <Field label="第一路记录目录" placeholder="diag_data/xense_left" value={draft.replays[0] || ""} onChange={(event) => setDraft({ ...draft, replays: [event.target.value, draft.replays[1] || ""] })} />
          <Field label="第二路记录目录" placeholder="可选" value={draft.replays[1] || ""} onChange={(event) => setDraft({ ...draft, replays: [draft.replays[0] || "", event.target.value] })} />
        </div>
      )}
      <Toggle checked={draft.inference} onCheckedChange={(inference) => setDraft({ ...draft, inference })} label="请求深度、力场与矢量推理输出" />
    </Modal>
  );
}

function OrientationDialog() {
  const requested = useStudioStore((state) => state.orientationRequested);
  const answer = (limitBIsOpen: boolean) => {
    useStudioStore.setState({ orientationRequested: false });
    void sendCommand("calibration_orientation", { limit_b_is_open: limitBIsOpen });
  };
  return (
    <Modal open={requested} onOpenChange={() => undefined} title="观察夹爪当前姿态" description="电机已经停在 Limit B。请以眼前的机械状态为准。">
      <div className="orientation-choice">
        <button onClick={() => answer(true)}><span className="orientation-jaws orientation-jaws--open" /><strong>当前完全打开</strong><small>Limit B 是打开端</small></button>
        <button onClick={() => answer(false)}><span className="orientation-jaws orientation-jaws--closed" /><strong>当前完全闭合</strong><small>Limit B 是闭合端</small></button>
      </div>
    </Modal>
  );
}

function Toast() {
  const toast = useStudioStore((state) => state.toast);
  const dismissToast = useStudioStore((state) => state.dismissToast);
  useEffect(() => {
    if (!toast) return;
    const timeout = window.setTimeout(dismissToast, 4200);
    return () => window.clearTimeout(timeout);
  }, [dismissToast, toast]);
  return (
    <AnimatePresence>
      {toast && (
        <motion.button className={`toast toast--${toast.level}`} initial={{ opacity: 0, y: 18, scale: 0.97 }} animate={{ opacity: 1, y: 0, scale: 1 }} exit={{ opacity: 0, y: 10 }} onClick={dismissToast}>
          <span>{toast.level === "error" ? "需要处理" : "操作反馈"}</span><strong>{toast.message}</strong>
        </motion.button>
      )}
    </AnimatePresence>
  );
}

export default function App() {
  const workspace = useStudioStore((state) => state.workspace);
  const setWorkspace = useStudioStore((state) => state.setWorkspace);
  const visualMode = useStudioStore((state) => state.visualMode);
  const handleEvent = useStudioStore((state) => state.handleEvent);
  const backendOnline = useStudioStore((state) => state.backendOnline);
  const tactileState = useStudioStore((state) => state.tactileState);
  const motorConnected = useStudioStore((state) => state.motorConnected);
  const sensorCount = useStudioStore((state) => state.sensors.length);
  const recording = useStudioStore((state) => state.recording);
  const paused = useStudioStore((state) => state.paused);
  const setSourceDialogOpen = useStudioStore((state) => state.setSourceDialogOpen);
  const [dark, setDark] = useState(() => localStorage.getItem("dm-studio-theme") === "dark");
  useEffect(() => {
    document.documentElement.dataset.theme = dark ? "dark" : "light";
    localStorage.setItem("dm-studio-theme", dark ? "dark" : "light");
  }, [dark]);
  useEffect(() => {
    if (!isTauri()) {
      const previewPage = new URLSearchParams(window.location.search).get("page") as Workspace | null;
      if (previewPage && workspaces.some((item) => item.id === previewPage)) setWorkspace(previewPage);
      return startBrowserPreview(handleEvent);
    }
    let unlisten: (() => void) | undefined;
    void listenBackend(handleEvent).then((dispose) => {
      unlisten = dispose;
      void spawnBackend(useStudioStore.getState().sourceOptions).catch((error) =>
        handleEvent({ type: "log", level: "error", message: String(error) }),
      );
    });
    return () => unlisten?.();
  }, [handleEvent, setWorkspace]);

  useEffect(() => {
    if (!isTauri() || !backendOnline) return;
    void sendCommand("set_visual_mode", {
      mode: workspace === "monitor" ? visualMode : null,
    }).catch((error) =>
      handleEvent({ type: "log", level: "error", message: `切换可视化模式失败：${String(error)}` }),
    );
  }, [backendOnline, handleEvent, visualMode, workspace]);

  const capture = useCallback(async () => {
    const element = document.getElementById("app-shell");
    if (!element) return;
    try {
      const dataUrl = await toPng(element, { pixelRatio: 1.35, cacheBust: true });
      let message = "截图已生成";
      if (isTauri()) {
        message = `截图已保存：${await saveSnapshot(dataUrl)}`;
      } else {
        const link = document.createElement("a");
        link.download = `dm-tactile-studio-${Date.now()}.png`;
        link.href = dataUrl;
        link.click();
      }
      handleEvent({ type: "log", level: "success", message });
    } catch (error) {
      handleEvent({ type: "log", level: "error", message: `截图失败：${String(error)}` });
    }
  }, [handleEvent]);

  useEffect(() => {
    const onKeyDown = (event: KeyboardEvent) => {
      const target = event.target as HTMLElement;
      if (["INPUT", "TEXTAREA", "SELECT"].includes(target.tagName)) return;
      if (event.ctrlKey && event.shiftKey && event.code === "Space") {
        event.preventDefault();
        void sendCommand("emergency");
      } else if (event.ctrlKey && event.key.toLowerCase() === "s") {
        event.preventDefault();
        void capture();
      } else if (event.code === "Space") {
        event.preventDefault();
        void sendCommand("pause_tactile", { paused: !paused });
      }
    };
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [capture, paused]);

  const ActivePage = workspace === "monitor" ? MonitorPage : workspace === "control" ? ControlPage : workspace === "calibration" ? CalibrationPage : DiagnosticsPage;
  return (
    <div id="app-shell" className="app-shell">
      <div className="titlebar" data-tauri-drag-region>
        <div className="titlebar__brand" data-tauri-drag-region><span className="brand-mark"><i /><i /></span><strong>DM Tactile</strong><small>STUDIO</small></div>
        <div className="titlebar__status" data-tauri-drag-region>
          <span><StatusDot state={tactileState === "online" || tactileState === "paused" ? "online" : tactileState === "fault" ? "warning" : "offline"} />{sensorCount ? `${sensorCount}× Xense` : "Xense 离线"}</span>
          <i />
          <span><StatusDot state={motorConnected ? "online" : "offline"} />{motorConnected ? "DM4310 在线" : "夹爪未连接"}</span>
        </div>
        <div className="titlebar__tools">
          <IconButton label="截取应用画面 (Ctrl+S)" onClick={() => void capture()}><FloppyDisk /></IconButton>
          <IconButton label={dark ? "切换浅色外观" : "切换深色外观"} onClick={() => setDark((value) => !value)}><CircleHalf /></IconButton>
          <IconButton label="配置数据源" onClick={() => setSourceDialogOpen(true)}><GearSix /></IconButton>
          <WindowControls />
        </div>
      </div>

      <aside className="navigation">
        <div className="navigation__context"><span>工作台</span><strong>{workspaces.find((item) => item.id === workspace)?.label}</strong></div>
        <nav aria-label="主要工作区">
          {workspaces.map((item) => {
            const Icon = item.icon;
            return <button key={item.id} className={cx(workspace === item.id && "is-active")} onClick={() => setWorkspace(item.id)}><span className="nav-icon"><Icon size={21} weight={workspace === item.id ? "fill" : "regular"} /></span><span><strong>{item.label}</strong><small>{item.caption}</small></span><CaretRight className="nav-caret" /></button>;
          })}
        </nav>
        <div className="navigation__footer">
          <button className={cx("record-state", recording && "is-recording")} onClick={() => void sendCommand(recording ? "record_stop" : "record_start")}><Record weight="fill" /><span><strong>{recording ? "正在记录" : "样本记录"}</strong><small>{recording ? "单击结束当前会话" : "保存完整触觉帧"}</small></span></button>
          <button className="emergency-button" onClick={() => void sendCommand("emergency")}><Stop weight="fill" /><span><strong>立即停机</strong><small>Ctrl ⇧ Space</small></span></button>
        </div>
      </aside>

      <main className="content"><AnimatePresence mode="wait"><ActivePage key={workspace} /></AnimatePresence></main>
      <SourceDialog />
      <OrientationDialog />
      <Toast />
    </div>
  );
}
