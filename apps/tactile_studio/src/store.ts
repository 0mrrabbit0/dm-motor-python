import { create } from "zustand";
import type {
  AdmittanceConfig,
  BackendEvent,
  CalibrationRecord,
  ForceControlCapability,
  ForceControlState,
  HistoryPoint,
  LogEntry,
  MotorAdapterInfo,
  MotorCommissioningState,
  MotorRuntimeConfig,
  MotorState,
  SensorFrame,
  SourceOptions,
  TactileCalibrationRecord,
  TactileCalibrationState,
  VisualMode,
  Workspace,
} from "./types";

interface StudioState {
  workspace: Workspace;
  visualMode: VisualMode;
  backendOnline: boolean;
  backendPython: string | null;
  motorRuntimeError: string | null;
  motorRuntimeConfig: MotorRuntimeConfig;
  motorAdapter: MotorAdapterInfo | null;
  motorCommissioning: MotorCommissioningState;
  tactileState: "starting" | "online" | "paused" | "fault" | "offline";
  motorConnected: boolean;
  paused: boolean;
  recording: boolean;
  sensors: SensorFrame[];
  histories: Record<string, HistoryPoint[]>;
  motor: MotorState;
  motorHistory: HistoryPoint[];
  forceControlCapability: ForceControlCapability;
  forceControl: ForceControlState;
  forceHistory: HistoryPoint[];
  admittanceConfig: AdmittanceConfig;
  logs: LogEntry[];
  toast: LogEntry | null;
  orientationRequested: boolean;
  calibrationPhase: string;
  calibrationDirectory: string | null;
  calibrationRecord: CalibrationRecord | null;
  tactileCalibrationDirectory: string | null;
  tactileCalibrationRecord: TactileCalibrationRecord | null;
  tactileCalibration: TactileCalibrationState;
  speedTestPhase: string;
  speedResult: Record<string, number> | null;
  sourceDialogOpen: boolean;
  sourceDialogPreferredMode: SourceOptions["mode"] | null;
  sourceOptions: SourceOptions;
  setWorkspace: (workspace: Workspace) => void;
  setVisualMode: (mode: VisualMode) => void;
  setSourceDialogOpen: (open: boolean, preferredMode?: SourceOptions["mode"]) => void;
  setSourceOptions: (options: SourceOptions) => void;
  clearHistories: () => void;
  clearLogs: () => void;
  dismissToast: () => void;
  handleEvent: (event: BackendEvent) => void;
}

let logSequence = 0;
const requestedMode = new URLSearchParams(window.location.search).get("mode");
const initialVisualMode: VisualMode = ["rectify", "depth", "force", "vectors"].includes(
  requestedMode || "",
)
  ? (requestedMode as VisualMode)
  : "rectify";

const logFromEvent = (event: BackendEvent): LogEntry => ({
  id: `${Date.now()}-${logSequence++}`,
  time: typeof event.time === "number" ? event.time : Date.now() / 1000,
  level: (event.level as LogEntry["level"]) || "info",
  message: String(event.message || "收到硬件事件"),
});

const actionName: Record<string, string> = {
  connect: "连接夹爪",
  disconnect: "断开夹爪",
  move_pct: "移动夹爪",
  move_mm: "移动夹爪",
  move_angle: "移动夹爪",
  open: "打开夹爪",
  close: "闭合夹爪",
  torque: "扭矩控制",
  force_limited_position: "力矩限幅位置控制",
  force_connect: "接管触觉力控",
  force_grasp: "开始恒力夹取",
  force_set_target: "更新目标力",
  force_configure_admittance: "更新导纳参数",
  force_release: "柔顺释放",
  force_stop: "停止恒力控制",
  force_disconnect: "断开触觉力控",
  stop: "保持当前位置",
  emergency: "立即停机",
  enable: "使能电机",
  disable: "禁用电机",
  calibrate: "夹爪标定",
  measure_speed: "空载速度测试",
  apply_parameters: "更新控制参数",
  commission_motor: "初始化新电机",
  calibrate_tactile: "触觉无接触标定",
  capture_tactile_calibration: "触觉响应采集",
  abort_tactile_calibration: "中止触觉标定",
};

const idleForceControl = (): ForceControlState => ({
  connected: false,
  lifecycle: "disabled",
  active: false,
  target_force_n: null,
  adaptive_force_n: null,
  actual_opening_pct: null,
  actual_opening_mm: null,
  close_speed_pct_s: 0,
  control_force_n: 0,
  left_force_n: 0,
  right_force_n: 0,
  left_contact_confidence: 0,
  right_contact_confidence: 0,
  left_contact: false,
  right_contact: false,
  force_error_n: null,
  slip_probability: 0,
  tactile_age_ms: null,
  pair_delta_ms: null,
  constraint_active: false,
  force_reached: false,
  direct_force_phase: "idle",
  torque_command_nm: 0,
  motor_torque_limit_nm: 0,
  actual_motor_torque_nm: 0,
  contact_cycle: 0,
  control_kind: "none",
  active_limit: null,
  terminal_reason: null,
  fault: null,
});

const defaultAdmittanceConfig = (): AdmittanceConfig => ({
  mass: 0.05,
  force_gain: 400,
  free_damping: 1,
  contact_damping: 10,
  force_rate_damping: 0.25,
  force_rate_filter_time: 0.04,
  max_close_speed: 60,
  max_open_speed: 30,
});

export const useStudioStore = create<StudioState>((set) => ({
  workspace: "monitor",
  visualMode: initialVisualMode,
  backendOnline: false,
  backendPython: null,
  motorRuntimeError: null,
  motorRuntimeConfig: { canId: 1, masterId: 17 },
  motorAdapter: null,
  motorCommissioning: {
    phase: "idle",
    message: "等待开始",
    running: false,
    result: null,
  },
  tactileState: "starting",
  motorConnected: false,
  paused: false,
  recording: false,
  sensors: [],
  histories: {},
  motor: {},
  motorHistory: [],
  forceControlCapability: { available: false, reason: "等待硬件引擎", config_path: null },
  forceControl: idleForceControl(),
  forceHistory: [],
  admittanceConfig: defaultAdmittanceConfig(),
  logs: [],
  toast: null,
  orientationRequested: false,
  calibrationPhase: "idle",
  calibrationDirectory: null,
  calibrationRecord: null,
  tactileCalibrationDirectory: null,
  tactileCalibrationRecord: null,
  tactileCalibration: {
    phase: "idle",
    message: "等待开始",
    running: false,
    progress: null,
    result: null,
  },
  speedTestPhase: "idle",
  speedResult: null,
  sourceDialogOpen: false,
  sourceDialogPreferredMode: null,
  sourceOptions: { mode: "observe", serials: [], replays: [], sensorCount: 2, inference: true },
  setWorkspace: (workspace) => set({ workspace }),
  setVisualMode: (visualMode) => set({ visualMode }),
  setSourceDialogOpen: (sourceDialogOpen, preferredMode) => set({
    sourceDialogOpen,
    sourceDialogPreferredMode: sourceDialogOpen ? preferredMode || null : null,
  }),
  setSourceOptions: (sourceOptions) => set({ sourceOptions }),
  clearHistories: () => set({ histories: {}, motorHistory: [], forceHistory: [] }),
  clearLogs: () => set({ logs: [] }),
  dismissToast: () => set({ toast: null }),
  handleEvent: (event) => {
    const now = typeof event.time === "number" ? event.time : Date.now() / 1000;
    if (event.type === "backend_ready") {
      const config = (event.config || {}) as Record<string, unknown>;
      const runtime = (config.motor_runtime || {}) as Record<string, unknown>;
      const forceCapability = config.force_control as ForceControlCapability | undefined;
      set({
        backendOnline: true,
        backendPython: runtime.python
          ? `${String(runtime.python)} · ${String(runtime.python_version || "")}`
          : null,
        motorRuntimeError: runtime.available === false ? String(runtime.error || "未知错误") : null,
        motorRuntimeConfig: {
          canId: Number(config.can_id ?? 1),
          masterId: Number(config.master_id ?? 17),
        },
        calibrationDirectory: config.calibration_directory
          ? String(config.calibration_directory)
          : null,
        calibrationRecord: (config.calibration_record as CalibrationRecord) || null,
        tactileCalibrationDirectory: config.tactile_calibration_directory
          ? String(config.tactile_calibration_directory)
          : null,
        tactileCalibrationRecord:
          (config.tactile_calibration_record as TactileCalibrationRecord) || null,
        forceControlCapability:
          forceCapability || {
            available: false,
            reason: "当前数据源不支持触觉力控",
            config_path: null,
          },
        admittanceConfig:
          forceCapability?.admittance || defaultAdmittanceConfig(),
      });
      return;
    }
    if (event.type === "backend_starting") {
      set({
        backendOnline: false,
        backendPython: null,
        motorRuntimeError: null,
        motorAdapter: null,
        motorCommissioning: {
          phase: "idle",
          message: "等待开始",
          running: false,
          result: null,
        },
        tactileCalibration: {
          phase: "idle",
          message: "等待开始",
          running: false,
          progress: null,
          result: null,
        },
        tactileState: "starting",
        sensors: [],
        histories: {},
        forceControlCapability: {
          available: false,
          reason: "正在连接硬件引擎",
          config_path: null,
        },
        forceControl: idleForceControl(),
        forceHistory: [],
        admittanceConfig: defaultAdmittanceConfig(),
      });
      return;
    }
    if (event.type === "backend_stopped" || event.type === "backend_exit") {
      set((current) => ({
        backendOnline: false,
        tactileState: "offline",
        motorConnected: false,
        motorAdapter: null,
        forceControl: idleForceControl(),
        motorCommissioning: current.motorCommissioning.running
          ? {
              phase: "failed",
              message: "硬件引擎已停止，初始化未完成",
              running: false,
              result: null,
            }
          : current.motorCommissioning,
      }));
      return;
    }
    if (event.type === "tactile_status") {
      const state = String(event.state || "offline") as StudioState["tactileState"];
      set({ tactileState: state, paused: state === "paused" });
      if (event.message) {
        const log = logFromEvent({ ...event, level: state === "fault" ? "error" : "info" });
        set((current) => ({ logs: [...current.logs.slice(-199), log], toast: log }));
      }
      return;
    }
    if (event.type === "tactile_frame") {
      const sensors = (event.sensors as SensorFrame[]) || [];
      set((current) => {
        const histories = { ...current.histories };
        for (const sensor of sensors) {
          if (sensor.force_resultant) {
            const previous = histories[sensor.sensor_id] || [];
            const latest = previous.at(-1);
            if (!latest || now - latest.time >= 1 / 20) {
              histories[sensor.sensor_id] = [
                ...previous,
                { time: now, values: sensor.force_resultant },
              ].filter((point) => now - point.time <= 12);
            }
          }
        }
        return { sensors, histories };
      });
      return;
    }
    if (event.type === "motor_connection") {
      const connected = Boolean(event.connected);
      set({
        motorConnected: connected,
        motorAdapter: connected
          ? {
              adapterType: String(event.adapter_type || "unknown"),
              adapterSerial: event.adapter_serial ? String(event.adapter_serial) : null,
              serialPort: event.serial_port ? String(event.serial_port) : null,
              canProfile: String(event.can_profile || "unknown"),
            }
          : null,
      });
      return;
    }
    if (event.type === "motor_commissioning") {
      set({
        motorCommissioning: {
          phase: String(event.phase || "idle"),
          message: String(event.message || ""),
          running: Boolean(event.running),
          result: (event.result as Record<string, unknown>) || null,
        },
      });
      return;
    }
    if (event.type === "motor_state") {
      const motor = (event.state as MotorState) || {};
      set((current) => ({
        motor,
        motorHistory: [
          ...current.motorHistory,
          {
            time: now,
            values: [motor.opening_pct || 0, motor.velocity || 0, motor.torque || 0],
          },
        ].filter((point) => now - point.time <= 12),
      }));
      return;
    }
    if (event.type === "force_control_connection") {
      set((current) => ({
        forceControl: {
          ...current.forceControl,
          connected: Boolean(event.connected),
        },
      }));
      return;
    }
    if (event.type === "force_control_capability") {
      const capability = event.capability as ForceControlCapability;
      set({
        forceControlCapability: capability,
        ...(capability.admittance
          ? { admittanceConfig: capability.admittance }
          : {}),
      });
      return;
    }
    if (event.type === "force_admittance_config") {
      set({ admittanceConfig: event.config as AdmittanceConfig });
      return;
    }
    if (event.type === "force_control_state") {
      const incoming = (event.state || {}) as Partial<ForceControlState>;
      set((current) => {
        const forceControl = { ...current.forceControl, ...incoming };
        const previous = current.forceHistory.at(-1);
        const shouldAppend = !previous || now - previous.time >= 1 / 20;
        return {
          forceControl,
          forceHistory: shouldAppend
            ? [
                ...current.forceHistory,
                {
                  time: now,
                  values: [
                    forceControl.control_force_n,
                    forceControl.target_force_n ?? 0,
                    forceControl.left_force_n,
                    forceControl.right_force_n,
                    forceControl.adaptive_force_n ?? forceControl.target_force_n ?? 0,
                    forceControl.slip_probability,
                  ],
                },
              ].filter((point) => now - point.time <= 12)
            : current.forceHistory,
        };
      });
      return;
    }
    if (event.type === "force_grasp_result") {
      const ok = Boolean(event.ok);
      const log: LogEntry = {
        id: `${Date.now()}-${logSequence++}`,
        time: now,
        level: ok ? "success" : "warning",
        message: ok
          ? "目标夹持力已建立，控制器继续保持恒力"
          : `恒力夹取结束：${String(event.message || "未达到目标")}`,
      };
      set((current) => ({
        logs: [...current.logs.slice(-199), log],
        toast: log,
      }));
      return;
    }
    if (event.type === "recording_status") {
      set({ recording: Boolean(event.active) });
      return;
    }
    if (event.type === "calibration_orientation_requested") {
      set({ orientationRequested: true, calibrationPhase: "confirming_orientation" });
      return;
    }
    if (event.type === "calibration_phase") {
      const update: Partial<StudioState> = {
        calibrationPhase: String(event.phase || "idle"),
      };
      if (event.record) update.calibrationRecord = event.record as CalibrationRecord;
      set(update);
      return;
    }
    if (event.type === "tactile_calibration_phase") {
      const result = (event.result as Record<string, unknown>) || null;
      const record = result?.record as TactileCalibrationRecord | undefined;
      set({
        tactileCalibration: {
          phase: String(event.phase || "idle"),
          message: String(event.message || ""),
          running: Boolean(event.running),
          progress: typeof event.progress === "number" ? event.progress : null,
          result,
        },
        ...(record ? { tactileCalibrationRecord: record } : {}),
      });
      return;
    }
    if (event.type === "speed_test_phase") {
      set({
        speedTestPhase: String(event.phase || "idle"),
        speedResult: (event.result as Record<string, number>) || undefined,
      });
      return;
    }
    if (event.type === "action_result") {
      const ok = Boolean(event.ok);
      const action = String(event.action || "action");
      const log: LogEntry = {
        id: `${Date.now()}-${logSequence++}`,
        time: now,
        level: ok ? "success" : "error",
        message: ok
          ? `${actionName[action] || action}已完成`
          : `${actionName[action] || action}失败：${String(event.message || "未知错误")}`,
      };
      const update: Partial<StudioState> = { toast: log };
      if (action === "commission_motor" && !ok) {
        update.motorCommissioning = {
          phase: "failed",
          message: String(event.message || "未知错误"),
          running: false,
          result: null,
        };
      }
      if (action === "calibrate" && ok) {
        update.calibrationPhase = "complete";
        const result = (event.result || {}) as Record<string, unknown>;
        if (result.calibration_record) {
          update.calibrationRecord = result.calibration_record as CalibrationRecord;
        }
      }
      if (action === "measure_speed" && ok && event.result) {
        update.speedResult = event.result as Record<string, number>;
        update.speedTestPhase = "complete";
      }
      set((current) => ({ ...update, logs: [...current.logs.slice(-199), log] }));
      return;
    }
    if (event.type === "log") {
      const log = logFromEvent(event);
      set((current) => ({
        logs: [...current.logs.slice(-199), log],
        toast: log.level === "error" ? log : current.toast,
      }));
    }
  },
}));
