export type Workspace = "monitor" | "control" | "calibration" | "diagnostics";
export type VisualMode = "rectify" | "depth" | "force" | "vectors";
export type MechanismType = "rack_and_pinion" | "lead_screw";

export interface SensorFrame {
  sensor_id: string;
  frame_seq: number;
  age_ms: number;
  fps: number;
  backend: string;
  inference_error: string | null;
  outputs: string[];
  force_resultant: number[] | null;
  image_mode?: VisualMode | "none" | "all";
  images: Record<VisualMode, string | null>;
}

export interface MotorState {
  loop_alive?: boolean;
  mode?: string;
  state?: string;
  angle_rad?: number | null;
  opening_mm?: number | null;
  opening_pct?: number | null;
  velocity?: number | null;
  torque?: number | null;
  target_angle?: number | null;
  target_torque?: number | null;
  force_limit?: number | null;
  traj_done?: boolean;
  error?: number;
  t_mos?: number;
  t_rotor?: number;
  enabled?: boolean;
  calibrated?: boolean;
  mechanism?: MechanismType;
  angle_close?: number | null;
  angle_open?: number | null;
  stroke_mm?: number | null;
  parameters?: Record<string, number>;
}

export interface MotorRuntimeConfig {
  canId: number;
  masterId: number;
}

export interface MotorCommissioningState {
  phase: string;
  message: string;
  running: boolean;
  result: Record<string, unknown> | null;
}

export interface CalibrationRecord {
  calibration_id: string | null;
  created_at: string | null;
  path: string;
  mechanism: MechanismType | null;
  can_id: number;
  master_id: number;
  adapter_serial: string | null;
  legacy?: boolean;
}

export interface TactileCalibrationRecord {
  calibration_id: string | null;
  created_at: string | null;
  path: string;
  left_serial: string;
  right_serial: string;
  legacy?: boolean;
}

export interface TactileCalibrationState {
  phase: string;
  message: string;
  running: boolean;
  progress: number | null;
  result: Record<string, unknown> | null;
}

export interface LogEntry {
  id: string;
  time: number;
  level: "info" | "success" | "warning" | "error";
  message: string;
}

export interface HistoryPoint {
  time: number;
  values: number[];
}

export interface BackendEvent {
  type: string;
  time?: number;
  [key: string]: unknown;
}

export interface SourceOptions {
  mode: "observe" | "live" | "mock" | "replay";
  serials: string[];
  replays: string[];
  sensorCount: 1 | 2;
  inference: boolean;
}

export interface XenseDevice {
  serial_number: string;
  camera_id: string | number;
}
