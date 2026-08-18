export type Workspace = "monitor" | "control" | "force" | "calibration" | "diagnostics";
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

export interface MotorAdapterInfo {
  adapterType: "usb2can" | "usb2fdcan" | string;
  adapterSerial: string | null;
  serialPort: string | null;
  canProfile: string;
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

export interface ForceControlCapability {
  available: boolean;
  reason: string | null;
  config_path: string | null;
  max_force_n?: number;
  max_open_speed_pct_s?: number;
  admittance?: AdmittanceConfig;
  admittance_profiles?: Record<string, AdmittanceConfig>;
}

export interface AdmittanceConfig {
  mass: number;
  force_gain: number;
  free_damping: number;
  contact_damping: number;
  force_rate_damping: number;
  force_rate_filter_time: number;
  max_close_speed: number;
  max_open_speed: number;
}

export interface ForceControlState {
  connected: boolean;
  lifecycle: "disabled" | "active" | "releasing" | "fault" | string;
  active: boolean;
  target_force_n: number | null;
  adaptive_force_n: number | null;
  actual_opening_pct: number | null;
  actual_opening_mm: number | null;
  close_speed_pct_s: number;
  control_force_n: number;
  left_force_n: number;
  right_force_n: number;
  left_contact_confidence: number;
  right_contact_confidence: number;
  left_contact: boolean;
  right_contact: boolean;
  force_error_n: number | null;
  slip_probability: number;
  tactile_age_ms: number | null;
  pair_delta_ms: number | null;
  constraint_active: boolean;
  force_reached: boolean;
  direct_force_phase: string;
  torque_command_nm: number;
  motor_torque_limit_nm: number;
  actual_motor_torque_nm: number;
  contact_cycle: number;
  control_kind: string;
  active_limit: string | null;
  terminal_reason: string | null;
  fault: string | null;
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
