import { invoke } from "@tauri-apps/api/core";
import { listen, type UnlistenFn } from "@tauri-apps/api/event";
import type { BackendEvent, SourceOptions, VisualMode, XenseDevice } from "./types";

export const isTauri = () => "__TAURI_INTERNALS__" in window;

export const sourceArguments = (options: SourceOptions): string[] => {
  const args: string[] = [];
  if (options.mode === "observe") {
    args.push("--observe");
  } else if (options.mode === "mock") {
    args.push("--mock", "--mock-sensors", String(options.sensorCount));
  } else if (options.mode === "replay") {
    for (const directory of options.replays.map((item) => item.trim()).filter(Boolean)) {
      args.push("--replay", directory);
    }
  } else {
    args.push("--direct");
    for (const serial of options.serials.map((item) => item.trim()).filter(Boolean)) {
      args.push("--serial", serial);
    }
  }
  if (options.mode !== "observe") {
    args.push(options.inference ? "--inference" : "--raw");
  }
  return args;
};

export const spawnBackend = (options?: SourceOptions) =>
  invoke("spawn_backend", { options: options ? sourceArguments(options) : [] });

export const scanTactileSensors = (): Promise<XenseDevice[]> =>
  invoke("scan_tactile_sensors");

export const sendCommand = (
  action: string,
  arguments_: Record<string, unknown> = {},
) =>
  invoke("send_backend", {
    command: {
      action,
      arguments: arguments_,
      request_id: `${Date.now()}-${Math.random().toString(16).slice(2)}`,
    },
  });

export const listenBackend = async (
  handler: (event: BackendEvent) => void,
): Promise<UnlistenFn> => {
  // Hardware and Python are both latest-frame pipelines. Keep that property at
  // the WebView boundary too: if painting falls behind briefly, an old camera
  // frame must not build a queue that keeps the UI permanently delayed.
  let latestTactileFrame: BackendEvent | null = null;
  let paintRequest: number | null = null;
  const unlisten = await listen<BackendEvent>("studio://event", (event) => {
    if (event.payload.type !== "tactile_frame") {
      handler(event.payload);
      return;
    }
    latestTactileFrame = event.payload;
    if (paintRequest !== null) return;
    paintRequest = window.requestAnimationFrame(() => {
      paintRequest = null;
      const latest = latestTactileFrame;
      latestTactileFrame = null;
      if (latest) handler(latest);
    });
  });
  return () => {
    unlisten();
    if (paintRequest !== null) window.cancelAnimationFrame(paintRequest);
    paintRequest = null;
    latestTactileFrame = null;
  };
};

export const saveSnapshot = (dataUrl: string): Promise<string> =>
  invoke("save_snapshot", { dataUrl });

const demoImage = (side: number, mode: VisualMode, phase: number): string => {
  const canvas = document.createElement("canvas");
  canvas.width = 760;
  canvas.height = 460;
  const context = canvas.getContext("2d")!;
  const gradient = context.createRadialGradient(
    360 + Math.sin(phase + side) * 90,
    220,
    18,
    380,
    230,
    430,
  );
  const palettes: Record<VisualMode, [string, string, string]> = {
    rectify: ["#d8a48f", "#8b9d83", "#353d2f"],
    depth: ["#f0c987", "#6d8f7d", "#263b34"],
    force: ["#d87955", "#d4b895", "#38442f"],
    vectors: ["#c9c49a", "#82906d", "#30372c"],
  };
  const [inner, middle, outer] = palettes[mode];
  gradient.addColorStop(0, inner);
  gradient.addColorStop(0.32, middle);
  gradient.addColorStop(1, outer);
  context.fillStyle = gradient;
  context.fillRect(0, 0, canvas.width, canvas.height);
  context.globalAlpha = 0.2;
  context.strokeStyle = "#f4eddf";
  context.lineWidth = 1;
  for (let x = 28; x < canvas.width; x += 34) {
    for (let y = 26; y < canvas.height; y += 34) {
      context.beginPath();
      context.arc(x + Math.sin(phase + y) * 2, y, 1.5, 0, Math.PI * 2);
      context.stroke();
    }
  }
  context.globalAlpha = 1;
  if (mode === "vectors") {
    const drawArrow = (x: number, y: number, dx: number, dy: number) => {
      const endX = x + dx;
      const endY = y + dy;
      const angle = Math.atan2(dy, dx);
      context.beginPath();
      context.moveTo(x, y);
      context.lineTo(endX, endY);
      context.moveTo(endX, endY);
      context.lineTo(endX - 7 * Math.cos(angle - Math.PI / 6), endY - 7 * Math.sin(angle - Math.PI / 6));
      context.moveTo(endX, endY);
      context.lineTo(endX - 7 * Math.cos(angle + Math.PI / 6), endY - 7 * Math.sin(angle + Math.PI / 6));
      context.stroke();
    };
    context.lineCap = "round";
    context.lineJoin = "round";
    for (let x = 48; x < canvas.width - 30; x += 68) {
      for (let y = 45; y < canvas.height - 25; y += 68) {
        const dx = 14 + Math.sin(phase + x * 0.012 + side) * 7;
        const dy = Math.cos(phase * 0.8 + y * 0.014 + side) * 11;
        context.strokeStyle = "#222a1f";
        context.lineWidth = 6;
        drawArrow(x, y, dx, dy);
        context.strokeStyle = "#fada48";
        context.lineWidth = 2.4;
        drawArrow(x, y, dx, dy);
      }
    }
  }
  return canvas.toDataURL("image/jpeg", 0.78);
};

export const startBrowserPreview = (handler: (event: BackendEvent) => void) => {
  let frame = 0;
  handler({
    type: "backend_ready",
    time: Date.now() / 1000,
    config: {
      tactile_source: "direct",
      tactile_config_path: "/preview/calibrations/tactile-active.json",
      force_control: {
        available: true,
        reason: null,
        config_path: "/preview/calibrations/tactile-active.json",
        max_force_n: 0.8,
        max_open_speed_pct_s: 30,
        admittance: {
          mass: 0.05,
          force_gain: 400,
          free_damping: 1,
          contact_damping: 10,
          force_rate_damping: 0.25,
          force_rate_filter_time: 0.04,
          max_close_speed: 60,
          max_open_speed: 30,
        },
        admittance_profiles: {
          default: { mass: 0.05, force_gain: 400, free_damping: 1, contact_damping: 10, force_rate_damping: 0.25, force_rate_filter_time: 0.04, max_close_speed: 60, max_open_speed: 30 },
          delicate: { mass: 0.06, force_gain: 250, free_damping: 1.5, contact_damping: 14, force_rate_damping: 0.35, force_rate_filter_time: 0.05, max_close_speed: 35, max_open_speed: 20 },
          tweezer: { mass: 0.05, force_gain: 320, free_damping: 1, contact_damping: 14, force_rate_damping: 0.4, force_rate_filter_time: 0.04, max_close_speed: 50, max_open_speed: 25 },
        },
      },
      motor_runtime: { available: true, python: "browser-preview", python_version: "3.10" },
    },
  });
  handler({
    type: "tactile_status",
    time: Date.now() / 1000,
    state: "online",
    sensors: ["XENSE-L · 模拟", "XENSE-R · 模拟"],
  });
  handler({ type: "motor_connection", time: Date.now() / 1000, connected: true });
  const timer = window.setInterval(() => {
    const time = Date.now() / 1000;
    const phase = frame / 18;
    handler({
      type: "tactile_frame",
      time,
      sensors: [0, 1].map((side) => ({
        sensor_id: side === 0 ? "XENSE-L · 模拟" : "XENSE-R · 模拟",
        frame_seq: frame,
        age_ms: 3.4 + side,
        fps: 29.8 - side * 0.2,
        backend: "cuda",
        inference_error: null,
        outputs: ["Rectify", "Depth", "Marker2D", "Force", "ForceResultant"],
        force_resultant: [
          0.12 + Math.sin(phase + side) * 0.06,
          Math.cos(phase * 0.7 + side) * 0.08,
          2.4 + Math.sin(phase * 0.5 + side) * 0.5,
          0.02,
          -0.01,
          0.03,
        ],
        images: Object.fromEntries(
          (["rectify", "depth", "force", "vectors"] as VisualMode[]).map((mode) => [
            mode,
            demoImage(side, mode, phase),
          ]),
        ),
      })),
    });
    handler({
      type: "motor_state",
      time,
      state: {
        loop_alive: true,
        mode: "position",
        state: "tracking",
        angle_rad: 2.8 + Math.sin(phase * 0.45) * 0.25,
        opening_mm: 42 + Math.sin(phase * 0.45) * 5,
        opening_pct: 60 + Math.sin(phase * 0.45) * 8,
        velocity: Math.cos(phase * 0.45) * 0.16,
        torque: 0.28 + Math.sin(phase * 0.8) * 0.06,
        target_angle: 3.1,
        traj_done: false,
        error: 1,
        t_mos: 36,
        t_rotor: 39,
        enabled: true,
        calibrated: true,
        mechanism: "rack_and_pinion",
        angle_close: 0,
        angle_open: 4.76,
        stroke_mm: 70,
        parameters: {
          kp_track: 5,
          kd_track: 2,
          kp_hold: 2,
          kd_hold: 1.5,
          tau_friction: 0.3,
          move_duration: 1,
          tau_safety: 3,
        },
      },
    });
    const force = 0.3 + Math.sin(phase * 0.85) * 0.018;
    const leftForce = force + Math.sin(phase * 0.55) * 0.012;
    const rightForce = force - Math.sin(phase * 0.55) * 0.012;
    handler({
      type: "force_control_state",
      time,
      state: {
        connected: true,
        lifecycle: "active",
        active: true,
        target_force_n: 0.3,
        adaptive_force_n: 0.3,
        actual_opening_pct: 54.7 + Math.sin(phase * 0.35) * 0.5,
        actual_opening_mm: 38.3,
        close_speed_pct_s: Math.cos(phase * 0.35) * 0.18,
        control_force_n: force,
        left_force_n: leftForce,
        right_force_n: rightForce,
        left_contact_confidence: 0.97,
        right_contact_confidence: 0.96,
        left_contact: true,
        right_contact: true,
        force_error_n: 0.3 - force,
        slip_probability: 0.08 + Math.max(0, Math.sin(phase * 0.4)) * 0.05,
        tactile_age_ms: 4.1,
        pair_delta_ms: 1.2,
        constraint_active: false,
        force_reached: true,
        direct_force_phase: "continuous_admittance",
        torque_command_nm: 0.12,
        motor_torque_limit_nm: 0.4,
        actual_motor_torque_nm: 0.11,
        contact_cycle: 1,
        control_kind: "continuous_admittance",
        active_limit: null,
        terminal_reason: null,
        fault: null,
      },
    });
    frame += 1;
  }, 240);
  return () => window.clearInterval(timer);
};
