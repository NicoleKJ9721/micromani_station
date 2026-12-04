// 与 web_gateway（hwlib/micromani_hw/web/gateway.py）的 JSON 契约。字段名与 micromani_msgs 一致。

export type HwSide = "hw_left" | "hw_right";
export type OperatorSide = "left" | "right";

export interface ArmConfig {
  axis_map: number[];
  axis_sign: number[];
  enabled_axes: boolean[];
  soft_min: number[];
  soft_max: number[];
}

export interface CameraInfo {
  connected: boolean;                        // sides.yaml 里 device 非空
  device: string;
  width: number;
  height: number;
  fps: number;
  record: boolean;
}

export interface CameraState extends Fresh {
  key: string;
  device: string;
  online: boolean;
  record: boolean;
  width: number;
  height: number;
  fps_target: number;
  fps: number;
  frame_age_s: number;
  frames: number;
  reconnects: number;
  error: string;
}

export interface ForceStatus extends Fresh {
  side: string;
  port: string;
  connected: boolean;
  sample_hz: number;
  sample_age_s: number;
  valid_frames: number;
  crc_errors: number;
  non_finite_frames: number;
  resync_bytes: number;
  tare_bias: number[];
  tared: number[];
  tare_active: boolean;
  tare_message: string;
  error: string;
}

export interface StationConfig {
  contract: string;
  operator_to_hw: Record<OperatorSide, HwSide>;
  axis_names: string[];
  axis_units: string[];
  arms: Record<HwSide, ArmConfig>;
  gripper_max_mm: number;
  following_error_limit: number[] | null;   // 物理轴序，与 safety_supervisor 一致
  force_warn: number[];                      // Fx Fy Fz（mN）Mx My Mz（mN·m）报警阈值，按通道比较绝对值
  cameras: string[];
  camera_info: Record<string, CameraInfo>;
  recording_available: boolean;
  manual: { max_step: number[]; default_speed: number[]; max_speed: number[] } | null;   // 手动面板（B-30），语义轴序
}

export interface Fresh {
  age_s: number;
}

export interface SafetyState extends Fresh {
  state: number;
  state_name: string;
  active_faults: string[];
  last_estop_source: string;
}

export interface ArmState extends Fresh {
  online: boolean;
  cmd_pos: number[];
  enc_pos: (number | null)[];
  following_error: (number | null)[];
  axis_running: boolean[];
  group_running: boolean;
  watchdog_holding: boolean;
  fault_code: number;
  fault_text: string;
  loop_rate_hz: number;
}

export interface GripperState extends Fresh {
  online: boolean;
  initialized: boolean;
  enabled: boolean;
  disable_latched: boolean;
  watchdog_holding: boolean;
  opening_mm: number;
  grip_state: number;
  force_percent: number;
  current_raw: number;
  temperature_c: number;
  thermal_state: number;
  error_code: number;
  error_text: string;
  fault_text: string;
  loop_rate_hz: number;
}

export interface TeleopState extends Fresh {
  gear: number;
  clutch_engaged: boolean[];
  rotation_enabled: boolean[];
  gripper_synced: boolean[];
  blocker: string[];
  rate_hz: number;
}

export interface XrController {
  tracked: boolean;
  trigger: number;
  grip: number;
  joystick: number[];
  primary_button: boolean;
  secondary_button: boolean;
}

export interface XrState extends Fresh {
  connected: boolean;
  battery_percent: number;
  left: XrController;
  right: XrController;
}

export interface ForceState extends Fresh {
  values: number[];                          // Fx Fy Fz（mN）Mx My Mz（mN·m）
}

export interface RecorderState extends Fresh {
  state: number;                             // 0 IDLE 1 RECORDING 2 PENDING 3 ERROR
  state_name: "IDLE" | "RECORDING" | "PENDING" | "ERROR";
  message: string;
  writer_ready: boolean;
  dataset_root: string;
  dataset: string;
  task: string;
  frames: number;
  elapsed_s: number;
  measured_fps: number;
  alignment_exceptions: number;
  force_alarm_frames: number;
  saved_episodes: number;
  total_frames: number;
}

export interface StationEvent {
  t: number;
  level: "info" | "warn" | "error";
  text: string;
}

export interface Snapshot {
  t: number;
  safety: SafetyState | null;
  arms: Partial<Record<HwSide, ArmState | null>>;
  grippers: Partial<Record<HwSide, GripperState | null>>;
  grip_cmd: Partial<Record<HwSide, ({ opening_mm: number } & Fresh) | null>>;
  force: Partial<Record<HwSide, ForceState | null>>;
  teleop: TeleopState | null;
  xr: XrState | null;
  recorder?: RecorderState | null;
  cameras?: Record<string, CameraState | null>;
  force_status?: Record<string, ForceStatus | null>;
  events: StationEvent[];
}

export interface ActionResult {
  success: boolean;
  message: string;
}

// SafetyStatus.msg
export const S = { OFFLINE: 0, READY: 1, ARMED: 2, TELEOP: 3, RECORDING: 4, ESTOP_LATCHED: 5 } as const;
export const STATE_LABEL: Record<number, string> = {
  0: "设备未就绪",
  1: "就绪",
  2: "已使能",
  3: "遥操作中",
  4: "录制中",
  5: "急停锁存",
};
export const GEAR_LABEL = ["粗档", "中档", "精档"];
export const GRIP_LABEL: Record<number, string> = { 0: "运动中", 1: "到位", 2: "夹住", 3: "掉落", 255: "未初始化" };
export const THERMAL_LABEL = ["正常", "已降力", "过热保护"];
