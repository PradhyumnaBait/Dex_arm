export interface ArmPosition {
  x: number;
  y: number;
  z: number;
  e: number;
  a: number;
  b: number;
  c: number;
  urdf_a?: number;
  urdf_b?: number;
  urdf_c?: number;
}

export interface ArmDynamics {
  manipulability: number;
  dexterity_pct: number;
  singularity_status: "optimal" | "boundary" | "singular_near" | string;
  torques_nm: { a: number; b: number; c: number };
  gravity_torques_nm: { b: number; c: number };
  inertia_diag: { a: number; b: number; c: number };
  torque_load_pct: number;
  payload_g: number;
}

export interface ArmStatus {
  connected: boolean;
  simulated: boolean;
  port: string;
  baud: number;
  is_homed: boolean;
  module_type: string;
  gripper_state: "release" | "pick" | "neutral" | "off" | string;
  wrist_angle: number;
  work_height: number;
  payload_g?: number;
  position: ArmPosition;
  dynamics?: ArmDynamics;
}

export interface DetectedBlock {
  track_id?: number;
  color?: string;
  cx: number;
  cy: number;
  vx_px?: number;
  vy_px?: number;
  speed_px?: number;
  width_px?: number;
  arm_x: number;
  arm_y: number;
  angle: number;
  area: number;
  shape: "square" | "circle" | "rect";
  box: number[][];
  locked?: boolean;
  missed?: number;
}

export interface VisionSnapshot {
  opened: boolean;
  virtual: boolean;
  index: number;
  active_color: string;
  fps: number;
  frame_size?: [number, number];
  locked_track_id?: number | null;
  detections: Record<string, DetectedBlock[]>;
  annotated_b64: string | null;
  mask_b64: string | null;
}

export interface AutomationStatus {
  running: boolean;
  mode?: "static_sort" | "track_follow" | "track_autopick";
  phase: string;
  message: string;
  active_target: {
    color: string;
    pick: number[];
    place: number[];
    angle: number;
  } | null;
  cycles_completed: number;
  last_error: string | null;
}

export interface GcodeLog {
  ts: number;
  dir: "TX" | "RX" | "SYS";
  text: string;
}

export interface HsvRange {
  h_min: number;
  h_max: number;
  s_min: number;
  s_max: number;
  v_min: number;
  v_max: number;
}

export interface AppConfig {
  serial: { port: string; baud: number };
  camera: { index: number; width: number; height: number; flip_h: boolean; flip_v: boolean };
  calibration: {
    mode: "kinematic" | "offset" | "homography";
    view_pos: [number, number, number];
    x_mult: number;
    y_mult: number;
    gripper_offset: { dx: number; dy: number; angle_deg: number };
    kinematic: {
      block_size_mm: number;
      px_per_mm_ref: number;
      z_ref: number;
      d_radial: number;
      d_lateral: number;
      cam_mount_deg?: number;
    };
    homography: number[][] | null;
    homography_pixels: number[][];
    homography_robots: number[][];
    pick_z: number;
    drop_z: number;
    safe_z: number;
    work_height: number;
  };
  hsv_presets: Record<string, HsvRange>;
  place_positions: Record<string, [number, number, number]>;
  automation: {
    target_colors: string[];
    feedrate_fast: number;
    feedrate_pick: number;
    open_delay: number;
    grip_delay: number;
    neutral_delay: number;
    min_area: number;
    shape_filter: string;
    align_wrist: boolean;
    continuous: boolean;
    ml_assist?: boolean;
  };
}

export interface MlStatus {
  loaded: boolean;
  training: boolean;
  total_episodes: number;
  successful_episodes: number;
  failed_episodes: number;
  success_rate: number;
  recent_20_rate: number;
}

export interface TeachStep {
  id: string;
  type: "move" | "gripper" | "wrist" | "delay";
  x?: number;
  y?: number;
  z?: number;
  feedrate?: number;
  action?: "release" | "pick" | "neutral" | "off";
  angle?: number;
  seconds?: number;
}

export interface WsPayload {
  arm: ArmStatus;
  vision: VisionSnapshot;
  automation: AutomationStatus;
  ml?: MlStatus;
  logs: GcodeLog[];
}
