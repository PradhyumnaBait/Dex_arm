export interface ArmPosition {
  x: number;
  y: number;
  z: number;
  e: number;
  a: number;
  b: number;
  c: number;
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
  position: ArmPosition;
}

export interface DetectedBlock {
  cx: number;
  cy: number;
  arm_x: number;
  arm_y: number;
  angle: number;
  area: number;
  shape: "square" | "circle" | "rect";
  box: number[][];
}

export interface VisionSnapshot {
  opened: boolean;
  virtual: boolean;
  index: number;
  active_color: string;
  fps: number;
  detections: Record<string, DetectedBlock[]>;
  annotated_b64: string | null;
  mask_b64: string | null;
}

export interface AutomationStatus {
  running: boolean;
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
    mode: "offset" | "homography";
    view_pos: [number, number, number];
    x_mult: number;
    y_mult: number;
    gripper_offset: { dx: number; dy: number; angle_deg: number };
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
  };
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
  logs: GcodeLog[];
}
