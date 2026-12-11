const API_BASE = "http://127.0.0.1:8765";
export const WS_URL = "ws://127.0.0.1:8765/ws";

async function req<T>(path: string, options?: RequestInit): Promise<T> {
  const res = await fetch(`${API_BASE}${path}`, {
    headers: { "Content-Type": "application/json" },
    ...options,
  });
  if (!res.ok) {
    let msg = res.statusText;
    try {
      const data = await res.json();
      msg = data.detail || msg;
    } catch {}
    throw new Error(msg);
  }
  return res.json();
}

export const api = {
  getPorts: () => req<{ ports: { device: string; description: string }[] }>("/api/ports"),
  getCameras: () => req<{ cameras: number[] }>("/api/cameras"),
  getConfig: () => req<any>("/api/config"),
  updateConfig: (patch: any) =>
    req<any>("/api/config", { method: "PATCH", body: JSON.stringify(patch) }),
  resetConfig: () => req<any>("/api/config/reset", { method: "POST" }),

  connectArm: (port: string, baud: number, simulate = false) =>
    req<any>("/api/arm/connect", {
      method: "POST",
      body: JSON.stringify({ port, baud, simulate }),
    }),
  disconnectArm: () => req<any>("/api/arm/disconnect", { method: "POST" }),
  homeArm: () => req<any>("/api/arm/home", { method: "POST" }),
  moveArm: (body: { x?: number; y?: number; z?: number; feedrate?: number; mode?: string }) =>
    req<any>("/api/arm/move", { method: "POST", body: JSON.stringify(body) }),
  jogArm: (axis: string, delta: number, feedrate = 2000) =>
    req<any>("/api/arm/jog", {
      method: "POST",
      body: JSON.stringify({ axis, delta, feedrate }),
    }),
  setModule: (module_type: string) =>
    req<any>("/api/arm/module", {
      method: "POST",
      body: JSON.stringify({ module_type }),
    }),
  gripper: (action: "release" | "pick" | "neutral" | "off") =>
    req<any>("/api/arm/gripper", {
      method: "POST",
      body: JSON.stringify({ action }),
    }),
  wrist: (mode: "relative" | "absolute" | "continuous", value: number, clockwise = true) =>
    req<any>("/api/arm/wrist", {
      method: "POST",
      body: JSON.stringify({ mode, value, clockwise }),
    }),
  setWorkHeight: () => req<any>("/api/arm/work-height/set", { method: "POST" }),
  goWorkHeight: () => req<any>("/api/arm/work-height/go", { method: "POST" }),
  sendGcode: (cmd: string) =>
    req<any>("/api/arm/gcode", { method: "POST", body: JSON.stringify({ cmd }) }),
  estop: () => req<any>("/api/arm/estop", { method: "POST" }),

  openCamera: (index: number, virtual = false) =>
    req<any>("/api/camera/open", {
      method: "POST",
      body: JSON.stringify({ index, virtual }),
    }),
  closeCamera: () => req<any>("/api/camera/close", { method: "POST" }),
  setActiveColor: (color: string) =>
    req<any>("/api/camera/active-color", {
      method: "POST",
      body: JSON.stringify({ color }),
    }),

  moveToView: () => req<any>("/api/calibration/move-view", { method: "POST" }),
  recordCameraCenter: () =>
    req<any>("/api/calibration/record-camera-center", { method: "POST" }),
  recordGripperCenter: () =>
    req<any>("/api/calibration/record-gripper-center", { method: "POST" }),
  computeHomography: (pixel_points: number[][], robot_points: number[][]) =>
    req<any>("/api/calibration/homography", {
      method: "POST",
      body: JSON.stringify({ pixel_points, robot_points }),
    }),

  startAutomation: (colors?: string[], continuous?: boolean) =>
    req<any>("/api/automation/start", {
      method: "POST",
      body: JSON.stringify({ colors, continuous }),
    }),
  stopAutomation: () => req<any>("/api/automation/stop", { method: "POST" }),
  playTeach: (steps: any[]) =>
    req<any>("/api/teach/play", {
      method: "POST",
      body: JSON.stringify({ steps }),
    }),
};
