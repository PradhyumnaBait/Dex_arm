import React, { useEffect, useState } from "react";
import { motion, AnimatePresence } from "framer-motion";
import {
  Camera,
  Crosshair,
  Play,
  Square,
  RefreshCw,
  Target,
  Sliders,
  CheckCircle2,
  Eye,
} from "lucide-react";
import { api } from "../api";
import type { AppConfig, ArmStatus, AutomationStatus, VisionSnapshot } from "../types";

interface Props {
  arm: ArmStatus;
  vision: VisionSnapshot;
  automation: AutomationStatus;
  config: AppConfig;
  onConfigChange: (cfg: AppConfig) => void;
  onError: (msg: string) => void;
}

const COLORS = [
  { id: "red", label: "Red", dot: "bg-red-600" },
  { id: "blue", label: "Blue", dot: "bg-blue-600" },
  { id: "yellow", label: "Yellow", dot: "bg-amber-500" },
  { id: "green", label: "Green", dot: "bg-emerald-600" },
] as const;

export const VisionPanel: React.FC<Props> = ({
  arm,
  vision,
  automation,
  config,
  onConfigChange,
  onError,
}) => {
  const [cameras, setCameras] = useState<number[]>([0, 1]);
  const [camIndex, setCamIndex] = useState<number>(config.camera.index);
  const [calStep, setCalStep] = useState<0 | 1 | 2>(0);
  const [hPixels, setHPixels] = useState<number[][]>(config.calibration.homography_pixels || []);
  const [hRobots, setHRobots] = useState<number[][]>(config.calibration.homography_robots || []);
  const [pickingHomography, setPickingHomography] = useState(false);

  const calMode = config.calibration.mode || "offset";

  useEffect(() => {
    api
      .getCameras()
      .then((res) => {
        if (res.cameras.length > 0) setCameras(res.cameras);
      })
      .catch(() => {});
  }, []);

  const activeColor = vision.active_color || "blue";
  const hsv = config.hsv_presets[activeColor] || {
    h_min: 0,
    h_max: 180,
    s_min: 0,
    s_max: 255,
    v_min: 0,
    v_max: 255,
  };

  const run = async (fn: () => Promise<any>) => {
    try {
      await fn();
    } catch (e: any) {
      onError(e?.message || "Operation failed");
    }
  };

  const updateHsv = async (field: keyof typeof hsv, val: number) => {
    const next = { ...hsv, [field]: val };
    const updated = await api.updateConfig({
      hsv_presets: { [activeColor]: next },
    });
    onConfigChange(updated);
  };

  const updateCal = async (patch: any) => {
    const updated = await api.updateConfig({ calibration: patch });
    onConfigChange(updated);
  };

  const updatePlace = async (color: string, idx: 0 | 1 | 2, val: number) => {
    const cur = [...(config.place_positions[color] || [-180, 200, 45])] as [number, number, number];
    cur[idx] = val;
    const updated = await api.updateConfig({
      place_positions: { [color]: cur },
    });
    onConfigChange(updated);
  };

  const useCurrentPosForPlace = async (color: string) => {
    const pos: [number, number, number] = [
      Math.round(arm.position.x),
      Math.round(arm.position.y),
      Math.round(arm.position.z),
    ];
    const updated = await api.updateConfig({
      place_positions: { [color]: pos },
    });
    onConfigChange(updated);
  };

  const toggleTargetColor = async (color: string) => {
    const cur = config.automation.target_colors || ["blue"];
    const next = cur.includes(color) ? cur.filter((c) => c !== color) : [...cur, color];
    if (next.length === 0) return;
    const updated = await api.updateConfig({ automation: { target_colors: next } });
    onConfigChange(updated);
  };

  const detections = vision.detections[activeColor] || [];

  return (
    <div className="flex flex-col gap-3 h-full overflow-y-auto pr-1 text-xs">
      {/* Camera Bar + Autonomous Control */}
      <div className="bg-white border border-slate-200/90 rounded-xl p-2.5 flex flex-wrap items-center justify-between gap-2 shadow-xs">
        <div className="flex items-center gap-2">
          <div className="w-7 h-7 rounded-lg bg-slate-100 border border-slate-200 flex items-center justify-center">
            <Camera className="w-3.5 h-3.5 text-slate-700" />
          </div>
          <select
            value={camIndex}
            onChange={(e) => setCamIndex(Number(e.target.value))}
            className="bg-[#F8FAFC] border border-slate-200 rounded-lg px-2 py-1.5 font-mono text-slate-800"
          >
            {Array.from(new Set([...cameras, 0, 1, 2])).map((idx) => (
              <option key={idx} value={idx}>
                Cam {idx}
              </option>
            ))}
          </select>
          <button
            onClick={() => run(() => api.getCameras().then((r) => setCameras(r.cameras)))}
            className="p-1.5 rounded-lg bg-[#F8FAFC] border border-slate-200 hover:bg-slate-100 text-slate-600"
            title="Refresh cameras"
          >
            <RefreshCw className="w-3.5 h-3.5" />
          </button>
          {!vision.opened ? (
            <>
              <button
                onClick={() => run(() => api.openCamera(camIndex, false))}
                className="px-3 py-1.5 rounded-lg bg-blue-600 hover:bg-blue-700 text-white font-semibold transition shadow-xs"
              >
                Open Camera
              </button>
              <button
                onClick={() => run(() => api.openCamera(camIndex, true))}
                className="px-3 py-1.5 rounded-lg bg-slate-100 hover:bg-slate-200/80 border border-slate-200 text-slate-700 font-medium transition"
                title="Run simulated camera with test blocks"
              >
                Virtual Cam (Sim)
              </button>
            </>
          ) : (
            <button
              onClick={() => run(() => api.closeCamera())}
              className="px-3 py-1.5 rounded-lg bg-rose-50 border border-rose-200 text-rose-700 hover:bg-rose-100 font-semibold transition tabular-nums"
            >
              Close Camera ({vision.fps} FPS)
            </button>
          )}
        </div>

        <div className="flex items-center gap-2">
          <button
            onClick={() => run(() => api.moveToView())}
            disabled={!arm.connected}
            className="px-3 py-1.5 rounded-lg bg-white hover:bg-slate-50 border border-slate-200 text-slate-700 font-medium disabled:opacity-40 flex items-center gap-1.5 shadow-2xs"
          >
            <Eye className="w-3.5 h-3.5 text-blue-600" />
            Move to View Pos
          </button>

          {!automation.running ? (
            <motion.button
              whileTap={{ scale: 0.97 }}
              onClick={() => run(() => api.startAutomation())}
              disabled={!arm.connected || !vision.opened}
              className="px-4 py-1.5 rounded-lg bg-emerald-600 hover:bg-emerald-700 disabled:opacity-40 text-white font-semibold flex items-center gap-1.5 shadow-xs"
            >
              <Play className="w-3.5 h-3.5 fill-current" />
              Start Pick & Place
            </motion.button>
          ) : (
            <motion.button
              whileTap={{ scale: 0.97 }}
              onClick={() => run(() => api.stopAutomation())}
              className="px-4 py-1.5 rounded-lg bg-rose-600 hover:bg-rose-700 text-white font-semibold flex items-center gap-1.5 shadow-xs"
            >
              <Square className="w-3.5 h-3.5 fill-current" />
              Stop Automation
            </motion.button>
          )}
        </div>
      </div>

      {/* Automation Status Banner */}
      <AnimatePresence>
        {(automation.running || automation.phase !== "IDLE") && (
          <motion.div
            initial={{ opacity: 0, y: -4 }}
            animate={{ opacity: 1, y: 0 }}
            exit={{ opacity: 0 }}
            className={`px-3.5 py-2 rounded-xl border flex items-center justify-between shadow-2xs ${
              automation.phase === "ERROR"
                ? "bg-rose-50 border-rose-200 text-rose-800"
                : automation.running
                  ? "bg-blue-50 border-blue-200 text-blue-900"
                  : "bg-emerald-50 border-emerald-200 text-emerald-900"
            }`}
          >
            <div className="flex items-center gap-2.5">
              <span className="px-2 py-0.5 rounded bg-white/90 border border-current/15 font-mono text-[11px] font-bold">
                {automation.phase}
              </span>
              <span className="font-medium">{automation.message}</span>
            </div>
            <span className="font-mono tabular-nums text-[11px] font-semibold">
              Cycles: {automation.cycles_completed}
            </span>
          </motion.div>
        )}
      </AnimatePresence>

      {/* Dual Vision Viewports (Annotated RGB + HSV Mask) */}
      <div className="grid grid-cols-2 gap-3">
        <div
          onClick={(e) => {
            if (!pickingHomography || hPixels.length >= 4 || !vision.annotated_b64) return;
            const rect = e.currentTarget.getBoundingClientRect();
            const u = Math.round(((e.clientX - rect.left) / rect.width) * config.camera.width);
            const v = Math.round(((e.clientY - rect.top) / rect.height) * config.camera.height);
            const next = [...hPixels, [u, v]];
            setHPixels(next);
            if (next.length === 4) setPickingHomography(false);
          }}
          className={`relative aspect-[4/3] bg-slate-900 border rounded-xl overflow-hidden flex items-center justify-center shadow-xs ${
            pickingHomography ? "border-amber-500 ring-2 ring-amber-400/40 cursor-crosshair" : "border-slate-200"
          }`}
        >
          {vision.annotated_b64 ? (
            <img
              src={`data:image/jpeg;base64,${vision.annotated_b64}`}
              alt="Camera Feed"
              className="w-full h-full object-contain pointer-events-none"
            />
          ) : (
            <div className="text-slate-400 text-center px-4">
              <Camera className="w-7 h-7 mx-auto mb-2 opacity-40" />
              <div className="text-xs font-medium text-slate-300">Camera Feed Inactive</div>
              <div className="text-[11px] text-slate-500 mt-0.5">
                Open Physical Camera or Virtual Cam (Sim)
              </div>
            </div>
          )}
          <div className="absolute top-2.5 left-2.5 px-2 py-0.5 rounded-md bg-white/90 backdrop-blur text-[10px] font-mono font-semibold text-slate-800 border border-slate-200 shadow-2xs">
            CAMERA + GRIPPER OVERLAY
          </div>
        </div>

        <div className="relative aspect-[4/3] bg-slate-950 border border-slate-200 rounded-xl overflow-hidden flex items-center justify-center shadow-xs">
          {vision.mask_b64 ? (
            <img
              src={`data:image/jpeg;base64,${vision.mask_b64}`}
              alt="HSV Mask"
              className="w-full h-full object-contain"
            />
          ) : (
            <div className="text-slate-400 text-center px-4">
              <Sliders className="w-7 h-7 mx-auto mb-2 opacity-40" />
              <div className="text-xs font-medium text-slate-300">
                HSV Binary Mask ({activeColor.toUpperCase()})
              </div>
            </div>
          )}
          <div className="absolute top-2.5 left-2.5 px-2 py-0.5 rounded-md bg-white/90 backdrop-blur text-[10px] font-mono font-semibold text-slate-800 border border-slate-200 shadow-2xs">
            HSV MASK · {activeColor.toUpperCase()}
          </div>
          <div className="absolute bottom-2.5 right-2.5 px-2.5 py-1 rounded-md bg-white/90 backdrop-blur text-[10px] font-mono tabular-nums font-semibold text-slate-800 border border-slate-200 shadow-2xs">
            Detected: {detections.length}
            {detections[0] ? ` · (${detections[0].arm_x}, ${detections[0].arm_y}) mm` : ""}
          </div>
        </div>
      </div>

      {/* Color & HSV + Calibration Grid */}
      <div className="grid grid-cols-1 lg:grid-cols-2 gap-3">
        {/* Left: HSV Tuning & Target Colors */}
        <div className="bg-white border border-slate-200/90 rounded-xl p-3.5 space-y-3 shadow-xs">
          <div className="flex items-center justify-between">
            <span className="font-semibold text-slate-900">Color Recognition & HSV</span>
            <div className="flex gap-1 bg-slate-100 p-0.5 rounded-lg">
              {COLORS.map((c) => (
                <button
                  key={c.id}
                  onClick={() => run(() => api.setActiveColor(c.id))}
                  className={`px-2 py-1 rounded-md flex items-center gap-1.5 transition ${
                    activeColor === c.id
                      ? "bg-white text-slate-900 font-semibold shadow-2xs"
                      : "text-slate-500 hover:text-slate-800"
                  }`}
                >
                  <span className={`w-2 h-2 rounded-full ${c.dot}`} />
                  {c.label}
                </button>
              ))}
            </div>
          </div>

          <div className="grid grid-cols-2 gap-x-4 gap-y-2.5">
            {(
              [
                ["h_min", "H Min", 180],
                ["h_max", "H Max", 180],
                ["s_min", "S Min", 255],
                ["s_max", "S Max", 255],
                ["v_min", "V Min", 255],
                ["v_max", "V Max", 255],
              ] as const
            ).map(([key, label, max]) => (
              <div key={key}>
                <div className="flex justify-between text-[11px] text-slate-500 mb-0.5">
                  <span>{label}</span>
                  <span className="font-mono tabular-nums font-semibold text-slate-800">
                    {hsv[key]}
                  </span>
                </div>
                <input
                  type="range"
                  min={0}
                  max={max}
                  value={hsv[key]}
                  onChange={(e) => updateHsv(key, Number(e.target.value))}
                  className="w-full accent-blue-600"
                />
              </div>
            ))}
          </div>

          <div className="pt-2.5 border-t border-slate-100 flex flex-wrap items-center justify-between gap-2">
            <div className="flex items-center gap-1.5">
              <span className="text-slate-500 font-medium mr-1">Targets:</span>
              {COLORS.map((c) => {
                const checked = config.automation.target_colors.includes(c.id);
                return (
                  <button
                    key={c.id}
                    onClick={() => toggleTargetColor(c.id)}
                    className={`px-2 py-0.5 rounded-md border text-[11px] flex items-center gap-1 transition ${
                      checked
                        ? "bg-blue-50 border-blue-300 text-blue-800 font-semibold"
                        : "bg-[#F8FAFC] border-slate-200 text-slate-500"
                    }`}
                  >
                    <span className={`w-1.5 h-1.5 rounded-full ${c.dot}`} />
                    {c.label}
                  </button>
                );
              })}
            </div>
            <label className="flex items-center gap-1.5 cursor-pointer text-slate-700 font-medium">
              <input
                type="checkbox"
                checked={config.automation.continuous}
                onChange={async (e) => {
                  const u = await api.updateConfig({ automation: { continuous: e.target.checked } });
                  onConfigChange(u);
                }}
                className="accent-blue-600 rounded"
              />
              Continuous
            </label>
          </div>
        </div>

        {/* Right: Camera-to-Gripper Alignment Calibration & Drop Positions */}
        <div className="bg-white border border-slate-200/90 rounded-xl p-3.5 space-y-3 shadow-xs">
          <div className="flex items-center justify-between gap-2">
            <span className="font-semibold text-slate-900 flex items-center gap-1.5">
              <Crosshair className="w-3.5 h-3.5 text-amber-600" />
              Camera-to-Gripper Calibration
            </span>
            <div className="flex gap-1 bg-slate-100 p-0.5 rounded-lg text-[10px]">
              {(
                [
                  ["offset", "Method A: Offset"],
                  ["homography", "Method B: 4-Pt Homography"],
                ] as const
              ).map(([m, label]) => (
                <button
                  key={m}
                  onClick={() => updateCal({ mode: m })}
                  className={`px-2 py-0.5 rounded-md transition ${
                    calMode === m
                      ? "bg-white text-slate-900 font-semibold shadow-2xs"
                      : "text-slate-500 hover:text-slate-800"
                  }`}
                >
                  {label}
                </button>
              ))}
            </div>
          </div>

          {calMode === "offset" ? (
            <div className="bg-[#F8FAFC] border border-slate-200/80 rounded-lg p-2.5 space-y-2">
              <div className="flex items-center justify-between text-[11px] text-slate-600">
                <span>1) Center block under Camera Crosshair → 2) Jog Gripper over block</span>
                <span className="font-mono tabular-nums text-[10px] text-amber-700 font-semibold">
                  ΔX {config.calibration.gripper_offset.dx} · ΔY {config.calibration.gripper_offset.dy}
                </span>
              </div>
              <div className="grid grid-cols-2 gap-2">
                <button
                  onClick={() =>
                    run(async () => {
                      await api.recordCameraCenter();
                      setCalStep(1);
                    })
                  }
                  disabled={!arm.connected}
                  className={`py-1.5 px-2 rounded-lg border font-medium flex items-center justify-center gap-1.5 disabled:opacity-40 transition ${
                    calStep >= 1
                      ? "bg-blue-50 border-blue-300 text-blue-800"
                      : "bg-white border-slate-200 text-slate-700 hover:bg-slate-50"
                  }`}
                >
                  <Target className="w-3.5 h-3.5" />
                  1. Record Cam Center
                </button>
                <button
                  onClick={() =>
                    run(async () => {
                      const res = await api.recordGripperCenter();
                      onConfigChange(res.config);
                      setCalStep(2);
                    })
                  }
                  disabled={!arm.connected || calStep < 1}
                  className={`py-1.5 px-2 rounded-lg border font-medium flex items-center justify-center gap-1.5 disabled:opacity-40 transition ${
                    calStep === 2
                      ? "bg-emerald-50 border-emerald-300 text-emerald-800"
                      : "bg-white border-slate-200 text-slate-700 hover:bg-slate-50"
                  }`}
                >
                  <CheckCircle2 className="w-3.5 h-3.5" />
                  2. Record Gripper Center
                </button>
              </div>
            </div>
          ) : (
            <div className="bg-[#F8FAFC] border border-slate-200/80 rounded-lg p-2.5 space-y-2">
              <div className="flex items-center justify-between text-[11px] text-slate-600">
                <span>Click 4 corners on camera, then jog closed gripper to each</span>
                <span className="font-mono text-[10px] font-semibold text-blue-700">
                  Px {hPixels.length}/4 · Arm {hRobots.length}/4
                </span>
              </div>
              <div className="grid grid-cols-3 gap-1.5">
                <button
                  onClick={() => {
                    setHPixels([]);
                    setPickingHomography(true);
                  }}
                  disabled={!vision.opened}
                  className="py-1.5 px-2 rounded-lg bg-white border border-slate-200 hover:bg-slate-50 text-slate-700 font-medium disabled:opacity-40"
                >
                  {pickingHomography ? "Clicking..." : "1. Pick 4 Pixels"}
                </button>
                <button
                  onClick={() => {
                    if (hRobots.length < 4) {
                      setHRobots((p) => [...p, [Math.round(arm.position.x * 10) / 10, Math.round(arm.position.y * 10) / 10]]);
                    }
                  }}
                  disabled={!arm.connected || hRobots.length >= 4}
                  className="py-1.5 px-2 rounded-lg bg-white border border-slate-200 hover:bg-slate-50 text-slate-700 font-medium disabled:opacity-40"
                >
                  2. Save Arm Pt ({hRobots.length + 1})
                </button>
                <button
                  onClick={() =>
                    run(async () => {
                      const res = await api.computeHomography(hPixels, hRobots);
                      onConfigChange(res.config);
                    })
                  }
                  disabled={hPixels.length !== 4 || hRobots.length !== 4}
                  className="py-1.5 px-2 rounded-lg bg-emerald-600 hover:bg-emerald-700 text-white font-semibold disabled:opacity-40"
                >
                  3. Compute H
                </button>
              </div>
              {hRobots.length > 0 && (
                <button
                  onClick={() => {
                    setHPixels([]);
                    setHRobots([]);
                  }}
                  className="text-[10px] text-slate-500 hover:text-rose-600"
                >
                  Reset 4-Point Calibration
                </button>
              )}
            </div>
          )}

          <div className="grid grid-cols-3 gap-2">
            {[
              ["ΔX (mm)", config.calibration.gripper_offset.dx, (v: number) => updateCal({ gripper_offset: { dx: v } })],
              ["ΔY (mm)", config.calibration.gripper_offset.dy, (v: number) => updateCal({ gripper_offset: { dy: v } })],
              ["Cam Rot°", config.calibration.gripper_offset.angle_deg, (v: number) => updateCal({ gripper_offset: { angle_deg: v } })],
              ["X Mult", config.calibration.x_mult, (v: number) => updateCal({ x_mult: v })],
              ["Y Mult", config.calibration.y_mult, (v: number) => updateCal({ y_mult: v })],
              ["Pick Z", config.calibration.pick_z, (v: number) => updateCal({ pick_z: v })],
            ].map(([label, val, setter]: any) => (
              <label key={label} className="block">
                <span className="text-[10px] font-medium text-slate-500">{label}</span>
                <input
                  type="number"
                  step="0.5"
                  value={val}
                  onChange={(e) => setter(Number(e.target.value))}
                  className="w-full mt-0.5 bg-[#F8FAFC] border border-slate-200 rounded-lg px-2 py-1 font-mono tabular-nums text-slate-900 focus:outline-none focus:border-blue-500"
                />
              </label>
            ))}
          </div>

          <div className="pt-2.5 border-t border-slate-100">
            <div className="flex items-center justify-between mb-1.5">
              <span className="text-slate-700 font-semibold">
                Drop Position ({activeColor.toUpperCase()})
              </span>
              <button
                onClick={() => run(() => useCurrentPosForPlace(activeColor))}
                disabled={!arm.connected}
                className="px-2 py-0.5 rounded-md bg-blue-50 hover:bg-blue-100 border border-blue-200 text-[10px] font-semibold text-blue-700 disabled:opacity-40"
              >
                Use Current Arm Pos
              </button>
            </div>
            <div className="grid grid-cols-3 gap-2">
              {(["X", "Y", "Z"] as const).map((axis, idx) => (
                <input
                  key={axis}
                  type="number"
                  value={(config.place_positions[activeColor] || [0, 200, 45])[idx]}
                  onChange={(e) => updatePlace(activeColor, idx as 0 | 1 | 2, Number(e.target.value))}
                  className="bg-[#F8FAFC] border border-slate-200 rounded-lg px-2 py-1 font-mono tabular-nums text-slate-900 focus:outline-none focus:border-blue-500"
                  title={`Drop ${axis}`}
                />
              ))}
            </div>
          </div>
        </div>
      </div>
    </div>
  );
};
