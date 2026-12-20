import React, { useEffect, useState } from "react";
import { motion, AnimatePresence } from "framer-motion";
import {
  ArrowDown,
  ArrowLeft,
  ArrowRight,
  ArrowUp,
  Brain,
  Camera,
  CheckCircle2,
  Crosshair,
  Eye,
  Lock,
  Play,
  RefreshCw,
  Sliders,
  Sparkles,
  Square,
  Target,
  Unlock,
  Wand2,
  X,
} from "lucide-react";
import { api } from "../api";
import type {
  AppConfig,
  ArmStatus,
  AutomationStatus,
  DetectedBlock,
  MlStatus,
  VisionSnapshot,
} from "../types";

interface Props {
  arm: ArmStatus;
  vision: VisionSnapshot;
  automation: AutomationStatus;
  ml: MlStatus;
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

type AutoMode = "static_sort" | "track_follow" | "track_autopick";

export const VisionPanel: React.FC<Props> = ({
  arm,
  vision,
  automation,
  ml,
  config,
  onConfigChange,
  onError,
}) => {
  const [cameras, setCameras] = useState<number[]>([0, 1]);
  const [camIndex, setCamIndex] = useState<number>(config.camera.index);
  const [autoMode, setAutoMode] = useState<AutoMode>("static_sort");

  // 3-Step Touch Calibration Wizard Modal
  const [wizardOpen, setWizardOpen] = useState(false);
  const [wizardStep, setWizardStep] = useState<1 | 2 | 3>(1);
  const [wizardBusy, setWizardBusy] = useState(false);
  const [blockSizeMm, setBlockSizeMm] = useState<number>(
    config.calibration.kinematic?.block_size_mm || 25
  );
  const [miniStep, setMiniStep] = useState<number>(2);
  const [wizardMsg, setWizardMsg] = useState<string>("");

  // Advanced 4-point homography state
  const [showAdvancedCal, setShowAdvancedCal] = useState(false);
  const [hPixels, setHPixels] = useState<number[][]>(config.calibration.homography_pixels || []);
  const [hRobots, setHRobots] = useState<number[][]>(config.calibration.homography_robots || []);
  const [pickingHomography, setPickingHomography] = useState(false);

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
    const cur = [...(config.place_positions[color] || [-180, 200, 15])] as [number, number, number];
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

  // Flatten all tracked blocks across enabled colors
  const allTracked: Array<DetectedBlock & { colorName: string }> = [];
  Object.entries(vision.detections || {}).forEach(([c, list]) => {
    list.forEach((b) => allTracked.push({ ...b, colorName: c }));
  });

  const handleCameraClick = (e: React.MouseEvent<HTMLDivElement>) => {
    if (!vision.annotated_b64) return;
    const rect = e.currentTarget.getBoundingClientRect();
    const [fw, fh] = vision.frame_size || [config.camera.width, config.camera.height];
    const u = ((e.clientX - rect.left) / rect.width) * fw;
    const v = ((e.clientY - rect.top) / rect.height) * fh;

    if (pickingHomography && hPixels.length < 4) {
      const next = [...hPixels, [Math.round(u), Math.round(v)]];
      setHPixels(next);
      if (next.length === 4) setPickingHomography(false);
      return;
    }

    // Find closest tracked block within 55px to lock/unlock
    let best: (DetectedBlock & { colorName: string }) | null = null;
    let bestDist = 55;
    for (const blk of allTracked) {
      const d = Math.hypot(blk.cx - u, blk.cy - v);
      if (d < bestDist) {
        bestDist = d;
        best = blk;
      }
    }
    if (best && best.track_id != null) {
      const nextId = vision.locked_track_id === best.track_id ? null : best.track_id;
      run(() => api.lockTarget(nextId));
    }
  };

  const kin = config.calibration.kinematic || {
    block_size_mm: 25,
    px_per_mm_ref: 5.0,
    z_ref: 60,
    d_radial: -60,
    d_lateral: 0,
    cam_mount_deg: 0,
  };

  const detections = vision.detections[activeColor] || [];

  return (
    <div className="relative flex flex-col gap-3 h-full overflow-y-auto pr-1 text-xs">
      {/* Camera Bar + Mode Toggle + Start/Stop */}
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
              >
                Virtual Cam
              </button>
            </>
          ) : (
            <button
              onClick={() => run(() => api.closeCamera())}
              className="px-3 py-1.5 rounded-lg bg-rose-50 border border-rose-200 text-rose-700 hover:bg-rose-100 font-semibold transition tabular-nums"
            >
              Close ({vision.fps} FPS)
            </button>
          )}
        </div>

        {/* Mode Selector */}
        <div className="flex items-center gap-2">
          <div className="flex bg-slate-100 p-0.5 rounded-lg border border-slate-200/80">
            {(
              [
                ["static_sort", "Static Sort"],
                ["track_follow", "Track & Follow"],
                ["track_autopick", "Track & Auto-Pick"],
              ] as const
            ).map(([m, label]) => (
              <button
                key={m}
                onClick={() => setAutoMode(m)}
                disabled={automation.running}
                className={`px-2.5 py-1 rounded-md text-[11px] font-medium transition ${
                  autoMode === m
                    ? "bg-white text-blue-700 font-semibold shadow-2xs"
                    : "text-slate-600 hover:text-slate-900"
                }`}
              >
                {label}
              </button>
            ))}
          </div>

          <button
            onClick={() => run(() => api.moveToView())}
            disabled={!arm.connected}
            className="px-2.5 py-1.5 rounded-lg bg-white hover:bg-slate-50 border border-slate-200 text-slate-700 font-medium disabled:opacity-40 flex items-center gap-1"
            title="Move arm to observation pose"
          >
            <Eye className="w-3.5 h-3.5 text-blue-600" />
            View Pose
          </button>
          <button
            onClick={() =>
              run(async () => {
                const res = await api.setViewPose();
                onConfigChange(res.config);
              })
            }
            disabled={!arm.connected}
            className="px-2 py-1.5 rounded-lg bg-slate-100 hover:bg-slate-200/80 border border-slate-200 text-slate-700 font-medium disabled:opacity-40 text-[11px]"
            title="Save current arm (X, Y, Z) as View Pose"
          >
            Set View
          </button>

          {!automation.running ? (
            <motion.button
              whileTap={{ scale: 0.97 }}
              onClick={() => run(() => api.startAutomation(undefined, undefined, autoMode))}
              disabled={!arm.connected || !vision.opened}
              className="px-3.5 py-1.5 rounded-lg bg-emerald-600 hover:bg-emerald-700 disabled:opacity-40 text-white font-semibold flex items-center gap-1.5 shadow-xs"
            >
              <Play className="w-3.5 h-3.5 fill-current" />
              {autoMode === "static_sort" ? "Start Sort" : autoMode === "track_follow" ? "Start Follow" : "Track & Pick"}
            </motion.button>
          ) : (
            <motion.button
              whileTap={{ scale: 0.97 }}
              onClick={() => run(() => api.stopAutomation())}
              className="px-3.5 py-1.5 rounded-lg bg-rose-600 hover:bg-rose-700 text-white font-semibold flex items-center gap-1.5 shadow-xs"
            >
              <Square className="w-3.5 h-3.5 fill-current" />
              Stop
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

      {/* Dual Vision Viewports (Clickable Annotated RGB + HSV Mask) */}
      <div className="grid grid-cols-2 gap-3">
        <div
          onClick={handleCameraClick}
          className={`relative aspect-[4/3] bg-slate-900 border rounded-xl overflow-hidden flex items-center justify-center shadow-xs ${
            pickingHomography
              ? "border-amber-500 ring-2 ring-amber-400/40 cursor-crosshair"
              : vision.annotated_b64
                ? "border-slate-200 cursor-pointer"
                : "border-slate-200"
          }`}
          title={vision.annotated_b64 ? "Click any detected block to lock/unlock tracking" : ""}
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
                Open Physical Camera or Virtual Cam
              </div>
            </div>
          )}
          <div className="absolute top-2.5 left-2.5 px-2 py-0.5 rounded-md bg-white/90 backdrop-blur text-[10px] font-mono font-semibold text-slate-800 border border-slate-200 shadow-2xs">
            LIVE FEED · CLICK BLOCK TO LOCK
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
            {detections.length} {activeColor}
            {detections[0] ? ` · (${detections[0].arm_x}, ${detections[0].arm_y}) mm` : ""}
          </div>
        </div>
      </div>

      {/* Tracked Targets Chip Strip */}
      {allTracked.length > 0 && (
        <div className="bg-white border border-slate-200/90 rounded-xl px-3 py-2 flex flex-wrap items-center justify-between gap-2 shadow-xs">
          <div className="flex flex-wrap items-center gap-1.5">
            <span className="text-[11px] font-semibold text-slate-500 mr-1">Tracked Targets:</span>
            {allTracked.map((blk) => {
              const isLocked = vision.locked_track_id === blk.track_id;
              return (
                <button
                  key={`${blk.track_id}-${blk.colorName}`}
                  onClick={() =>
                    run(() => api.lockTarget(isLocked ? null : (blk.track_id ?? null)))
                  }
                  className={`px-2 py-1 rounded-lg border font-mono text-[11px] flex items-center gap-1.5 transition ${
                    isLocked
                      ? "bg-blue-600 border-blue-700 text-white font-semibold shadow-xs"
                      : "bg-[#F8FAFC] border-slate-200 text-slate-700 hover:bg-slate-100"
                  }`}
                >
                  {isLocked ? <Lock className="w-3 h-3" /> : <Target className="w-3 h-3 text-slate-400" />}
                  #{blk.track_id} {blk.colorName.toUpperCase()} ({blk.arm_x}, {blk.arm_y})
                </button>
              );
            })}
          </div>
          {vision.locked_track_id != null && (
            <button
              onClick={() => run(() => api.lockTarget(null))}
              className="px-2 py-1 rounded-lg bg-slate-100 hover:bg-slate-200 text-slate-700 text-[11px] flex items-center gap-1"
            >
              <Unlock className="w-3 h-3" /> Unlock
            </button>
          )}
        </div>
      )}

      {/* Color HSV & Calibration Grid */}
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

          <div className="grid grid-cols-2 gap-x-4 gap-y-2">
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

          <div className="pt-2 border-t border-slate-100 flex flex-wrap items-center justify-between gap-2">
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

          {/* MuJoCo Residual ML Assist Strip */}
          <div className="pt-2 border-t border-slate-100 flex flex-wrap items-center justify-between gap-2">
            <div className="flex items-center gap-2">
              <Brain className="w-3.5 h-3.5 text-blue-600" />
              <span className="font-semibold text-slate-800">MuJoCo ML Assist</span>
              <span className="font-mono text-[10px] px-1.5 py-0.5 rounded bg-slate-100 text-slate-600">
                {ml.loaded ? "ONNX Ready" : "Not Trained"} · {ml.total_episodes} eps ({ml.success_rate}%)
              </span>
            </div>
            <div className="flex items-center gap-1.5">
              <label className="flex items-center gap-1 cursor-pointer text-[11px] text-slate-700 mr-1">
                <input
                  type="checkbox"
                  disabled={!ml.loaded}
                  checked={Boolean(config.automation.ml_assist)}
                  onChange={async (e) => {
                    const u = await api.updateConfig({ automation: { ml_assist: e.target.checked } });
                    onConfigChange(u);
                  }}
                  className="accent-blue-600 rounded"
                />
                Use Policy
              </label>
              <button
                disabled={ml.training}
                onClick={() => run(() => api.mlTrain(4000))}
                className="px-2 py-1 rounded-md bg-blue-50 hover:bg-blue-100 border border-blue-200 text-blue-700 text-[10px] font-semibold disabled:opacity-40 flex items-center gap-1"
              >
                <Sparkles className="w-3 h-3" />
                {ml.training ? "Training..." : "Train MuJoCo"}
              </button>
              <button
                disabled={ml.training || ml.total_episodes === 0}
                onClick={() => run(() => api.mlFinetune())}
                className="px-2 py-1 rounded-md bg-emerald-50 hover:bg-emerald-100 border border-emerald-200 text-emerald-700 text-[10px] font-semibold disabled:opacity-40"
              >
                Fine-Tune
              </button>
            </div>
          </div>
        </div>

        {/* Right: Guided 3-Step Calibration Summary + Drop Positions */}
        <div className="bg-white border border-slate-200/90 rounded-xl p-3.5 space-y-3 shadow-xs">
          <div className="flex items-center justify-between gap-2">
            <span className="font-semibold text-slate-900 flex items-center gap-1.5">
              <Crosshair className="w-3.5 h-3.5 text-amber-600" />
              Kinematic Calibration
            </span>
            <span className="font-mono text-[10px] px-2 py-0.5 rounded bg-blue-50 border border-blue-200 text-blue-800 font-semibold">
              {config.calibration.mode === "homography"
                ? "4-Pt Homography"
                : config.calibration.mode === "kinematic"
                  ? "Kinematic R(θ)"
                  : "Static Offset"}
            </span>
          </div>

          <button
            onClick={() => {
              setWizardStep(1);
              setWizardMsg("");
              setWizardOpen(true);
            }}
            className="w-full py-2 px-3 rounded-xl bg-blue-600 hover:bg-blue-700 text-white font-semibold flex items-center justify-center gap-2 shadow-xs transition"
          >
            <Wand2 className="w-4 h-4" />
            Launch 3-Step Touch Calibration Wizard
          </button>

          <div className="grid grid-cols-5 gap-1.5 bg-[#F8FAFC] border border-slate-200/80 rounded-lg p-2 font-mono tabular-nums text-[10px]">
            <div>
              <div className="text-slate-400 font-sans">d_radial</div>
              <div className="font-semibold text-slate-800">{kin.d_radial} mm</div>
            </div>
            <div>
              <div className="text-slate-400 font-sans">d_lateral</div>
              <div className="font-semibold text-slate-800">{kin.d_lateral} mm</div>
            </div>
            <div>
              <div className="text-slate-400 font-sans">Cam Rot</div>
              <div className="font-semibold text-slate-800">{kin.cam_mount_deg ?? 0}°</div>
            </div>
            <div>
              <div className="text-slate-400 font-sans">Scale</div>
              <div className="font-semibold text-slate-800">{kin.px_per_mm_ref}</div>
            </div>
            <div>
              <div className="text-slate-400 font-sans">Pick Z</div>
              <div className="font-semibold text-slate-800">{config.calibration.pick_z} mm</div>
            </div>
          </div>

          {/* Drop Position for Active Color */}
          <div className="pt-1 border-t border-slate-100">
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
                  value={(config.place_positions[activeColor] || [-180, 200, 15])[idx]}
                  onChange={(e) => updatePlace(activeColor, idx as 0 | 1 | 2, Number(e.target.value))}
                  className="bg-[#F8FAFC] border border-slate-200 rounded-lg px-2 py-1 font-mono tabular-nums text-slate-900 focus:outline-none focus:border-blue-500"
                  title={`Drop ${axis}`}
                />
              ))}
            </div>
          </div>

          {/* Collapsible Advanced Controls */}
          <div className="pt-1 border-t border-slate-100">
            <button
              onClick={() => setShowAdvancedCal((v) => !v)}
              className="text-[11px] text-slate-500 hover:text-slate-800 font-medium"
            >
              {showAdvancedCal ? "Hide Advanced Settings ▲" : "Advanced (Pick Z / Homography) ▼"}
            </button>
            {showAdvancedCal && (
              <div className="mt-2 space-y-2">
                <div className="grid grid-cols-3 gap-2">
                  {[
                    ["d_radial (mm)", kin.d_radial, (v: number) => updateCal({ kinematic: { d_radial: v } })],
                    ["d_lateral (mm)", kin.d_lateral, (v: number) => updateCal({ kinematic: { d_lateral: v } })],
                    ["Cam Rot (°)", kin.cam_mount_deg ?? 0, (v: number) => updateCal({ kinematic: { cam_mount_deg: v } })],
                    ["Pick Z", config.calibration.pick_z, (v: number) => updateCal({ pick_z: v })],
                    ["Safe Z", config.calibration.safe_z, (v: number) => updateCal({ safe_z: v })],
                    ["Scale px/mm", kin.px_per_mm_ref, (v: number) => updateCal({ kinematic: { px_per_mm_ref: v } })],
                  ].map(([label, val, setter]: any) => (
                    <label key={label} className="block">
                      <span className="text-[10px] text-slate-500">{label}</span>
                      <input
                        type="number"
                        step="0.5"
                        value={val}
                        onChange={(e) => setter(Number(e.target.value))}
                        className="w-full mt-0.5 bg-[#F8FAFC] border border-slate-200 rounded-lg px-2 py-1 font-mono text-slate-900"
                      />
                    </label>
                  ))}
                </div>
                <div className="grid grid-cols-3 gap-1.5">
                  <button
                    onClick={() => {
                      setHPixels([]);
                      setPickingHomography(true);
                    }}
                    disabled={!vision.opened}
                    className="py-1 px-2 rounded-lg bg-slate-100 hover:bg-slate-200 text-[10px] font-medium disabled:opacity-40"
                  >
                    {pickingHomography ? `Clicking (${hPixels.length}/4)` : "Pick 4 Pixels"}
                  </button>
                  <button
                    onClick={() =>
                      hRobots.length < 4 &&
                      setHRobots((p) => [...p, [Math.round(arm.position.x * 10) / 10, Math.round(arm.position.y * 10) / 10]])
                    }
                    disabled={!arm.connected || hRobots.length >= 4}
                    className="py-1 px-2 rounded-lg bg-slate-100 hover:bg-slate-200 text-[10px] font-medium disabled:opacity-40"
                  >
                    Save Arm ({hRobots.length}/4)
                  </button>
                  <button
                    onClick={() =>
                      run(async () => {
                        const res = await api.computeHomography(hPixels, hRobots);
                        onConfigChange(res.config);
                      })
                    }
                    disabled={hPixels.length !== 4 || hRobots.length !== 4}
                    className="py-1 px-2 rounded-lg bg-emerald-600 text-white text-[10px] font-semibold disabled:opacity-40"
                  >
                    Use Homography
                  </button>
                </div>
              </div>
            )}
          </div>
        </div>
      </div>

      {/* Single-Modal 3-Step Touch-the-Block Calibration Wizard */}
      <AnimatePresence>
        {wizardOpen && (
          <motion.div
            initial={{ opacity: 0 }}
            animate={{ opacity: 1 }}
            exit={{ opacity: 0 }}
            className="fixed inset-0 z-50 bg-slate-900/40 backdrop-blur-xs flex items-center justify-center p-4"
          >
            <motion.div
              initial={{ scale: 0.96, opacity: 0 }}
              animate={{ scale: 1, opacity: 1 }}
              exit={{ scale: 0.96, opacity: 0 }}
              className="w-full max-w-md bg-white border border-slate-200 rounded-2xl shadow-2xl p-5 space-y-4"
            >
              <div className="flex items-center justify-between">
                <div>
                  <h3 className="text-sm font-bold text-slate-900">
                    Touch-the-Block Calibration Wizard
                  </h3>
                  <p className="text-[11px] text-slate-500">
                    One touch sets radial/lateral offset, px/mm scale, Pick Z & Safe Z automatically.
                  </p>
                </div>
                <button
                  onClick={() => setWizardOpen(false)}
                  className="p-1.5 rounded-lg hover:bg-slate-100 text-slate-500"
                >
                  <X className="w-4 h-4" />
                </button>
              </div>

              {/* Step Indicator */}
              <div className="grid grid-cols-3 gap-1.5 text-[11px] font-semibold">
                {[
                  [1, "1. Detect Block"],
                  [2, "2. Touch Top"],
                  [3, "3. Test Grasp"],
                ].map(([n, label]) => (
                  <div
                    key={n}
                    className={`py-1.5 rounded-lg text-center border ${
                      wizardStep === n
                        ? "bg-blue-50 border-blue-300 text-blue-700"
                        : wizardStep > Number(n)
                          ? "bg-emerald-50 border-emerald-200 text-emerald-700"
                          : "bg-slate-50 border-slate-200 text-slate-400"
                    }`}
                  >
                    {label}
                  </div>
                ))}
              </div>

              {/* Step 1 */}
              {wizardStep === 1 && (
                <div className="space-y-3">
                  <div className="text-xs text-slate-600 leading-relaxed">
                    Place one <span className="font-semibold text-slate-900">{activeColor.toUpperCase()}</span> block anywhere in camera view. We will detect its centroid and automatically compute <code className="font-mono">px/mm</code> scale.
                  </div>
                  <label className="flex items-center justify-between bg-[#F8FAFC] border border-slate-200 rounded-xl px-3 py-2">
                    <span className="text-slate-700 font-medium">Block Size (mm)</span>
                    <input
                      type="number"
                      value={blockSizeMm}
                      min={10}
                      max={60}
                      onChange={(e) => setBlockSizeMm(Number(e.target.value))}
                      className="w-20 bg-white border border-slate-200 rounded-lg px-2 py-1 text-center font-mono"
                    />
                  </label>
                  <button
                    disabled={wizardBusy || !arm.connected || !vision.opened}
                    onClick={() =>
                      run(async () => {
                        setWizardBusy(true);
                        try {
                          const res = await api.touchDetect(activeColor, blockSizeMm);
                          if (res.config) onConfigChange(res.config);
                          setWizardMsg(
                            `Locked #${res.block.track_id} (${res.px_per_mm} px/mm, Cam Rot ${res.cam_mount_deg ?? 0}°). Closed gripper as pointer.`
                          );
                          setWizardStep(2);
                        } finally {
                          setWizardBusy(false);
                        }
                      })
                    }
                    className="w-full py-2.5 rounded-xl bg-blue-600 hover:bg-blue-700 disabled:opacity-40 text-white font-semibold"
                  >
                    {wizardBusy ? "Detecting..." : "Detect Calibration Block"}
                  </button>
                </div>
              )}

              {/* Step 2: Embedded Mini-Jog Pad */}
              {wizardStep === 2 && (
                <div className="space-y-3">
                  <div className="text-xs text-slate-600">
                    Jog the closed gripper tip until it <span className="font-semibold text-slate-900">just touches the top center</span> of the block:
                  </div>

                  <div className="bg-[#F8FAFC] border border-slate-200 rounded-xl p-3 space-y-2.5">
                    <div className="flex items-center justify-between font-mono text-[11px] text-slate-700">
                      <span>X: {arm.position.x.toFixed(1)}</span>
                      <span>Y: {arm.position.y.toFixed(1)}</span>
                      <span>Z: {arm.position.z.toFixed(1)}</span>
                    </div>

                    <button
                      onClick={() => run(() => api.jogArm("Y", -60, 2200))}
                      className="w-full py-1.5 rounded-lg bg-amber-50 hover:bg-amber-100 border border-amber-200 text-amber-900 font-semibold text-[11px]"
                    >
                      Quick Jump: Shift -60mm (Align Gripper Near Camera)
                    </button>

                    <div className="grid grid-cols-4 gap-1.5">
                      <div />
                      <button
                        onClick={() => run(() => api.jogArm("Y", miniStep, 1800))}
                        className="h-9 rounded-lg bg-white border border-slate-200 hover:bg-slate-50 flex items-center justify-center font-semibold"
                      >
                        <ArrowUp className="w-3.5 h-3.5 mr-0.5 text-blue-600" /> Y+
                      </button>
                      <div />
                      <button
                        onClick={() => run(() => api.jogArm("Z", miniStep, 1200))}
                        className="h-9 rounded-lg bg-white border border-slate-200 hover:bg-slate-50 font-semibold text-emerald-700"
                      >
                        Z+
                      </button>

                      <button
                        onClick={() => run(() => api.jogArm("X", -miniStep, 1800))}
                        className="h-9 rounded-lg bg-white border border-slate-200 hover:bg-slate-50 flex items-center justify-center font-semibold"
                      >
                        <ArrowLeft className="w-3.5 h-3.5 mr-0.5 text-blue-600" /> X-
                      </button>
                      <button
                        onClick={() => run(() => api.jogArm("Y", -miniStep, 1800))}
                        className="h-9 rounded-lg bg-white border border-slate-200 hover:bg-slate-50 flex items-center justify-center font-semibold"
                      >
                        <ArrowDown className="w-3.5 h-3.5 mr-0.5 text-blue-600" /> Y-
                      </button>
                      <button
                        onClick={() => run(() => api.jogArm("X", miniStep, 1800))}
                        className="h-9 rounded-lg bg-white border border-slate-200 hover:bg-slate-50 flex items-center justify-center font-semibold"
                      >
                        X+ <ArrowRight className="w-3.5 h-3.5 ml-0.5 text-blue-600" />
                      </button>
                      <button
                        onClick={() => run(() => api.jogArm("Z", -miniStep, 1200))}
                        className="h-9 rounded-lg bg-white border border-slate-200 hover:bg-slate-50 font-semibold text-emerald-700"
                      >
                        Z-
                      </button>
                    </div>

                    <div className="flex gap-1 bg-slate-200/70 p-0.5 rounded-lg">
                      {[10, 2, 0.5].map((s) => (
                        <button
                          key={s}
                          onClick={() => setMiniStep(s)}
                          className={`flex-1 py-1 rounded-md font-mono text-[11px] ${
                            miniStep === s ? "bg-white font-bold text-blue-700 shadow-2xs" : "text-slate-600"
                          }`}
                        >
                          {s} mm
                        </button>
                      ))}
                    </div>
                  </div>

                  <button
                    disabled={wizardBusy}
                    onClick={() =>
                      run(async () => {
                        setWizardBusy(true);
                        try {
                          const res = await api.touchSave(blockSizeMm);
                          onConfigChange(res.config);
                          setWizardMsg(
                            `Saved! d_radial=${res.d_radial}mm, d_lateral=${res.d_lateral}mm, Pick Z=${res.pick_z}mm`
                          );
                          setWizardStep(3);
                        } finally {
                          setWizardBusy(false);
                        }
                      })
                    }
                    className="w-full py-2.5 rounded-xl bg-emerald-600 hover:bg-emerald-700 disabled:opacity-40 text-white font-semibold"
                  >
                    {wizardBusy ? "Saving..." : "Save Touch Pose"}
                  </button>
                </div>
              )}

              {/* Step 3: 1-Click Test Grasp */}
              {wizardStep === 3 && (
                <div className="space-y-3">
                  <div className="p-3 rounded-xl bg-emerald-50 border border-emerald-200 text-emerald-900 text-xs flex items-start gap-2">
                    <CheckCircle2 className="w-4 h-4 shrink-0 mt-0.5 text-emerald-600" />
                    <div>{wizardMsg || "Calibration saved!"}</div>
                  </div>
                  <div className="grid grid-cols-2 gap-2">
                    <button
                      disabled={wizardBusy}
                      onClick={() =>
                        run(async () => {
                          setWizardBusy(true);
                          try {
                            await api.touchTestGrasp();
                            setWizardMsg("Test grasp completed! Ready for Pick & Place or Tracking.");
                          } finally {
                            setWizardBusy(false);
                          }
                        })
                      }
                      className="py-2.5 rounded-xl bg-blue-600 hover:bg-blue-700 disabled:opacity-40 text-white font-semibold"
                    >
                      {wizardBusy ? "Running..." : "Run 1-Click Test Grasp"}
                    </button>
                    <button
                      onClick={() => setWizardOpen(false)}
                      className="py-2.5 rounded-xl bg-slate-100 hover:bg-slate-200 text-slate-800 font-semibold"
                    >
                      Done
                    </button>
                  </div>
                </div>
              )}

              {wizardMsg && wizardStep !== 3 && (
                <div className="text-[11px] text-blue-700 bg-blue-50 border border-blue-200 rounded-lg px-2.5 py-1.5">
                  {wizardMsg}
                </div>
              )}
            </motion.div>
          </motion.div>
        )}
      </AnimatePresence>
    </div>
  );
};
