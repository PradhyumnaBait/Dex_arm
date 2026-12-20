import React, { useEffect, useState } from "react";
import { motion, AnimatePresence } from "framer-motion";
import {
  Box,
  Camera,
  Layers,
  OctagonAlert,
  Plug,
  RefreshCw,
  Unplug,
} from "lucide-react";
import { api, WS_URL } from "./api";
import { ControlPanel } from "./components/ControlPanel";
import { DexArm3DViewer } from "./components/DexArm3DViewer";
import { GcodeAndTeachPanel } from "./components/GcodeAndTeachPanel";
import { VisionPanel } from "./components/VisionPanel";
import type {
  AppConfig,
  ArmStatus,
  AutomationStatus,
  GcodeLog,
  MlStatus,
  VisionSnapshot,
  WsPayload,
} from "./types";

const DEFAULT_ARM: ArmStatus = {
  connected: false,
  simulated: false,
  port: "",
  baud: 115200,
  is_homed: false,
  module_type: "rotary soft gripper",
  gripper_state: "neutral",
  wrist_angle: 0,
  work_height: 0,
  position: { x: 0, y: 300, z: 0, e: 0, a: 0, b: 0, c: 0 },
};

const DEFAULT_VISION: VisionSnapshot = {
  opened: false,
  virtual: false,
  index: 1,
  active_color: "blue",
  fps: 0,
  detections: {},
  annotated_b64: null,
  mask_b64: null,
};

const DEFAULT_AUTO: AutomationStatus = {
  running: false,
  phase: "IDLE",
  message: "Ready",
  active_target: null,
  cycles_completed: 0,
  last_error: null,
};

export function App() {
  const [wsConnected, setWsConnected] = useState(false);
  const [arm, setArm] = useState<ArmStatus>(DEFAULT_ARM);
  const [vision, setVision] = useState<VisionSnapshot>(DEFAULT_VISION);
  const [automation, setAutomation] = useState<AutomationStatus>(DEFAULT_AUTO);
  const [ml, setMl] = useState<MlStatus>({
    loaded: false,
    training: false,
    total_episodes: 0,
    successful_episodes: 0,
    failed_episodes: 0,
    success_rate: 0,
    recent_20_rate: 0,
  });
  const [logs, setLogs] = useState<GcodeLog[]>([]);
  const [config, setConfig] = useState<AppConfig | null>(null);

  const [ports, setPorts] = useState<{ device: string; description: string }[]>([]);
  const [selectedPort, setSelectedPort] = useState("");
  const [viewMode, setViewMode] = useState<"split" | "3d" | "vision">("split");
  const [rightTab, setRightTab] = useState<"control" | "gcode" | "teach">("control");
  const [errorMsg, setErrorMsg] = useState<string | null>(null);

  const showError = (msg: string) => {
    setErrorMsg(msg);
    setTimeout(() => setErrorMsg((cur) => (cur === msg ? null : cur)), 4500);
  };

  const refreshPorts = async () => {
    try {
      const res = await api.getPorts();
      setPorts(res.ports);
      if (res.ports.length > 0 && !res.ports.some((p) => p.device === selectedPort)) {
        setSelectedPort(res.ports[0].device);
      } else if (res.ports.length === 0) {
        setSelectedPort("");
      }
    } catch {}
  };

  useEffect(() => {
    if (wsConnected) {
      refreshPorts();
      if (!config) {
        api.getConfig().then(setConfig).catch(() => {});
      }
    }
  }, [wsConnected]);

  useEffect(() => {
    api.getConfig().then(setConfig).catch(() => {});
    refreshPorts();

    let ws: WebSocket | null = null;
    let timer: number | null = null;

    const connectWs = () => {
      ws = new WebSocket(WS_URL);
      ws.onopen = () => setWsConnected(true);
      ws.onclose = () => {
        setWsConnected(false);
        timer = window.setTimeout(connectWs, 1200);
      };
      ws.onmessage = (ev) => {
        try {
          const data: WsPayload = JSON.parse(ev.data);
          setArm(data.arm);
          setVision(data.vision);
          setAutomation(data.automation);
          if (data.ml) setMl(data.ml);
          setLogs(data.logs);
        } catch {}
      };
    };

    connectWs();
    return () => {
      if (timer) clearTimeout(timer);
      ws?.close();
    };
  }, []);

  const handleConnect = async (simulate: boolean) => {
    try {
      await api.connectArm(selectedPort, 115200, simulate);
    } catch (e: any) {
      showError(e?.message || "Failed to connect");
    }
  };

  return (
    <div className="h-screen w-screen flex flex-col bg-[#F4F5F7] text-slate-900 select-none overflow-hidden">
      {/* Top Precision Toolbar */}
      <header className="h-12 shrink-0 border-b border-slate-200/90 bg-white px-4 flex items-center justify-between shadow-2xs">
        <div className="flex items-center gap-3">
          <div className="w-7 h-7 rounded-lg bg-slate-900 text-white flex items-center justify-center font-bold text-xs tracking-tighter">
            DX
          </div>
          <div className="flex items-center gap-2.5">
            <span className="text-sm font-semibold tracking-tight text-slate-900">
              DexArm Vision Studio
            </span>
            <span className="text-[11px] font-medium px-2 py-0.5 rounded-md bg-slate-100 text-slate-600 border border-slate-200/80">
              Rotary Soft Gripper
            </span>
          </div>
        </div>

        {/* Serial Connection & Safety Controls */}
        <div className="flex items-center gap-2 text-xs">
          <div className="flex items-center gap-1.5 px-2.5 py-1 rounded-lg bg-[#F8FAFC] border border-slate-200 text-[11px] font-medium text-slate-600">
            <span
              className={`w-2 h-2 rounded-full ${
                wsConnected ? "bg-emerald-500" : "bg-rose-500"
              }`}
            />
            {wsConnected ? "Server Ready" : "Reconnecting"}
          </div>

          <select
            value={selectedPort}
            onChange={(e) => setSelectedPort(e.target.value)}
            onFocus={refreshPorts}
            disabled={arm.connected}
            className="bg-[#F8FAFC] border border-slate-200 rounded-lg px-2.5 py-1.5 font-mono text-xs text-slate-800 disabled:opacity-50 max-w-[200px]"
          >
            {ports.length === 0 ? (
              <option value="">No COM ports</option>
            ) : (
              ports.map((p) => (
                <option key={p.device} value={p.device}>
                  {p.device} — {p.description}
                </option>
              ))
            )}
          </select>
          <button
            onClick={refreshPorts}
            disabled={arm.connected}
            className="p-1.5 rounded-lg bg-[#F8FAFC] border border-slate-200 hover:bg-slate-100 text-slate-600 disabled:opacity-40"
            title="Refresh COM ports"
          >
            <RefreshCw className="w-3.5 h-3.5" />
          </button>

          {!arm.connected ? (
            <>
              <button
                onClick={() => handleConnect(false)}
                disabled={!selectedPort}
                className="px-3 py-1.5 rounded-lg bg-blue-600 hover:bg-blue-700 disabled:opacity-40 text-white font-semibold flex items-center gap-1.5 shadow-2xs transition"
              >
                <Plug className="w-3.5 h-3.5" /> Connect
              </button>
              <button
                onClick={() => handleConnect(true)}
                className="px-3 py-1.5 rounded-lg bg-white hover:bg-slate-50 border border-slate-200 text-slate-700 font-medium transition"
              >
                Sim Mode
              </button>
            </>
          ) : (
            <button
              onClick={() => api.disconnectArm()}
              className="px-3 py-1.5 rounded-lg bg-amber-50 hover:bg-amber-100 border border-amber-200 text-amber-800 font-semibold flex items-center gap-1.5 transition"
            >
              <Unplug className="w-3.5 h-3.5" />
              Disconnect ({arm.simulated ? "SIM" : arm.port})
            </button>
          )}

          <button
            onClick={() => api.estop()}
            className="ml-1.5 px-3.5 py-1.5 rounded-lg bg-red-600 hover:bg-red-700 active:translate-y-px border border-red-700 border-b-2 border-b-red-800 text-white font-bold flex items-center gap-1.5 shadow-xs transition"
          >
            <OctagonAlert className="w-3.5 h-3.5" /> E-STOP
          </button>
        </div>
      </header>

      {/* Error Toast */}
      <AnimatePresence>
        {errorMsg && (
          <motion.div
            initial={{ opacity: 0, y: -10 }}
            animate={{ opacity: 1, y: 0 }}
            exit={{ opacity: 0, y: -10 }}
            className="fixed top-14 left-1/2 -translate-x-1/2 z-50 px-4 py-2 rounded-xl bg-white border border-rose-300 text-rose-700 text-xs font-medium shadow-lg"
          >
            {errorMsg}
          </motion.div>
        )}
      </AnimatePresence>

      {/* Main Workspace */}
      <div className="flex-1 flex min-h-0">
        {/* Left Navigation Rail */}
        <aside className="w-14 shrink-0 border-r border-slate-200/90 bg-white flex flex-col items-center py-3 gap-2">
          {(
            [
              ["split", Layers, "Split Studio + Vision"],
              ["vision", Camera, "Vision Terminal"],
              ["3d", Box, "3D Workspace"],
            ] as const
          ).map(([id, Icon, title]) => (
            <button
              key={id}
              onClick={() => setViewMode(id)}
              title={title}
              className={`relative w-10 h-10 rounded-xl flex items-center justify-center transition ${
                viewMode === id
                  ? "bg-blue-50 text-blue-600 border border-blue-200"
                  : "text-slate-400 hover:text-slate-800 hover:bg-slate-100"
              }`}
            >
              <Icon className="w-[18px] h-[18px]" />
            </button>
          ))}
        </aside>

        {/* Center Viewport */}
        <main className="flex-1 p-3 min-w-0 min-h-0 flex gap-3">
          {viewMode === "split" && (
            <>
              <div className="w-[38%] min-w-[320px] h-full">
                <DexArm3DViewer
                  arm={arm}
                  detections={vision.detections}
                  placePositions={config?.place_positions || {}}
                  lockedTrackId={vision.locked_track_id}
                  calibration={config?.calibration}
                />
              </div>
              <div className="flex-1 min-w-0 h-full">
                {config && (
                  <VisionPanel
                    arm={arm}
                    vision={vision}
                    automation={automation}
                    ml={ml}
                    config={config}
                    onConfigChange={setConfig}
                    onError={showError}
                  />
                )}
              </div>
            </>
          )}

          {viewMode === "3d" && (
            <div className="w-full h-full">
              <DexArm3DViewer
                arm={arm}
                detections={vision.detections}
                placePositions={config?.place_positions || {}}
                lockedTrackId={vision.locked_track_id}
                calibration={config?.calibration}
              />
            </div>
          )}

          {viewMode === "vision" && config && (
            <div className="w-full h-full">
              <VisionPanel
                arm={arm}
                vision={vision}
                automation={automation}
                ml={ml}
                config={config}
                onConfigChange={setConfig}
                onError={showError}
              />
            </div>
          )}
        </main>

        {/* Right Docked Panel */}
        <aside className="w-[335px] shrink-0 border-l border-slate-200/90 bg-[#F8FAFC] flex flex-col min-h-0">
          <div className="grid grid-cols-3 border-b border-slate-200/90 bg-white text-xs font-medium shrink-0">
            {(
              [
                ["control", "Control Panel"],
                ["gcode", "G-code"],
                ["teach", "Teach & Play"],
              ] as const
            ).map(([id, label]) => (
              <button
                key={id}
                onClick={() => setRightTab(id)}
                className={`py-2.5 border-b-2 transition ${
                  rightTab === id
                    ? "border-blue-600 text-blue-600 font-semibold"
                    : "border-transparent text-slate-500 hover:text-slate-800"
                }`}
              >
                {label}
              </button>
            ))}
          </div>

          <div className="flex-1 overflow-y-auto p-3">
            {rightTab === "control" ? (
              <ControlPanel arm={arm} onError={showError} />
            ) : (
              <GcodeAndTeachPanel mode={rightTab} arm={arm} logs={logs} onError={showError} />
            )}
          </div>
        </aside>
      </div>
    </div>
  );
}

export default App;
