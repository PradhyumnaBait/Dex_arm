import React, { useState } from "react";
import { Play, Plus, Send, Trash2 } from "lucide-react";
import { api } from "../api";
import type { ArmStatus, GcodeLog, TeachStep } from "../types";

interface Props {
  mode: "gcode" | "teach";
  arm: ArmStatus;
  logs: GcodeLog[];
  onError: (msg: string) => void;
}

export const GcodeAndTeachPanel: React.FC<Props> = ({ mode, arm, logs, onError }) => {
  const [cmd, setCmd] = useState("M114");
  const [steps, setSteps] = useState<TeachStep[]>([]);

  const run = async (fn: () => Promise<any>) => {
    try {
      await fn();
    } catch (e: any) {
      onError(e?.message || "Command failed");
    }
  };

  if (mode === "gcode") {
    return (
      <div className="flex flex-col gap-2.5 h-full text-xs">
        <div className="flex gap-1.5">
          <input
            value={cmd}
            onChange={(e) => setCmd(e.target.value)}
            onKeyDown={(e) => {
              if (e.key === "Enter" && arm.connected) {
                run(() => api.sendGcode(cmd));
              }
            }}
            placeholder="e.g. G0 X0 Y260 Z110 F3000"
            className="flex-1 bg-white border border-slate-200 rounded-lg px-2.5 py-1.5 font-mono text-slate-900 focus:outline-none focus:border-blue-500"
          />
          <button
            onClick={() => run(() => api.sendGcode(cmd))}
            disabled={!arm.connected}
            className="px-3 py-1.5 rounded-lg bg-blue-600 hover:bg-blue-700 text-white font-semibold disabled:opacity-40 flex items-center gap-1"
          >
            <Send className="w-3.5 h-3.5" />
            Send
          </button>
        </div>

        <div className="flex flex-wrap gap-1">
          {["M1112", "M114", "M888 P6", "M1000", "M1001", "M1002", "M1003"].map((q) => (
            <button
              key={q}
              onClick={() => run(() => api.sendGcode(q))}
              disabled={!arm.connected}
              className="px-2 py-1 rounded-md bg-white hover:bg-slate-100 border border-slate-200 font-mono text-[10px] text-slate-700 disabled:opacity-40"
            >
              {q}
            </button>
          ))}
        </div>

        <div className="flex-1 min-h-[260px] bg-white border border-slate-200 rounded-xl p-2.5 overflow-y-auto font-mono text-[11px] space-y-1 shadow-inner">
          {logs.length === 0 ? (
            <div className="text-slate-400">Serial log empty...</div>
          ) : (
            logs.map((l, idx) => (
              <div key={idx} className="flex gap-2">
                <span
                  className={
                    l.dir === "TX"
                      ? "text-blue-600 font-semibold"
                      : l.dir === "RX"
                        ? "text-emerald-600 font-semibold"
                        : "text-amber-600 font-semibold"
                  }
                >
                  [{l.dir}]
                </span>
                <span className="text-slate-700 break-all">{l.text}</span>
              </div>
            ))
          )}
        </div>
      </div>
    );
  }

  const recordWaypoint = () => {
    setSteps((prev) => [
      ...prev,
      {
        id: crypto.randomUUID(),
        type: "move",
        x: Math.round(arm.position.x),
        y: Math.round(arm.position.y),
        z: Math.round(arm.position.z),
        feedrate: 2000,
      },
    ]);
  };

  const addGripperStep = (action: "release" | "pick" | "neutral") => {
    setSteps((prev) => [...prev, { id: crypto.randomUUID(), type: "gripper", action }]);
  };

  return (
    <div className="flex flex-col gap-2.5 h-full text-xs">
      <div className="grid grid-cols-2 gap-1.5">
        <button
          onClick={recordWaypoint}
          className="py-1.5 px-2 rounded-lg bg-white hover:bg-slate-50 border border-slate-200 text-slate-800 flex items-center justify-center gap-1 font-medium"
        >
          <Plus className="w-3.5 h-3.5 text-blue-600" /> Record Pos
        </button>
        <button
          onClick={() => addGripperStep("release")}
          className="py-1.5 px-2 rounded-lg bg-white hover:bg-slate-50 border border-slate-200 text-slate-700"
        >
          + Release (M1000)
        </button>
        <button
          onClick={() => addGripperStep("pick")}
          className="py-1.5 px-2 rounded-lg bg-white hover:bg-slate-50 border border-slate-200 text-slate-700"
        >
          + Pick (M1001)
        </button>
        <button
          onClick={() =>
            setSteps((p) => [...p, { id: crypto.randomUUID(), type: "delay", seconds: 0.5 }])
          }
          className="py-1.5 px-2 rounded-lg bg-white hover:bg-slate-50 border border-slate-200 text-slate-700"
        >
          + Wait 0.5s
        </button>
      </div>

      <div className="flex-1 min-h-[240px] bg-white border border-slate-200 rounded-xl p-2 overflow-y-auto space-y-1.5">
        {steps.length === 0 ? (
          <div className="text-slate-400 text-center py-8">
            Jog DexArm and click "Record Pos" to build a Teach & Play sequence.
          </div>
        ) : (
          steps.map((s, i) => (
            <div
              key={s.id}
              className="flex items-center justify-between bg-[#F8FAFC] border border-slate-200/80 rounded-lg px-2.5 py-1.5 font-mono text-[11px] text-slate-800"
            >
              <span>
                {i + 1}.{" "}
                {s.type === "move"
                  ? `G0 X${s.x} Y${s.y} Z${s.z}`
                  : s.type === "gripper"
                    ? `GRIPPER ${s.action?.toUpperCase()}`
                    : `DELAY ${s.seconds}s`}
              </span>
              <button
                onClick={() => setSteps((p) => p.filter((x) => x.id !== s.id))}
                className="text-slate-400 hover:text-rose-600"
              >
                <Trash2 className="w-3.5 h-3.5" />
              </button>
            </div>
          ))
        )}
      </div>

      <div className="flex gap-2">
        <button
          onClick={() => setSteps([])}
          className="px-3 py-2 rounded-lg bg-white border border-slate-200 hover:bg-slate-50 text-slate-700 font-medium"
        >
          Clear
        </button>
        <button
          onClick={() => run(() => api.playTeach(steps))}
          disabled={!arm.connected || steps.length === 0}
          className="flex-1 py-2 rounded-lg bg-emerald-600 hover:bg-emerald-700 disabled:opacity-40 text-white font-semibold flex items-center justify-center gap-1.5"
        >
          <Play className="w-3.5 h-3.5 fill-current" /> Play Sequence
        </button>
      </div>
    </div>
  );
};
