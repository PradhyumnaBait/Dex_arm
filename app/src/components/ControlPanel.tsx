import React, { useState } from "react";
import { motion } from "framer-motion";
import {
  ArrowDown,
  ArrowLeft,
  ArrowRight,
  ArrowUp,
  ArrowUpLeft,
  ArrowUpRight,
  ArrowDownLeft,
  ArrowDownRight,
  Home,
  RotateCcw,
  RotateCw,
} from "lucide-react";
import { api } from "../api";
import type { ArmStatus } from "../types";

interface Props {
  arm: ArmStatus;
  onError: (msg: string) => void;
}

const STEPS = [20, 10, 5, 1, 0.2, 0.1];

export const ControlPanel: React.FC<Props> = ({ arm, onError }) => {
  const [step, setStep] = useState<number>(10);
  const [speed, setSpeed] = useState<number>(2000);
  const [rotMode, setRotMode] = useState<"relative" | "absolute" | "continuous">("relative");
  const [rotValue, setRotValue] = useState<number>(15);

  const run = async (fn: () => Promise<any>) => {
    try {
      await fn();
    } catch (e: any) {
      onError(e?.message || "Command failed");
    }
  };

  const jogXY = async (dx: number, dy: number) => {
    if (dx !== 0) await run(() => api.jogArm("X", dx * step, speed));
    if (dy !== 0) await run(() => api.jogArm("Y", dy * step, speed));
  };

  const keyBtn =
    "h-9 rounded-lg bg-white hover:bg-slate-50 active:bg-slate-100 border border-slate-200 border-b-2 border-b-slate-300 text-slate-700 disabled:opacity-40 flex items-center justify-center font-semibold transition active:translate-y-px";

  return (
    <div className="flex flex-col gap-3 text-xs">
      {/* Axes Readout */}
      <div className="bg-white border border-slate-200/90 rounded-xl p-3 shadow-xs">
        <div className="flex items-center justify-between mb-2">
          <span className="text-[11px] uppercase tracking-wider text-slate-500 font-semibold">
            Axes Position
          </span>
          <span className="text-[10px] font-mono text-slate-400">mm</span>
        </div>
        <div className="grid grid-cols-4 gap-1.5 font-mono tabular-nums">
          {[
            ["X", arm.position.x],
            ["Y", arm.position.y],
            ["Z", arm.position.z],
            ["E", arm.position.e],
          ].map(([label, val]) => (
            <div
              key={String(label)}
              className="bg-[#F8FAFC] border border-slate-200/80 rounded-lg px-2 py-1.5 text-center"
            >
              <div className="text-[10px] font-sans font-medium text-slate-400">{label}</div>
              <div className="text-slate-900 font-semibold">{Number(val).toFixed(1)}</div>
            </div>
          ))}
        </div>
      </div>

      {/* Jog Pad */}
      <div className="bg-white border border-slate-200/90 rounded-xl p-3 shadow-xs">
        <div className="grid grid-cols-4 gap-1.5">
          <button
            onClick={() => jogXY(-1, 1)}
            disabled={!arm.connected}
            className={keyBtn}
            title="X- Y+"
          >
            <ArrowUpLeft className="w-4 h-4 text-slate-500" />
          </button>
          <button
            onClick={() => run(() => api.jogArm("Y", step, speed))}
            disabled={!arm.connected}
            className={keyBtn}
          >
            <ArrowUp className="w-3.5 h-3.5 mr-0.5 text-blue-600" /> Y+
          </button>
          <button
            onClick={() => jogXY(1, 1)}
            disabled={!arm.connected}
            className={keyBtn}
            title="X+ Y+"
          >
            <ArrowUpRight className="w-4 h-4 text-slate-500" />
          </button>
          <button
            onClick={() => run(() => api.jogArm("Z", step, speed))}
            disabled={!arm.connected}
            className={`${keyBtn} text-emerald-700`}
          >
            Z+
          </button>

          <button
            onClick={() => run(() => api.jogArm("X", -step, speed))}
            disabled={!arm.connected}
            className={keyBtn}
          >
            <ArrowLeft className="w-3.5 h-3.5 mr-0.5 text-blue-600" /> X-
          </button>
          <motion.button
            whileTap={{ scale: 0.96 }}
            onClick={() => run(() => api.homeArm())}
            disabled={!arm.connected}
            className="h-9 rounded-lg bg-blue-600 hover:bg-blue-700 border border-blue-700 border-b-2 border-b-blue-800 text-white disabled:opacity-40 flex items-center justify-center font-semibold shadow-xs transition"
          >
            <Home className="w-3.5 h-3.5 mr-1" /> Home
          </motion.button>
          <button
            onClick={() => run(() => api.jogArm("X", step, speed))}
            disabled={!arm.connected}
            className={keyBtn}
          >
            X+ <ArrowRight className="w-3.5 h-3.5 ml-0.5 text-blue-600" />
          </button>
          <button
            onClick={() => run(() => api.moveArm({ z: 0, feedrate: speed }))}
            disabled={!arm.connected}
            className={keyBtn}
          >
            Z0
          </button>

          <button
            onClick={() => jogXY(-1, -1)}
            disabled={!arm.connected}
            className={keyBtn}
            title="X- Y-"
          >
            <ArrowDownLeft className="w-4 h-4 text-slate-500" />
          </button>
          <button
            onClick={() => run(() => api.jogArm("Y", -step, speed))}
            disabled={!arm.connected}
            className={keyBtn}
          >
            <ArrowDown className="w-3.5 h-3.5 mr-0.5 text-blue-600" /> Y-
          </button>
          <button
            onClick={() => jogXY(1, -1)}
            disabled={!arm.connected}
            className={keyBtn}
            title="X+ Y-"
          >
            <ArrowDownRight className="w-4 h-4 text-slate-500" />
          </button>
          <button
            onClick={() => run(() => api.jogArm("Z", -step, speed))}
            disabled={!arm.connected}
            className={`${keyBtn} text-emerald-700`}
          >
            Z-
          </button>
        </div>

        <div className="grid grid-cols-2 gap-1.5 mt-2.5">
          <button
            onClick={() => run(() => api.goWorkHeight())}
            disabled={!arm.connected}
            className="py-1.5 rounded-lg bg-slate-100 hover:bg-slate-200/80 border border-slate-200 text-slate-700 font-medium disabled:opacity-40 transition"
          >
            Go Work Height
          </button>
          <button
            onClick={() => run(() => api.setWorkHeight())}
            disabled={!arm.connected}
            className="py-1.5 rounded-lg bg-slate-100 hover:bg-slate-200/80 border border-slate-200 text-slate-700 font-medium disabled:opacity-40 transition tabular-nums"
          >
            Set Height ({arm.work_height.toFixed(1)})
          </button>
        </div>
      </div>

      {/* Step Length & Speed */}
      <div className="bg-white border border-slate-200/90 rounded-xl p-3 space-y-2.5 shadow-xs">
        <div>
          <div className="text-[11px] font-medium text-slate-500 mb-1.5">Step Length (mm)</div>
          <div className="grid grid-cols-6 gap-1 bg-slate-100 p-1 rounded-lg border border-slate-200/70">
            {STEPS.map((s) => (
              <button
                key={s}
                onClick={() => setStep(s)}
                className={`py-1 rounded-md font-mono text-[11px] tabular-nums transition ${
                  step === s
                    ? "bg-white text-blue-600 font-bold shadow-xs border border-slate-200/80"
                    : "text-slate-600 hover:text-slate-900"
                }`}
              >
                {s}
              </button>
            ))}
          </div>
        </div>
        <div className="flex items-center justify-between gap-2">
          <div>
            <span className="text-slate-600 font-medium">Speed (mm/min)</span>
            <div className="text-[10px] font-mono text-slate-400">
              {(speed / 60).toFixed(0)} mm/s (max 500)
            </div>
          </div>
          <input
            type="number"
            value={speed}
            min={100}
            max={30000}
            step={200}
            onChange={(e) => setSpeed(Math.min(30000, Math.max(60, Number(e.target.value))))}
            className="w-24 bg-[#F8FAFC] border border-slate-200 rounded-lg px-2.5 py-1 text-center font-mono tabular-nums text-slate-900 focus:outline-none focus:border-blue-500"
          />
        </div>
      </div>

      {/* Front End: Rotary Soft Gripper */}
      <div className="bg-white border border-slate-200/90 rounded-xl p-3 space-y-3 shadow-xs">
        <div className="flex items-center justify-between">
          <span className="text-[11px] uppercase tracking-wider text-slate-500 font-semibold">
            Front End
          </span>
          <select
            value={arm.module_type}
            onChange={(e) => run(() => api.setModule(e.target.value))}
            disabled={!arm.connected}
            className="bg-[#F8FAFC] border border-slate-200 rounded-lg px-2 py-1 text-xs font-medium text-slate-800 focus:outline-none focus:border-blue-500"
          >
            <option value="rotary soft gripper">Rotary Soft Gripper</option>
            <option value="rotary air picker">Rotary Air Picker</option>
            <option value="soft gripper">Soft Gripper</option>
            <option value="air picker">Air Picker</option>
            <option value="pen holder">Pen Holder</option>
          </select>
        </div>

        <div>
          <div className="text-[11px] font-medium text-slate-500 mb-1.5">
            Soft Gripper Actions
          </div>
          <div className="grid grid-cols-4 gap-1.5">
            {(
              [
                ["release", "Release", "M1000"],
                ["pick", "Pick", "M1001"],
                ["neutral", "Neutral", "M1002"],
                ["off", "Off", "M1003"],
              ] as const
            ).map(([act, label, code]) => {
              const active = arm.gripper_state === act;
              return (
                <motion.button
                  key={act}
                  whileTap={{ scale: 0.95 }}
                  onClick={() => run(() => api.gripper(act))}
                  disabled={!arm.connected}
                  title={code}
                  className={`py-2 rounded-lg font-semibold transition border ${
                    active
                      ? act === "pick"
                        ? "bg-emerald-50 border-emerald-500 text-emerald-700 shadow-xs"
                        : act === "release"
                          ? "bg-blue-50 border-blue-500 text-blue-700 shadow-xs"
                          : act === "neutral"
                            ? "bg-amber-50 border-amber-500 text-amber-700 shadow-xs"
                            : "bg-slate-100 border-slate-400 text-slate-800"
                      : "bg-[#F8FAFC] border-slate-200 text-slate-600 hover:bg-slate-100"
                  } disabled:opacity-40`}
                >
                  <div>{label}</div>
                  <div className="text-[9px] opacity-70 font-mono">{code}</div>
                </motion.button>
              );
            })}
          </div>
        </div>

        {/* Rotary Wrist */}
        <div className="pt-2 border-t border-slate-100">
          <div className="flex items-center justify-between mb-1.5">
            <span className="text-[11px] font-medium text-slate-500">Rotary Wrist (M2101)</span>
            <span className="font-mono tabular-nums text-[11px] font-semibold text-blue-600">
              {arm.wrist_angle.toFixed(1)}°
            </span>
          </div>
          <div className="grid grid-cols-3 gap-1 bg-slate-100 p-0.5 rounded-lg mb-2">
            {(["relative", "absolute", "continuous"] as const).map((m) => (
              <button
                key={m}
                onClick={() => setRotMode(m)}
                className={`py-1 rounded-md capitalize text-[11px] transition ${
                  rotMode === m
                    ? "bg-white text-slate-900 font-semibold shadow-xs"
                    : "text-slate-500 hover:text-slate-800"
                }`}
              >
                {m}
              </button>
            ))}
          </div>
          <div className="flex items-center gap-1.5">
            <button
              onClick={() => run(() => api.wrist(rotMode, rotValue, false))}
              disabled={!arm.connected}
              className="flex-1 py-1.5 rounded-lg bg-[#F8FAFC] hover:bg-slate-100 border border-slate-200 text-slate-700 font-medium disabled:opacity-40 flex items-center justify-center gap-1"
            >
              <RotateCcw className="w-3.5 h-3.5" /> CCW
            </button>
            <input
              type="number"
              value={rotValue}
              onChange={(e) => setRotValue(Number(e.target.value))}
              className="w-16 bg-[#F8FAFC] border border-slate-200 rounded-lg py-1 text-center font-mono tabular-nums text-slate-900"
            />
            <button
              onClick={() => run(() => api.wrist(rotMode, rotValue, true))}
              disabled={!arm.connected}
              className="flex-1 py-1.5 rounded-lg bg-[#F8FAFC] hover:bg-slate-100 border border-slate-200 text-slate-700 font-medium disabled:opacity-40 flex items-center justify-center gap-1"
            >
              CW <RotateCw className="w-3.5 h-3.5" />
            </button>
          </div>
        </div>
      </div>
    </div>
  );
};
