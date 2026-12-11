import threading
import time
from typing import Any, Dict, List, Optional

from config_store import ConfigStore
from dexarm_controller import DexArmController
from vision_engine import VisionEngine


class AutomationEngine:
    def __init__(
        self,
        arm: DexArmController,
        vision: VisionEngine,
        config_store: ConfigStore,
    ) -> None:
        self.arm = arm
        self.vision = vision
        self.config_store = config_store

        self._lock = threading.RLock()
        self._thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()

        self.running = False
        self.phase = "IDLE"
        self.message = "Ready"
        self.active_target: Optional[Dict[str, Any]] = None
        self.cycles_completed = 0
        self.last_error: Optional[str] = None

    def _set_state(self, phase: str, message: str, target: Optional[Dict[str, Any]] = None) -> None:
        self.phase = phase
        self.message = message
        if target is not None:
            self.active_target = target

    def start(self, colors: Optional[List[str]] = None, continuous: Optional[bool] = None) -> Dict[str, Any]:
        with self._lock:
            if self.running:
                return self.status()
            if not self.arm.connected:
                raise RuntimeError("Connect DexArm before starting automation")
            if not self.vision.opened:
                raise RuntimeError("Open Camera before starting automation")

            self._stop_event.clear()
            self.running = True
            self.last_error = None
            self.cycles_completed = 0
            self._thread = threading.Thread(
                target=self._run_loop,
                args=(colors, continuous),
                daemon=True,
            )
            self._thread.start()
            return self.status()

    def stop(self) -> Dict[str, Any]:
        self._stop_event.set()
        self._set_state("STOPPING", "Stopping after current safe step...")
        return self.status()

    def _sleep_cancelable(self, seconds: float) -> bool:
        end = time.time() + max(0.0, seconds)
        while time.time() < end:
            if self._stop_event.is_set() or self.arm.estopped:
                return False
            time.sleep(0.03)
        return not (self._stop_event.is_set() or self.arm.estopped)

    def _run_loop(self, colors_override: Optional[List[str]], continuous_override: Optional[bool]) -> None:
        try:
            cfg = self.config_store.get()
            auto = cfg["automation"]
            cal = cfg["calibration"]
            place_map = cfg["place_positions"]

            target_colors = colors_override or auto.get("target_colors", ["blue"])
            continuous = continuous_override if continuous_override is not None else bool(auto.get("continuous", False))

            vx, vy, vz = cal["view_pos"]
            pick_z = float(cal["pick_z"])
            safe_z = float(cal["safe_z"])
            f_fast = int(auto.get("feedrate_fast", 3000))
            f_pick = int(auto.get("feedrate_pick", 1500))
            open_delay = float(auto.get("open_delay", 0.4))
            grip_delay = float(auto.get("grip_delay", 0.7))
            neutral_delay = float(auto.get("neutral_delay", 0.2))
            align_wrist = bool(auto.get("align_wrist", False))

            self.arm.set_module_type("rotary soft gripper")
            self.arm.rotary_init()

            while not (self._stop_event.is_set() or self.arm.estopped):
                # 1. Move to starting / view position, reset wrist, and perform RELEASE to open gripper
                self._set_state("STARTING", f"Moving to start/view position ({vx}, {vy}, {vz})")
                self.arm.move_to(vx, vy, vz, feedrate=f_fast, mode="G0", wait_finish=True)
                if self._stop_event.is_set() or self.arm.estopped:
                    break
                self.arm.rotary_wrist("absolute", 0.0)

                self._set_state("OPENING_GRIPPER", "Opening soft gripper (M1000 release)")
                self.arm.soft_gripper("release")
                if not self._sleep_cancelable(max(open_delay, 0.45)):
                    break

                # 2. Detect target block in camera coverage area (wait for fresh frame after arm settles)
                self._set_state("DETECTING", f"Scanning camera for {', '.join(target_colors)} block(s)...")
                arrived_ts = time.time()
                detections = self.vision.wait_for_fresh_frame(arrived_ts, timeout=1.5)
                chosen_color = None
                chosen_block = None
                for c in target_colors:
                    items = detections.get(c, [])
                    if items:
                        chosen_color = c
                        chosen_block = items[0]
                        break

                if chosen_block is None or chosen_color is None:
                    self._set_state("NO_TARGET", f"No matching block found for {', '.join(target_colors)}")
                    if continuous:
                        if not self._sleep_cancelable(0.8):
                            break
                        continue
                    break

                tx = float(chosen_block["arm_x"])
                ty = float(chosen_block["arm_y"])
                t_angle = float(chosen_block["angle"])
                px, py, pz = place_map.get(chosen_color, [-180.0, 200.0, pick_z])

                target_info = {
                    "color": chosen_color,
                    "pick": [tx, ty, pick_z],
                    "place": [px, py, pz],
                    "angle": t_angle,
                }

                # 3. Move above target block
                self._set_state("MOVING_TO_BLOCK", f"Moving above {chosen_color} block ({tx}, {ty}, {safe_z})", target_info)
                self.arm.move_to(tx, ty, safe_z, feedrate=f_fast, mode="G0", wait_finish=True)
                if self._stop_event.is_set() or self.arm.estopped:
                    break

                if align_wrist and abs(t_angle) > 1.0:
                    clamped_angle = max(-90.0, min(90.0, t_angle))
                    self._set_state("ALIGNING_WRIST", f"Aligning rotary wrist ({clamped_angle:.1f}°)", target_info)
                    self.arm.rotary_wrist("absolute", clamped_angle)
                    if not self._sleep_cancelable(0.25):
                        break

                # 4. Lower to target block & perform PICK action
                self._set_state("LOWERING", f"Lowering to pick height Z={pick_z}", target_info)
                self.arm.move_to(tx, ty, pick_z, feedrate=f_pick, mode="G1", wait_finish=True)
                if self._stop_event.is_set() or self.arm.estopped:
                    break

                self._set_state("GRIPPING", "Closing soft gripper (M1001 pick)", target_info)
                self.arm.soft_gripper("pick")
                if not self._sleep_cancelable(max(grip_delay, 0.5)):
                    break

                # 5. Lift to safe Z
                self._set_state("LIFTING", f"Lifting block to safe Z={safe_z}", target_info)
                self.arm.move_to(tx, ty, safe_z, feedrate=f_pick, mode="G0", wait_finish=True)
                if self._stop_event.is_set() or self.arm.estopped:
                    break

                # 6. Move to desired drop location
                self._set_state("MOVING_TO_DROP", f"Moving to {chosen_color} drop ({px}, {py}, {safe_z})", target_info)
                self.arm.move_to(px, py, safe_z, feedrate=f_fast, mode="G0", wait_finish=True)
                if self._stop_event.is_set() or self.arm.estopped:
                    break
                self.arm.rotary_wrist("absolute", 0.0)

                self._set_state("LOWERING_DROP", f"Lowering to drop height Z={pz}", target_info)
                self.arm.move_to(px, py, float(pz), feedrate=f_pick, mode="G1", wait_finish=True)
                if self._stop_event.is_set() or self.arm.estopped:
                    break

                # 7. Perform RELEASE action at drop location
                self._set_state("RELEASING", "Opening soft gripper to release (M1000)", target_info)
                self.arm.soft_gripper("release")
                if not self._sleep_cancelable(max(open_delay, 0.45)):
                    break

                # 8. Lift clear, return to starting position, and set neutral
                self.arm.move_to(px, py, safe_z, feedrate=f_pick, mode="G0", wait_finish=True)
                self._set_state("RETURNING", f"Returning to starting position ({vx}, {vy}, {vz})", target_info)
                self.arm.move_to(vx, vy, vz, feedrate=f_fast, mode="G0", wait_finish=True)
                self.arm.soft_gripper("neutral")
                self._sleep_cancelable(neutral_delay)

                self.cycles_completed += 1
                if not continuous:
                    break

            if self._stop_event.is_set():
                self._set_state("STOPPED", "Automation stopped by user")
            elif self.phase != "NO_TARGET":
                self._set_state("COMPLETED", f"Completed {self.cycles_completed} pick-and-place cycle(s)")
        except Exception as exc:
            self.last_error = str(exc)
            self._set_state("ERROR", f"Error: {exc}")
        finally:
            self.running = False

    def run_teach_sequence(self, steps: List[Dict[str, Any]]) -> None:
        if not self.arm.connected:
            raise RuntimeError("Connect DexArm before playing Teach & Play sequence")
        for s in steps:
            if self._stop_event.is_set():
                break
            stype = s.get("type", "move")
            if stype == "move":
                self.arm.move_to(
                    x=s.get("x"),
                    y=s.get("y"),
                    z=s.get("z"),
                    feedrate=int(s.get("feedrate", 2000)),
                )
            elif stype == "gripper":
                self.arm.soft_gripper(s.get("action", "neutral"))
            elif stype == "wrist":
                self.arm.rotary_wrist("absolute", float(s.get("angle", 0)))
            elif stype == "delay":
                time.sleep(float(s.get("seconds", 0.5)))

    def status(self) -> Dict[str, Any]:
        return {
            "running": self.running,
            "phase": self.phase,
            "message": self.message,
            "active_target": self.active_target,
            "cycles_completed": self.cycles_completed,
            "last_error": self.last_error,
        }
