import math
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

from config_store import ConfigStore
from dexarm_controller import DexArmController
from experience_logger import ExperienceLogger
from ml_policy import ResidualPolicyRunner, build_observation
from vision_engine import VisionEngine


def clamp_annular_workspace(x: float, y: float, z: float) -> Tuple[float, float, float]:
    """Clamps servo target safely onto DexArm's annular workspace R in [140, 320], |yaw| <= 108 deg."""
    r = math.hypot(x, y)
    if r < 1e-3:
        x, y, r = 0.0, 140.0, 140.0
    if r < 140.0:
        scale = 140.0 / r
        x, y = x * scale, y * scale
    elif r > 320.0:
        scale = 320.0 / r
        x, y = x * scale, y * scale

    yaw = math.degrees(math.atan2(x, y))
    if abs(yaw) > 108.0:
        clamped_rad = math.radians(108.0 if yaw > 0 else -108.0)
        r_now = math.hypot(x, y)
        x = r_now * math.sin(clamped_rad)
        y = r_now * math.cos(clamped_rad)

    z = max(-60.0, min(160.0, z))
    return round(x, 2), round(y, 2), round(z, 2)


class AutomationEngine:
    def __init__(
        self,
        arm: DexArmController,
        vision: VisionEngine,
        config_store: ConfigStore,
        logger: Optional[ExperienceLogger] = None,
        policy: Optional[ResidualPolicyRunner] = None,
    ) -> None:
        self.arm = arm
        self.vision = vision
        self.config_store = config_store
        self.logger = logger or ExperienceLogger()
        self.policy = policy or ResidualPolicyRunner()

        self._lock = threading.RLock()
        self._thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()

        self.running = False
        self.mode = "static_sort"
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

    def start(
        self,
        colors: Optional[List[str]] = None,
        continuous: Optional[bool] = None,
        mode: str = "static_sort",
    ) -> Dict[str, Any]:
        with self._lock:
            if self.running:
                return self.status()
            if not self.arm.connected:
                raise RuntimeError("Connect DexArm before starting automation")
            if not self.vision.opened:
                raise RuntimeError("Open Camera before starting automation")

            self._stop_event.clear()
            self.running = True
            self.mode = mode
            self.last_error = None
            self.cycles_completed = 0
            self._thread = threading.Thread(
                target=self._dispatch,
                args=(colors, continuous, mode),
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

    def _dispatch(
        self,
        colors_override: Optional[List[str]],
        continuous_override: Optional[bool],
        mode: str,
    ) -> None:
        if mode == "track_follow":
            self._run_track_follow(colors_override)
        elif mode == "track_autopick":
            self._run_track_autopick(colors_override)
        else:
            self._run_pick_and_place(colors_override, continuous_override=continuous_override, mode_name="static_sort")

    def _ensure_locked_target(self, target_colors: List[str]) -> Optional[Dict[str, Any]]:
        locked = self.vision.get_locked_target()
        if locked is not None:
            return locked
        dets = self.vision.get_detections()
        for c in target_colors:
            items = dets.get(c, [])
            if items:
                self.vision.lock_target(items[0]["track_id"])
                return self.vision.get_locked_target()
        return None

    def _run_track_follow(
        self,
        colors_override: Optional[List[str]],
    ) -> None:
        """Continuously tracks & follows the locked block strictly at View Pose height (vz)."""
        try:
            cfg = self.config_store.get()
            auto = cfg["automation"]
            cal = cfg["calibration"]
            place_map = cfg["place_positions"]
            target_colors = colors_override or auto.get("target_colors", ["blue"])

            vx, vy, vz = cal["view_pos"]
            follow_z = float(vz)
            f_fast = int(auto.get("feedrate_fast", 3000))
            open_delay = float(auto.get("open_delay", 0.45))

            self.arm.set_module_type("rotary soft gripper")
            self.arm.rotary_init()
            self._set_state("STARTING", f"Holding View Pose height Z={follow_z:.1f}mm for tracking")
            self.arm.move_to(vx, vy, follow_z, feedrate=f_fast, mode="G0", wait_finish=True)
            self.arm.soft_gripper("release")
            if not self._sleep_cancelable(open_delay):
                return
            self.arm.soft_gripper("neutral")

            prev_ex, prev_ey = 0.0, 0.0
            kp = 0.55
            kd = 0.12
            deadband_mm = 2.5
            max_step_mm = 12.0

            while not (self._stop_event.is_set() or self.arm.estopped):
                tick_start = time.time()
                locked = self._ensure_locked_target(target_colors)
                if locked is None:
                    self._set_state("SEARCHING", "Waiting for target block at View Pose height...")
                    if not self._sleep_cancelable(0.1):
                        break
                    continue

                tx = float(locked.get("cam_target_x", locked["arm_x"]))
                ty = float(locked.get("cam_target_y", locked["arm_y"]))
                cur_x = float(self.arm.position["x"])
                cur_y = float(self.arm.position["y"])
                ex = tx - cur_x
                ey = ty - cur_y
                err_dist = math.hypot(ex, ey)

                self._set_state(
                    "TRACKING",
                    f"Camera tracking #{locked['track_id']} {locked['color'].upper()} at Z={follow_z:.1f}mm · err {err_dist:.1f}mm",
                    {
                        "color": locked["color"],
                        "pick": [float(locked["arm_x"]), float(locked["arm_y"]), cal["pick_z"]],
                        "place": place_map.get(locked["color"], [-180, 200, cal["pick_z"]]),
                        "angle": locked["angle"],
                    },
                )

                if err_dist >= deadband_mm:
                    step_x = kp * ex + kd * (ex - prev_ex)
                    step_y = kp * ey + kd * (ey - prev_ey)
                    step_mag = math.hypot(step_x, step_y)
                    if step_mag > max_step_mm:
                        scale = max_step_mm / step_mag
                        step_x *= scale
                        step_y *= scale
                    nx, ny, nz = clamp_annular_workspace(cur_x + step_x, cur_y + step_y, follow_z)
                    self.arm.move_to(nx, ny, nz, feedrate=2800, mode="G1", wait_finish=False)

                prev_ex, prev_ey = ex, ey
                elapsed = time.time() - tick_start
                if elapsed < 0.08:
                    time.sleep(0.08 - elapsed)

            if self._stop_event.is_set():
                self.arm.soft_gripper("neutral")
                self._set_state("STOPPED", "Tracking stopped by user")
        except Exception as exc:
            self.last_error = str(exc)
            self._set_state("ERROR", f"Error: {exc}")
        finally:
            self.running = False

    def _run_track_autopick(
        self,
        colors_override: Optional[List[str]],
    ) -> None:
        """
        2-Stage Track & Auto-Pick:
          1. Aligns CAMERA CENTER over the detected/locked block at View Pose height (vz).
          2. Goes back by calibrated camera-to-gripper offset (~6 cm / d_radial, d_lateral)
             to align GRIPPER CENTER over the block, then picks & places cleanly.
        """
        try:
            cfg = self.config_store.get()
            auto = cfg["automation"]
            cal = cfg["calibration"]
            place_map = cfg["place_positions"]
            target_colors = colors_override or auto.get("target_colors", ["blue"])

            vx, vy, vz = cal["view_pos"]
            follow_z = float(vz)
            pick_z = float(cal["pick_z"])
            safe_z = float(cal["safe_z"])
            travel_z = max(safe_z, follow_z)
            f_fast = int(auto.get("feedrate_fast", 3000))
            f_pick = int(auto.get("feedrate_pick", 1500))
            open_delay = float(auto.get("open_delay", 0.45))
            grip_delay = float(auto.get("grip_delay", 0.7))
            neutral_delay = float(auto.get("neutral_delay", 0.2))
            align_wrist = bool(auto.get("align_wrist", False))

            self.arm.set_module_type("rotary soft gripper")
            self.arm.rotary_init()
            self._set_state("STARTING", f"Moving to View Pose Z={follow_z:.1f}mm & opening gripper")
            self.arm.move_to(vx, vy, follow_z, feedrate=f_fast, mode="G0", wait_finish=True)
            self.arm.rotary_wrist("absolute", 0.0)
            self.arm.soft_gripper("release")
            if not self._sleep_cancelable(open_delay):
                return

            # Stage 1: Center CAMERA over the block at View Pose height (skip loop in static virtual cam)
            self._set_state("TRACKING", "Centering camera over target block...")
            deadline = time.time() + 4.0
            chosen_block = None
            prev_ex, prev_ey = 0.0, 0.0
            while not self.vision.virtual_mode and time.time() < deadline and not (self._stop_event.is_set() or self.arm.estopped):
                tick_start = time.time()
                locked = self._ensure_locked_target(target_colors)
                if locked is None:
                    if not self._sleep_cancelable(0.08):
                        return
                    continue
                chosen_block = locked
                cam_tx = float(locked.get("cam_target_x", locked["arm_x"]))
                cam_ty = float(locked.get("cam_target_y", locked["arm_y"]))
                cur_x = float(self.arm.position["x"])
                cur_y = float(self.arm.position["y"])
                ex = cam_tx - cur_x
                ey = cam_ty - cur_y
                err_dist = math.hypot(ex, ey)
                self._set_state("TRACKING", f"Aligning camera over #{locked['track_id']} · err {err_dist:.1f}mm")
                if err_dist <= 3.0:
                    break
                step_x = 0.6 * ex + 0.1 * (ex - prev_ex)
                step_y = 0.6 * ey + 0.1 * (ey - prev_ey)
                mag = math.hypot(step_x, step_y)
                if mag > 15.0:
                    step_x *= 15.0 / mag
                    step_y *= 15.0 / mag
                nx, ny, nz = clamp_annular_workspace(cur_x + step_x, cur_y + step_y, follow_z)
                self.arm.move_to(nx, ny, nz, feedrate=2800, mode="G1", wait_finish=True)
                prev_ex, prev_ey = ex, ey
                elapsed = time.time() - tick_start
                if elapsed < 0.08:
                    time.sleep(0.08 - elapsed)

            if self._stop_event.is_set() or self.arm.estopped:
                return

            # Take final settled reading at View Pose height
            fresh = self.vision.wait_for_fresh_frame(time.time(), min_frames=3, timeout=1.0)
            locked_final = self.vision.get_locked_target()
            if locked_final is not None:
                chosen_block = locked_final
            elif chosen_block is None:
                for c in target_colors:
                    if fresh.get(c):
                        chosen_block = fresh[c][0]
                        break

            if chosen_block is None:
                self._set_state("NO_TARGET", f"No matching block found for {', '.join(target_colors)}")
                return

            chosen_color = chosen_block["color"]
            # Gripper target = camera-centered position shifted back by (d_radial ~ -60mm, d_lateral)
            tx, ty, _ = clamp_annular_workspace(
                float(chosen_block["arm_x"]), float(chosen_block["arm_y"]), pick_z
            )
            t_angle = float(chosen_block["angle"])
            px, py, pz = place_map.get(chosen_color, [-180.0, 200.0, pick_z])

            target_info = {
                "color": chosen_color,
                "pick": [tx, ty, pick_z],
                "place": [px, py, pz],
                "angle": t_angle,
            }

            # Stage 2: Shift back (~6 cm) to align Gripper Center over block & pick/place
            self._set_state("ALIGNING_GRIPPER", f"Shifting to gripper target ({tx}, {ty}) ~6cm back", target_info)
            self.arm.move_to(tx, ty, travel_z, feedrate=f_fast, mode="G0", wait_finish=True)
            if self._stop_event.is_set() or self.arm.estopped:
                return

            if align_wrist and abs(t_angle) > 1.0:
                clamped_angle = max(-90.0, min(90.0, t_angle))
                self.arm.rotary_wrist("absolute", clamped_angle)
                if not self._sleep_cancelable(0.25):
                    return

            self._set_state("LOWERING", f"Lowering to pick height Z={pick_z}", target_info)
            self.arm.move_to(tx, ty, pick_z, feedrate=f_pick, mode="G1", wait_finish=True)
            if self._stop_event.is_set() or self.arm.estopped:
                return

            self._set_state("GRIPPING", "Closing soft gripper (M1001 pick)", target_info)
            self.arm.soft_gripper("pick")
            if not self._sleep_cancelable(max(grip_delay, 0.5)):
                return

            self._set_state("LIFTING", f"Lifting block to safe Z={travel_z}", target_info)
            self.arm.move_to(tx, ty, travel_z, feedrate=f_pick, mode="G0", wait_finish=True)
            self._set_state("MOVING_TO_DROP", f"Moving to {chosen_color} drop ({px}, {py})", target_info)
            self.arm.move_to(px, py, travel_z, feedrate=f_fast, mode="G0", wait_finish=True)
            self.arm.rotary_wrist("absolute", 0.0)
            self._set_state("LOWERING_DROP", f"Lowering to drop Z={pz}", target_info)
            self.arm.move_to(px, py, float(pz), feedrate=f_pick, mode="G1", wait_finish=True)
            self._set_state("RELEASING", "Opening soft gripper (M1000 release)", target_info)
            self.arm.soft_gripper("release")
            if not self._sleep_cancelable(max(open_delay, 0.45)):
                return

            self.arm.move_to(px, py, travel_z, feedrate=f_pick, mode="G0", wait_finish=True)
            self._set_state("RETURNING", f"Returning to View Pose ({vx}, {vy}, {follow_z})", target_info)
            self.arm.move_to(vx, vy, follow_z, feedrate=f_fast, mode="G0", wait_finish=True)
            self.arm.soft_gripper("neutral")

            self.cycles_completed += 1
            self.vision.lock_target(None)
            self._set_state("COMPLETED", f"Aligned camera, shifted to gripper & placed {chosen_color} block", target_info)
        except Exception as exc:
            self.last_error = str(exc)
            self._set_state("ERROR", f"Error: {exc}")
        finally:
            self.running = False

    def _run_pick_and_place(
        self,
        colors_override: Optional[List[str]],
        continuous_override: Optional[bool],
        mode_name: str = "static_sort",
    ) -> None:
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
            travel_z = max(safe_z, float(vz))
            f_fast = int(auto.get("feedrate_fast", 3000))
            f_pick = int(auto.get("feedrate_pick", 1500))
            open_delay = float(auto.get("open_delay", 0.45))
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

                # 2. Detect target block (use locked target first if one is locked)
                self._set_state("DETECTING", f"Scanning camera for {', '.join(target_colors)} block(s)...")
                arrived_ts = time.time()
                detections = self.vision.wait_for_fresh_frame(arrived_ts, min_frames=4, timeout=1.5)
                chosen_color = None
                chosen_block = self.vision.get_locked_target()
                if chosen_block is not None:
                    chosen_color = chosen_block["color"]
                else:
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

                # Apply bounded Residual ML refinement if enabled & model loaded
                a_base = [tx, ty, pick_z, t_angle]
                delta_a = [0.0, 0.0, 0.0, 0.0]
                pick_z_eff = pick_z
                if auto.get("ml_assist") and self.policy.loaded:
                    kin = cal.get("kinematic", {})
                    obs = build_observation(
                        u_err_px=float(chosen_block["cx"]) - 400.0,
                        v_err_px=float(chosen_block["cy"]) - 300.0,
                        vx_px=float(chosen_block.get("vx_px", 0.0)),
                        vy_px=float(chosen_block.get("vy_px", 0.0)),
                        block_angle_deg=t_angle,
                        arm_x=float(self.arm.position["x"]),
                        arm_y=float(self.arm.position["y"]),
                        arm_z=float(self.arm.position["z"]),
                        d_radial=float(kin.get("d_radial", 0.0)),
                        d_lateral=float(kin.get("d_lateral", 0.0)),
                    )
                    dx_ml, dy_ml, dz_ml, dang_ml = self.policy.predict_residual(obs)
                    delta_a = [dx_ml, dy_ml, dz_ml, dang_ml]
                    tx = round(tx + dx_ml, 1)
                    ty = round(ty + dy_ml, 1)
                    pick_z_eff = round(pick_z + dz_ml, 1)
                    t_angle = round(t_angle + dang_ml, 1)

                a_final = [tx, ty, pick_z_eff, t_angle]
                frame_before = self.vision.get_latest_annotated_bytes()
                obs_pose = [float(self.arm.position["x"]), float(self.arm.position["y"]), float(self.arm.position["z"])]
                blk_uv = [float(chosen_block["cx"]), float(chosen_block["cy"])]
                blk_vel = [float(chosen_block.get("vx_px", 0.0)), float(chosen_block.get("vy_px", 0.0))]

                target_info = {
                    "color": chosen_color,
                    "pick": [tx, ty, pick_z_eff],
                    "place": [px, py, pz],
                    "angle": t_angle,
                    "delta_a": delta_a,
                }

                # 3. Move above target block
                self._set_state("MOVING_TO_BLOCK", f"Moving above {chosen_color} block ({tx}, {ty}, {travel_z})", target_info)
                self.arm.move_to(tx, ty, travel_z, feedrate=f_fast, mode="G0", wait_finish=True)
                if self._stop_event.is_set() or self.arm.estopped:
                    break

                if align_wrist and abs(t_angle) > 1.0:
                    clamped_angle = max(-90.0, min(90.0, t_angle))
                    self._set_state("ALIGNING_WRIST", f"Aligning rotary wrist ({clamped_angle:.1f}°)", target_info)
                    self.arm.rotary_wrist("absolute", clamped_angle)
                    if not self._sleep_cancelable(0.25):
                        break

                # 4. Lower to target block & perform PICK action
                self._set_state("LOWERING", f"Lowering to pick height Z={pick_z_eff}", target_info)
                self.arm.move_to(tx, ty, pick_z_eff, feedrate=f_pick, mode="G1", wait_finish=True)
                if self._stop_event.is_set() or self.arm.estopped:
                    break

                self._set_state("GRIPPING", "Closing soft gripper (M1001 pick)", target_info)
                self.arm.soft_gripper("pick")
                if not self._sleep_cancelable(max(grip_delay, 0.5)):
                    break

                # 5. Lift to travel Z
                self._set_state("LIFTING", f"Lifting block to safe Z={travel_z}", target_info)
                self.arm.move_to(tx, ty, travel_z, feedrate=f_pick, mode="G0", wait_finish=True)
                if self._stop_event.is_set() or self.arm.estopped:
                    break

                # 6. Move to desired drop location
                self._set_state("MOVING_TO_DROP", f"Moving to {chosen_color} drop ({px}, {py}, {travel_z})", target_info)
                self.arm.move_to(px, py, travel_z, feedrate=f_fast, mode="G0", wait_finish=True)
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

                # 8. Lift clear, return to starting position, set neutral, and auto-verify outcome
                self.arm.move_to(px, py, travel_z, feedrate=f_pick, mode="G0", wait_finish=True)
                self._set_state("RETURNING", f"Returning to starting position ({vx}, {vy}, {vz})", target_info)
                self.arm.move_to(vx, vy, vz, feedrate=f_fast, mode="G0", wait_finish=True)
                self.arm.soft_gripper("neutral")
                self._sleep_cancelable(neutral_delay)

                # Post-cycle visual verification (only mark missed if physical camera still sees block at same spot)
                post_dets = self.vision.wait_for_fresh_frame(time.time(), min_frames=3, timeout=0.8)
                frame_after = self.vision.get_latest_annotated_bytes()
                still_there = False
                if not self.vision.virtual_mode:
                    for b in post_dets.get(chosen_color, []):
                        if math.hypot(float(b["arm_x"]) - a_base[0], float(b["arm_y"]) - a_base[1]) < 22.0:
                            still_there = True
                            break
                self.logger.log_episode(
                    color=chosen_color,
                    block_uv=blk_uv,
                    block_vel_px=blk_vel,
                    block_angle=a_base[3],
                    arm_pose=obs_pose,
                    a_base=a_base,
                    delta_a=delta_a,
                    a_final=a_final,
                    success=0 if still_there else 1,
                    mode=mode_name,
                    frame_before_jpg=frame_before,
                    frame_after_jpg=frame_after,
                )

                self.cycles_completed += 1
                if mode_name == "track_autopick":
                    self.vision.lock_target(None)
                    break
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
            "mode": self.mode,
            "phase": self.phase,
            "message": self.message,
            "active_target": self.active_target,
            "cycles_completed": self.cycles_completed,
            "last_error": self.last_error,
        }
