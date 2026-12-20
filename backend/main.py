import asyncio
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional

import cv2
import numpy as np
import uvicorn
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from pydantic import BaseModel

from automation_engine import AutomationEngine
from config_store import ConfigStore
from dexarm_controller import DexArmController
from experience_logger import ExperienceLogger
from ml_policy import ResidualPolicyRunner
from vision_engine import VisionEngine, compute_ee_basis, pixel_to_cam_local_mm

app = FastAPI(title="DexArm Studio & Vision Server", version="1.2.0")
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

config_store = ConfigStore()
arm = DexArmController()
vision = VisionEngine(
    config_store,
    pose_provider=lambda: (arm.position["x"], arm.position["y"], arm.position["z"]),
)
exp_logger = ExperienceLogger()
ml_policy = ResidualPolicyRunner()
automation = AutomationEngine(arm, vision, config_store, logger=exp_logger, policy=ml_policy)

_cal_camera_center: Optional[Dict[str, float]] = None
_touch_cal_state: Optional[Dict[str, Any]] = None
_ml_training_active = False


class ConnectReq(BaseModel):
    port: str = "COM8"
    baud: int = 115200
    simulate: bool = False


class MoveReq(BaseModel):
    x: Optional[float] = None
    y: Optional[float] = None
    z: Optional[float] = None
    feedrate: int = 2000
    mode: str = "G0"


class JogReq(BaseModel):
    axis: str
    delta: float
    feedrate: int = 2000


class GripperReq(BaseModel):
    action: str


class WristReq(BaseModel):
    mode: str = "relative"
    value: float = 15.0
    clockwise: bool = True


class GcodeReq(BaseModel):
    cmd: str


class ModuleReq(BaseModel):
    module_type: str


class CameraReq(BaseModel):
    index: int = 1
    virtual: bool = False


class ActiveColorReq(BaseModel):
    color: str


class AutoStartReq(BaseModel):
    colors: Optional[List[str]] = None
    continuous: Optional[bool] = None
    mode: str = "static_sort"


class LockTargetReq(BaseModel):
    track_id: Optional[int] = None


class TouchDetectReq(BaseModel):
    color: Optional[str] = None
    block_size_mm: float = 25.0


class TouchSaveReq(BaseModel):
    block_size_mm: Optional[float] = None


class TeachReq(BaseModel):
    steps: List[Dict[str, Any]]


class HomographyReq(BaseModel):
    pixel_points: List[List[float]]
    robot_points: List[List[float]]


@app.get("/api/health")
def health() -> Dict[str, Any]:
    return {"ok": True}


@app.get("/api/ports")
def list_ports() -> Dict[str, Any]:
    return {"ports": arm.list_ports()}


@app.get("/api/cameras")
def list_cameras() -> Dict[str, Any]:
    return {"cameras": vision.list_cameras()}


@app.get("/api/config")
def get_config() -> Dict[str, Any]:
    return config_store.get()


@app.patch("/api/config")
def update_config(patch: Dict[str, Any]) -> Dict[str, Any]:
    return config_store.update(patch)


@app.post("/api/config/reset")
def reset_config() -> Dict[str, Any]:
    return config_store.reset()


@app.post("/api/arm/connect")
def arm_connect(req: ConnectReq) -> Dict[str, Any]:
    try:
        return arm.connect(req.port, req.baud, simulate=req.simulate)
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))


@app.post("/api/arm/disconnect")
def arm_disconnect() -> Dict[str, Any]:
    return arm.disconnect()


@app.post("/api/arm/home")
def arm_home() -> Dict[str, Any]:
    try:
        return {"position": arm.home(), "status": arm.status()}
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))


@app.post("/api/arm/move")
def arm_move(req: MoveReq) -> Dict[str, Any]:
    try:
        pos = arm.move_to(req.x, req.y, req.z, req.feedrate, req.mode)
        return {"position": pos}
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))


@app.post("/api/arm/jog")
def arm_jog(req: JogReq) -> Dict[str, Any]:
    try:
        pos = arm.jog(req.axis, req.delta, req.feedrate)
        return {"position": pos}
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))


@app.post("/api/arm/module")
def arm_module(req: ModuleReq) -> Dict[str, Any]:
    try:
        arm.set_module_type(req.module_type)
        return {"module_type": arm.module_type}
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))


class PayloadReq(BaseModel):
    payload_g: Optional[float] = None


class TrajectoryReq(BaseModel):
    x: float
    y: float
    z: float
    duration_s: float = 0.0


@app.post("/api/arm/payload")
def arm_payload(req: PayloadReq) -> Dict[str, Any]:
    return {"payload_g": arm.set_payload_g(req.payload_g)}


@app.post("/api/arm/trajectory")
def arm_trajectory(req: TrajectoryReq) -> Dict[str, Any]:
    try:
        return arm.plan_move_trajectory(req.x, req.y, req.z, req.duration_s)
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))


@app.post("/api/arm/gripper")
def arm_gripper(req: GripperReq) -> Dict[str, Any]:
    try:
        state = arm.soft_gripper(req.action)
        return {"gripper_state": state}
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))


@app.post("/api/arm/wrist")
def arm_wrist(req: WristReq) -> Dict[str, Any]:
    try:
        angle = arm.rotary_wrist(req.mode, req.value, req.clockwise)
        return {"wrist_angle": angle}
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))


@app.post("/api/arm/work-height/set")
def set_work_height() -> Dict[str, Any]:
    return {"work_height": arm.set_work_height()}


@app.post("/api/arm/work-height/go")
def go_work_height() -> Dict[str, Any]:
    try:
        return {"position": arm.go_work_height()}
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))


@app.post("/api/arm/gcode")
def send_gcode(req: GcodeReq) -> Dict[str, Any]:
    try:
        lines = []
        for raw in req.cmd.splitlines():
            clean = raw.strip()
            if clean:
                lines.extend(arm.send_raw(clean))
        return {"responses": lines, "logs": arm.get_logs(100)}
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))


@app.post("/api/arm/estop")
def emergency_stop() -> Dict[str, Any]:
    automation.stop()
    arm.emergency_stop()
    return {"stopped": True}


@app.post("/api/camera/open")
def camera_open(req: CameraReq) -> Dict[str, Any]:
    try:
        return vision.open_camera(req.index, virtual=req.virtual)
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))


@app.post("/api/camera/close")
def camera_close() -> Dict[str, Any]:
    return vision.close_camera()


@app.post("/api/camera/active-color")
def set_active_color(req: ActiveColorReq) -> Dict[str, Any]:
    vision.set_active_color(req.color)
    return {"active_color": vision.active_color}


@app.post("/api/vision/lock-target")
def lock_target(req: LockTargetReq) -> Dict[str, Any]:
    tid = vision.lock_target(req.track_id)
    return {"locked_track_id": tid}


@app.post("/api/calibration/move-view")
def move_to_view() -> Dict[str, Any]:
    try:
        vx, vy, vz = config_store.get()["calibration"]["view_pos"]
        pos = arm.move_to(vx, vy, vz, feedrate=2500, mode="G0")
        return {"position": pos}
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))


@app.post("/api/calibration/set-view")
def set_view_pose() -> Dict[str, Any]:
    if not arm.connected:
        raise HTTPException(status_code=400, detail="Connect DexArm first")
    pose = [
        round(float(arm.position["x"]), 1),
        round(float(arm.position["y"]), 1),
        round(float(arm.position["z"]), 1),
    ]
    updated = config_store.update({"calibration": {"view_pos": pose}})
    return {"view_pos": pose, "config": updated}


@app.post("/api/calibration/record-camera-center")
def record_camera_center() -> Dict[str, Any]:
    global _cal_camera_center
    if not arm.connected:
        raise HTTPException(status_code=400, detail="Connect DexArm first")
    pos = arm.position
    _cal_camera_center = {"x": pos["x"], "y": pos["y"], "z": pos["z"]}
    return {"camera_center": _cal_camera_center}


@app.post("/api/calibration/record-gripper-center")
def record_gripper_center() -> Dict[str, Any]:
    global _cal_camera_center
    if not arm.connected:
        raise HTTPException(status_code=400, detail="Connect DexArm first")
    if _cal_camera_center is None:
        raise HTTPException(status_code=400, detail="Record camera center first (Step 1)")
    pos = arm.position
    dx = round(pos["x"] - _cal_camera_center["x"], 2)
    dy = round(pos["y"] - _cal_camera_center["y"], 2)
    updated = config_store.update({
        "calibration": {
            "gripper_offset": {"dx": dx, "dy": dy}
        }
    })
    return {"dx": dx, "dy": dy, "config": updated}


@app.post("/api/calibration/homography")
def compute_homography(req: HomographyReq) -> Dict[str, Any]:
    if len(req.pixel_points) != 4 or len(req.robot_points) != 4:
        raise HTTPException(status_code=400, detail="Exactly 4 pixel points and 4 robot points are required")
    src = np.array(req.pixel_points, dtype=np.float64)
    dst = np.array(req.robot_points, dtype=np.float64)
    H, _ = cv2.findHomography(src, dst)
    if H is None:
        raise HTTPException(status_code=400, detail="Could not compute homography from given points")
    updated = config_store.update({
        "calibration": {
            "mode": "homography",
            "homography": H.tolist(),
            "homography_pixels": req.pixel_points,
            "homography_robots": req.robot_points,
        }
    })
    return {"homography": H.tolist(), "config": updated}


@app.post("/api/calibration/touch/detect")
def touch_cal_detect(req: TouchDetectReq) -> Dict[str, Any]:
    global _touch_cal_state
    if not arm.connected:
        raise HTTPException(status_code=400, detail="Connect DexArm first")
    if not vision.opened:
        raise HTTPException(status_code=400, detail="Open Camera first")

    cfg = config_store.get()
    vx, vy, vz = cfg["calibration"]["view_pos"]
    arm.move_to(vx, vy, vz, feedrate=2800, mode="G0", wait_finish=True)
    dets = vision.wait_for_fresh_frame(time.time(), min_frames=4, timeout=1.5)

    target_color = (req.color or vision.active_color or "blue").lower()
    items = dets.get(target_color, [])
    if not items:
        raise HTTPException(status_code=400, detail=f"No {target_color} block detected in view")

    blk = items[0]
    if blk.get("track_id") is not None:
        vision.lock_target(int(blk["track_id"]))

    w_px = max(10.0, float(blk.get("width_px", 50.0)))
    block_mm = max(5.0, float(req.block_size_mm))
    px_per_mm = round(w_px / block_mm, 3)

    # Auto-measure camera mounting rotation via a safe 15mm radial nudge on physical hardware
    cam_mount_deg = float(cfg["calibration"].get("kinematic", {}).get("cam_mount_deg", 0.0))
    radial_obs, _ = compute_ee_basis(vx, vy)
    if not arm.simulated and not vision.virtual_mode:
        try:
            nx = round(vx + radial_obs[0] * 15.0, 1)
            ny = round(vy + radial_obs[1] * 15.0, 1)
            arm.move_to(nx, ny, vz, feedrate=2200, mode="G0", wait_finish=True)
            dets2 = vision.wait_for_fresh_frame(time.time(), min_frames=4, timeout=1.2)
            items2 = dets2.get(target_color, [])
            if items2:
                b2 = items2[0]
                rx_img = -(float(b2["cx"]) - float(blk["cx"]))
                ry_img = float(b2["cy"]) - float(blk["cy"])
                if (rx_img ** 2 + ry_img ** 2) ** 0.5 >= 10.0:
                    cam_mount_deg = round(float(np.degrees(np.arctan2(rx_img, ry_img))), 1)
        finally:
            arm.move_to(vx, vy, vz, feedrate=2500, mode="G0", wait_finish=True)
            vision.wait_for_fresh_frame(time.time(), min_frames=3, timeout=1.0)

    cfg = config_store.update({
        "calibration": {
            "kinematic": {
                "px_per_mm_ref": px_per_mm,
                "z_ref": vz,
                "cam_mount_deg": cam_mount_deg,
            }
        }
    })

    snap = vision.get_snapshot()
    fw, fh = snap.get("frame_size", [800, 600])
    lat_cam, rad_cam = pixel_to_cam_local_mm(
        float(blk["cx"]), float(blk["cy"]), fw, fh, cfg["calibration"], vz
    )

    # Close gripper slightly so tips form a sharp center pointer for jogging
    arm.set_module_type("rotary soft gripper")
    arm.soft_gripper("pick")

    _touch_cal_state = {
        "color": target_color,
        "block_size_mm": block_mm,
        "px_per_mm": px_per_mm,
        "cam_mount_deg": cam_mount_deg,
        "obs_pose": [arm.position["x"], arm.position["y"], arm.position["z"]],
        "dx_cam": lat_cam,
        "dy_cam": rad_cam,
        "block": blk,
    }
    return {
        "px_per_mm": px_per_mm,
        "cam_mount_deg": cam_mount_deg,
        "block": blk,
        "obs_pose": _touch_cal_state["obs_pose"],
        "config": cfg,
    }


@app.post("/api/calibration/touch/save")
def touch_cal_save(req: TouchSaveReq) -> Dict[str, Any]:
    global _touch_cal_state
    if not arm.connected:
        raise HTTPException(status_code=400, detail="Connect DexArm first")
    if _touch_cal_state is None:
        raise HTTPException(status_code=400, detail="Run Step 1 (Detect Calibration Block) first")

    x_touch = float(arm.position["x"])
    y_touch = float(arm.position["y"])
    z_touch = float(arm.position["z"])
    x_obs, y_obs, z_obs = _touch_cal_state["obs_pose"]

    radial_obs, lateral_obs = compute_ee_basis(x_obs, y_obs)
    wx = x_touch - x_obs
    wy = y_touch - y_obs
    d_radial = round((wx * radial_obs[0] + wy * radial_obs[1]) - _touch_cal_state["dy_cam"], 2)
    d_lateral = round((wx * lateral_obs[0] + wy * lateral_obs[1]) - _touch_cal_state["dx_cam"], 2)

    block_mm = float(req.block_size_mm or _touch_cal_state["block_size_mm"])
    z_pick = round(max(-60.0, z_touch - block_mm / 2.0), 1)
    z_drop = round(z_pick + 3.0, 1)
    z_safe = round(min(160.0, z_touch + 35.0), 1)

    _touch_cal_state["touch_pose"] = [x_touch, y_touch, z_touch]

    updated = config_store.update({
        "calibration": {
            "mode": "kinematic",
            "pick_z": z_pick,
            "drop_z": z_drop,
            "safe_z": z_safe,
            "kinematic": {
                "block_size_mm": block_mm,
                "px_per_mm_ref": _touch_cal_state["px_per_mm"],
                "z_ref": z_obs,
                "d_radial": d_radial,
                "d_lateral": d_lateral,
            },
        }
    })
    arm.soft_gripper("neutral")
    return {
        "d_radial": d_radial,
        "d_lateral": d_lateral,
        "px_per_mm": _touch_cal_state["px_per_mm"],
        "pick_z": z_pick,
        "safe_z": z_safe,
        "config": updated,
    }


@app.post("/api/calibration/touch/test-grasp")
def touch_cal_test_grasp() -> Dict[str, Any]:
    if not arm.connected:
        raise HTTPException(status_code=400, detail="Connect DexArm first")
    cfg = config_store.get()
    cal = cfg["calibration"]
    vx, vy, vz = cal["view_pos"]
    pick_z = float(cal["pick_z"])
    safe_z = float(cal["safe_z"])

    if _touch_cal_state and "touch_pose" in _touch_cal_state:
        tx, ty, _ = _touch_cal_state["touch_pose"]
    else:
        dets = vision.get_detections()
        items = dets.get(vision.active_color, [])
        if not items:
            raise HTTPException(status_code=400, detail="No detected block for test grasp")
        tx, ty = float(items[0]["arm_x"]), float(items[0]["arm_y"])

    arm.move_to(tx, ty, safe_z, feedrate=2800, mode="G0", wait_finish=True)
    arm.soft_gripper("release")
    time.sleep(0.45)
    arm.move_to(tx, ty, pick_z, feedrate=1500, mode="G1", wait_finish=True)
    arm.soft_gripper("pick")
    time.sleep(0.55)
    arm.move_to(tx, ty, safe_z, feedrate=2000, mode="G0", wait_finish=True)
    time.sleep(0.3)
    arm.move_to(tx, ty, pick_z + 2.0, feedrate=1500, mode="G1", wait_finish=True)
    arm.soft_gripper("release")
    time.sleep(0.45)
    arm.move_to(tx, ty, safe_z, feedrate=2000, mode="G0", wait_finish=True)
    arm.soft_gripper("neutral")
    arm.move_to(vx, vy, vz, feedrate=2800, mode="G0", wait_finish=True)
    return {"ok": True, "tested_xy": [tx, ty], "pick_z": pick_z}


@app.post("/api/automation/start")
def auto_start(req: AutoStartReq) -> Dict[str, Any]:
    try:
        return automation.start(colors=req.colors, continuous=req.continuous, mode=req.mode)
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))


@app.post("/api/automation/stop")
def auto_stop() -> Dict[str, Any]:
    return automation.stop()


@app.post("/api/teach/play")
def teach_play(req: TeachReq) -> Dict[str, Any]:
    try:
        automation.run_teach_sequence(req.steps)
        return {"ok": True}
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))


def _ml_snapshot() -> Dict[str, Any]:
    return {
        **ml_policy.status(),
        **exp_logger.stats(),
        "training": _ml_training_active,
    }


@app.get("/api/ml/stats")
def ml_stats() -> Dict[str, Any]:
    return _ml_snapshot()


@app.post("/api/ml/train")
def ml_train(timesteps: int = 4000) -> Dict[str, Any]:
    global _ml_training_active
    if _ml_training_active:
        return {"started": False, "training": True}
    script = Path(__file__).resolve().parent.parent / "sim" / "train_residual_ppo.py"
    if not script.exists():
        raise HTTPException(status_code=404, detail="Training script not found")

    def _run():
        global _ml_training_active
        _ml_training_active = True
        try:
            subprocess.run([sys.executable, str(script), "--timesteps", str(timesteps)], check=False)
            ml_policy.reload()
        finally:
            _ml_training_active = False

    threading.Thread(target=_run, daemon=True).start()
    return {"started": True, "training": True}


@app.post("/api/ml/finetune")
def ml_finetune() -> Dict[str, Any]:
    global _ml_training_active
    if _ml_training_active:
        return {"started": False, "training": True}
    script = Path(__file__).resolve().parent.parent / "sim" / "finetune_from_real.py"
    if not script.exists():
        raise HTTPException(status_code=404, detail="Fine-tune script not found")

    def _run():
        global _ml_training_active
        _ml_training_active = True
        try:
            subprocess.run([sys.executable, str(script)], check=False)
            ml_policy.reload()
        finally:
            _ml_training_active = False

    threading.Thread(target=_run, daemon=True).start()
    return {"started": True, "training": True}


@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket) -> None:
    await ws.accept()
    try:
        while True:
            payload = {
                "arm": arm.status(),
                "vision": vision.get_snapshot(),
                "automation": automation.status(),
                "ml": _ml_snapshot(),
                "logs": arm.get_logs(60),
            }
            await ws.send_json(payload)
            await asyncio.sleep(0.08)
    except WebSocketDisconnect:
        pass
    except Exception:
        pass


if __name__ == "__main__":
    uvicorn.run(app, host="127.0.0.1", port=8765, log_level="warning")
