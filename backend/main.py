import asyncio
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
from vision_engine import VisionEngine

app = FastAPI(title="DexArm Studio & Vision Server", version="1.0.0")
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

config_store = ConfigStore()
arm = DexArmController()
vision = VisionEngine(config_store)
automation = AutomationEngine(arm, vision, config_store)

_cal_camera_center: Optional[Dict[str, float]] = None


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


@app.post("/api/calibration/move-view")
def move_to_view() -> Dict[str, Any]:
    try:
        vx, vy, vz = config_store.get()["calibration"]["view_pos"]
        pos = arm.move_to(vx, vy, vz, feedrate=2500, mode="G0")
        return {"position": pos}
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))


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


@app.post("/api/automation/start")
def auto_start(req: AutoStartReq) -> Dict[str, Any]:
    try:
        return automation.start(colors=req.colors, continuous=req.continuous)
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


@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket) -> None:
    await ws.accept()
    try:
        while True:
            payload = {
                "arm": arm.status(),
                "vision": vision.get_snapshot(),
                "automation": automation.status(),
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
