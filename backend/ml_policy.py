from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
import math
import numpy as np

try:
    import onnxruntime as ort
except Exception:
    ort = None

MODEL_PATH = Path(__file__).parent / "models" / "residual_policy.onnx"

# Hard safety bounds for residual corrections
MAX_DELTA_XY_MM = 8.0
MAX_DELTA_Z_MM = 4.0
MAX_DELTA_ANGLE_DEG = 10.0


def build_observation(
    u_err_px: float,
    v_err_px: float,
    vx_px: float,
    vy_px: float,
    block_angle_deg: float,
    arm_x: float,
    arm_y: float,
    arm_z: float,
    d_radial: float,
    d_lateral: float,
) -> np.ndarray:
    """Builds the normalized 12-D observation vector matching sim/dexarm_env.py."""
    yaw = math.atan2(arm_x, max(arm_y, 1.0))
    obs = np.array(
        [
            np.clip(u_err_px / 400.0, -1.5, 1.5),
            np.clip(v_err_px / 300.0, -1.5, 1.5),
            np.clip(vx_px / 200.0, -2.0, 2.0),
            np.clip(vy_px / 200.0, -2.0, 2.0),
            np.clip(block_angle_deg / 45.0, -1.0, 1.0),
            np.clip(arm_x / 320.0, -1.2, 1.2),
            np.clip((arm_y - 220.0) / 140.0, -1.5, 1.5),
            np.clip(arm_z / 160.0, -1.0, 1.0),
            math.cos(yaw),
            math.sin(yaw),
            np.clip(d_radial / 100.0, -1.5, 1.5),
            np.clip(d_lateral / 100.0, -1.5, 1.5),
        ],
        dtype=np.float32,
    )
    return obs


class ResidualPolicyRunner:
    """Loads exported ONNX residual policy and predicts bounded grasp refinements."""

    def __init__(self, model_path: Path = MODEL_PATH) -> None:
        self.model_path = model_path
        self._session: Optional[Any] = None
        self._input_name: str = "obs"
        self.reload()

    def reload(self) -> bool:
        self._session = None
        if ort is None or not self.model_path.exists():
            return False
        try:
            sess = ort.InferenceSession(str(self.model_path), providers=["CPUExecutionProvider"])
            self._input_name = sess.get_inputs()[0].name
            self._session = sess
            return True
        except Exception:
            self._session = None
            return False

    @property
    def loaded(self) -> bool:
        return self._session is not None

    def predict_residual(self, obs: np.ndarray) -> Tuple[float, float, float, float]:
        if self._session is None:
            return 0.0, 0.0, 0.0, 0.0
        inp = obs.reshape(1, -1).astype(np.float32)
        raw = self._session.run(None, {self._input_name: inp})[0][0]
        dx = float(np.clip(raw[0], -1.0, 1.0)) * MAX_DELTA_XY_MM
        dy = float(np.clip(raw[1], -1.0, 1.0)) * MAX_DELTA_XY_MM
        dz = float(np.clip(raw[2], -1.0, 1.0)) * MAX_DELTA_Z_MM
        dangle = float(np.clip(raw[3], -1.0, 1.0)) * MAX_DELTA_ANGLE_DEG
        return round(dx, 2), round(dy, 2), round(dz, 2), round(dangle, 2)

    def status(self) -> Dict[str, Any]:
        return {
            "loaded": self.loaded,
            "model_path": str(self.model_path),
            "onnxruntime_available": ort is not None,
        }
