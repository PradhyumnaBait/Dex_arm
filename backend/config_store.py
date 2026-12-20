import json
from copy import deepcopy
from pathlib import Path
from typing import Any, Dict

CONFIG_PATH = Path(__file__).parent / "config.json"

DEFAULT_CONFIG: Dict[str, Any] = {
    "serial": {
        "port": "COM8",
        "baud": 115200,
    },
    "camera": {
        "index": 1,
        "width": 800,
        "height": 600,
        "flip_h": False,
        "flip_v": False,
    },
    "calibration": {
        "mode": "kinematic",
        "view_pos": [0.0, 250.0, 60.0],
        "x_mult": 300.0,
        "y_mult": 260.0,
        "gripper_offset": {
            "dx": 0.0,
            "dy": 0.0,
            "angle_deg": 0.0,
        },
        "kinematic": {
            "block_size_mm": 25.0,
            "px_per_mm_ref": 5.0,
            "z_ref": 60.0,
            "d_radial": -60.0,
            "d_lateral": 0.0,
            "cam_mount_deg": 0.0,
        },
        "homography": None,
        "homography_pixels": [],
        "homography_robots": [],
        "pick_z": 15.0,
        "drop_z": 15.0,
        "safe_z": 65.0,
        "work_height": 0.0,
    },
    "hsv_presets": {
        "red": {"h_min": 170, "h_max": 6, "s_min": 145, "s_max": 255, "v_min": 80, "v_max": 255},
        "blue": {"h_min": 100, "h_max": 127, "s_min": 125, "s_max": 255, "v_min": 61, "v_max": 255},
        "yellow": {"h_min": 18, "h_max": 35, "s_min": 110, "s_max": 255, "v_min": 100, "v_max": 255},
        "green": {"h_min": 38, "h_max": 85, "s_min": 80, "s_max": 255, "v_min": 60, "v_max": 255},
    },
    "place_positions": {
        "red": [-180.0, 280.0, 45.0],
        "blue": [-180.0, 200.0, 45.0],
        "yellow": [-180.0, 120.0, 45.0],
        "green": [180.0, 200.0, 45.0],
    },
    "automation": {
        "target_colors": ["blue"],
        "feedrate_fast": 3000,
        "feedrate_pick": 1500,
        "open_delay": 0.45,
        "grip_delay": 0.7,
        "neutral_delay": 0.2,
        "min_area": 500,
        "max_area": 180000,
        "shape_filter": "any",
        "align_wrist": False,
        "continuous": False,
        "ml_assist": False,
    },
}


def _deep_merge(base: Dict[str, Any], override: Dict[str, Any]) -> Dict[str, Any]:
    result = deepcopy(base)
    for k, v in override.items():
        if isinstance(v, dict) and isinstance(result.get(k), dict):
            result[k] = _deep_merge(result[k], v)
        else:
            result[k] = v
    return result


class ConfigStore:
    def __init__(self, path: Path = CONFIG_PATH):
        self.path = path
        self._data = self._load()

    def _load(self) -> Dict[str, Any]:
        if self.path.exists():
            try:
                with open(self.path, "r", encoding="utf-8") as f:
                    loaded = json.load(f)
                return _deep_merge(DEFAULT_CONFIG, loaded)
            except Exception:
                pass
        self._save_raw(DEFAULT_CONFIG)
        return deepcopy(DEFAULT_CONFIG)

    def _save_raw(self, data: Dict[str, Any]) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with open(self.path, "w", encoding="utf-8") as f:
            json.dump(data, f, indent=2)

    def get(self) -> Dict[str, Any]:
        return deepcopy(self._data)

    def update(self, patch: Dict[str, Any]) -> Dict[str, Any]:
        self._data = _deep_merge(self._data, patch)
        self._save_raw(self._data)
        return self.get()

    def reset(self) -> Dict[str, Any]:
        self._data = deepcopy(DEFAULT_CONFIG)
        self._save_raw(self._data)
        return self.get()
