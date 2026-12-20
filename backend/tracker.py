import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

import numpy as np


@dataclass
class Track:
    track_id: int
    color: str
    # State vector [u, v, du, dv]
    x: np.ndarray
    P: np.ndarray
    angle: float = 0.0
    area: float = 0.0
    shape: str = "square"
    box: List[List[int]] = field(default_factory=list)
    width_px: float = 40.0
    arm_x: float = 0.0
    arm_y: float = 250.0
    cam_target_x: float = 0.0
    cam_target_y: float = 250.0
    hits: int = 1
    missed: int = 0

    def predict(self, dt: float = 0.033) -> Tuple[float, float]:
        F = np.array(
            [
                [1.0, 0.0, dt, 0.0],
                [0.0, 1.0, 0.0, dt],
                [0.0, 0.0, 0.92, 0.0],
                [0.0, 0.0, 0.0, 0.92],
            ],
            dtype=np.float64,
        )
        Q = np.diag([2.0, 2.0, 25.0, 25.0])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        return float(self.x[0]), float(self.x[1])

    def update(self, det: Dict[str, Any]) -> None:
        z = np.array([float(det["cx"]), float(det["cy"])], dtype=np.float64)
        H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]], dtype=np.float64)
        R = np.diag([4.0, 4.0])
        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(4) - K @ H) @ self.P

        self.angle = float(det["angle"])
        self.area = float(det["area"])
        self.shape = str(det["shape"])
        self.box = det["box"]
        self.width_px = float(det.get("width_px", 40.0))
        self.arm_x = float(det["arm_x"])
        self.arm_y = float(det["arm_y"])
        self.cam_target_x = float(det.get("cam_target_x", self.arm_x))
        self.cam_target_y = float(det.get("cam_target_y", self.arm_y))
        self.hits += 1
        self.missed = 0


class SortTracker:
    """Lightweight SORT tracker (4-state Constant-Velocity Kalman Filter + min-cost association)."""

    def __init__(self, max_distance_px: float = 95.0, max_missed: int = 12) -> None:
        self.max_distance_px = max_distance_px
        self.max_missed = max_missed
        self._next_id = 1
        self._tracks: List[Track] = []
        self.locked_track_id: Optional[int] = None

    def lock(self, track_id: Optional[int]) -> Optional[int]:
        self.locked_track_id = track_id
        return self.locked_track_id

    def update(self, detections_by_color: Dict[str, List[Dict[str, Any]]], dt: float = 0.033) -> Dict[str, List[Dict[str, Any]]]:
        # 1. Predict all active tracks forward
        for trk in self._tracks:
            trk.predict(dt)

        matched_tracks = set()
        matched_dets = set()  # (color, idx)

        # Build flat detection list
        flat_dets: List[Tuple[str, int, Dict[str, Any]]] = []
        for color, items in detections_by_color.items():
            for idx, det in enumerate(items):
                flat_dets.append((color, idx, det))

        # 2. Greedy minimum-distance association within matching color
        pairs: List[Tuple[float, int, int]] = []
        for ti, trk in enumerate(self._tracks):
            for di, (color, _idx, det) in enumerate(flat_dets):
                if trk.color != color:
                    continue
                dist = math.hypot(float(trk.x[0]) - float(det["cx"]), float(trk.x[1]) - float(det["cy"]))
                if dist <= self.max_distance_px:
                    pairs.append((dist, ti, di))
        pairs.sort(key=lambda p: p[0])

        for _dist, ti, di in pairs:
            if ti in matched_tracks or di in matched_dets:
                continue
            matched_tracks.add(ti)
            matched_dets.add(di)
            self._tracks[ti].update(flat_dets[di][2])

        # 3. Age unmatched tracks; drop expired ones
        surviving: List[Track] = []
        for ti, trk in enumerate(self._tracks):
            if ti not in matched_tracks:
                trk.missed += 1
            if trk.missed <= self.max_missed:
                surviving.append(trk)
            elif self.locked_track_id == trk.track_id:
                self.locked_track_id = None
        self._tracks = surviving

        # 4. Spawn new tracks for unmatched detections
        for di, (color, _idx, det) in enumerate(flat_dets):
            if di in matched_dets:
                continue
            tid = self._next_id
            self._next_id += 1
            trk = Track(
                track_id=tid,
                color=color,
                x=np.array([float(det["cx"]), float(det["cy"]), 0.0, 0.0], dtype=np.float64),
                P=np.diag([10.0, 10.0, 100.0, 100.0]),
                angle=float(det["angle"]),
                area=float(det["area"]),
                shape=str(det["shape"]),
                box=det["box"],
                width_px=float(det.get("width_px", 40.0)),
                arm_x=float(det["arm_x"]),
                arm_y=float(det["arm_y"]),
                cam_target_x=float(det.get("cam_target_x", det["arm_x"])),
                cam_target_y=float(det.get("cam_target_y", det["arm_y"])),
            )
            self._tracks.append(trk)

        # 5. Group output by color (only include recently seen tracks so stale ghosts don't linger)
        out: Dict[str, List[Dict[str, Any]]] = {c: [] for c in detections_by_color.keys()}
        for trk in self._tracks:
            if trk.missed > 2:
                continue
            speed_px = math.hypot(float(trk.x[2]), float(trk.x[3]))
            out.setdefault(trk.color, []).append({
                "track_id": trk.track_id,
                "color": trk.color,
                "cx": round(float(trk.x[0]), 1),
                "cy": round(float(trk.x[1]), 1),
                "vx_px": round(float(trk.x[2]), 1),
                "vy_px": round(float(trk.x[3]), 1),
                "speed_px": round(speed_px, 1),
                "arm_x": trk.arm_x,
                "arm_y": trk.arm_y,
                "cam_target_x": trk.cam_target_x,
                "cam_target_y": trk.cam_target_y,
                "angle": trk.angle,
                "area": trk.area,
                "width_px": round(trk.width_px, 1),
                "shape": trk.shape,
                "box": trk.box,
                "locked": trk.track_id == self.locked_track_id,
                "missed": trk.missed,
            })

        return out

    def get_locked_target(self) -> Optional[Dict[str, Any]]:
        if self.locked_track_id is None:
            return None
        for trk in self._tracks:
            if trk.track_id == self.locked_track_id:
                return {
                    "track_id": trk.track_id,
                    "color": trk.color,
                    "cx": round(float(trk.x[0]), 1),
                    "cy": round(float(trk.x[1]), 1),
                    "vx_px": round(float(trk.x[2]), 1),
                    "vy_px": round(float(trk.x[3]), 1),
                    "speed_px": round(math.hypot(float(trk.x[2]), float(trk.x[3])), 1),
                    "arm_x": trk.arm_x,
                    "arm_y": trk.arm_y,
                    "cam_target_x": trk.cam_target_x,
                    "cam_target_y": trk.cam_target_y,
                    "angle": trk.angle,
                    "missed": trk.missed,
                }
        return None
