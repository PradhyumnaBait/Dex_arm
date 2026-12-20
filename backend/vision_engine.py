import base64
import math
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

import cv2
import numpy as np

from config_store import ConfigStore
from tracker import SortTracker

COLOR_BGR = {
    "red": (68, 68, 239),
    "blue": (246, 130, 59),
    "yellow": (8, 179, 234),
    "green": (94, 197, 34),
}


def compute_ee_basis(ax: float, ay: float) -> Tuple[Tuple[float, float], Tuple[float, float]]:
    """Returns orthonormal (radial_vec, lateral_vec) in world XY for current arm position."""
    r = math.hypot(ax, ay)
    if r < 1e-3:
        return (0.0, 1.0), (1.0, 0.0)
    radial = (ax / r, ay / r)
    lateral = (ay / r, -ax / r)
    return radial, lateral


def pixel_to_cam_local_mm(
    cx: float,
    cy: float,
    w: int,
    h: int,
    cal: Dict[str, Any],
    arm_z: Optional[float] = None,
) -> Tuple[float, float]:
    """Converts pixel (cx, cy) into camera-plane (lat_mm, rad_mm) aligned to end-effector axes."""
    kin = cal.get("kinematic", {})
    _, _, vz = cal["view_pos"]
    az = arm_z if arm_z is not None else vz
    px_ref = max(0.3, float(kin.get("px_per_mm_ref", 5.0)))
    z_ref = float(kin.get("z_ref", vz))
    h_ref = max(40.0, 180.0 + z_ref)
    h_cur = max(40.0, 180.0 + az)
    px_per_mm = px_ref * (h_ref / h_cur)

    ux = (cx - w / 2.0) / px_per_mm
    vy = -(cy - h / 2.0) / px_per_mm

    mount_rad = math.radians(float(kin.get("cam_mount_deg", 0.0)))
    lat_mm = ux * math.cos(mount_rad) - vy * math.sin(mount_rad)
    rad_mm = ux * math.sin(mount_rad) + vy * math.cos(mount_rad)
    return lat_mm, rad_mm


def pixel_to_cam_target(
    cx: float,
    cy: float,
    w: int,
    h: int,
    cal: Dict[str, Any],
    arm_pose: Optional[Tuple[float, float, float]] = None,
) -> Tuple[float, float]:
    """Returns world (X, Y) the arm should move to so the CAMERA CENTER sits over pixel (cx, cy)."""
    vx, vy, vz = cal["view_pos"]
    ax, ay, az = arm_pose if arm_pose is not None else (vx, vy, vz)
    lat_mm, rad_mm = pixel_to_cam_local_mm(cx, cy, w, h, cal, az)
    radial, lateral = compute_ee_basis(ax, ay)
    tx = ax + radial[0] * rad_mm + lateral[0] * lat_mm
    ty = ay + radial[1] * rad_mm + lateral[1] * lat_mm
    return round(tx, 1), round(ty, 1)


def pixel_to_arm(
    cx: float,
    cy: float,
    w: int,
    h: int,
    cal: Dict[str, Any],
    arm_pose: Optional[Tuple[float, float, float]] = None,
) -> Tuple[float, float]:
    mode = cal.get("mode", "kinematic")

    if mode == "homography":
        H = cal.get("homography")
        if isinstance(H, list) and len(H) == 3:
            pt = np.array([[[float(cx), float(cy)]]], dtype=np.float64)
            mapped = cv2.perspectiveTransform(pt, np.array(H, dtype=np.float64))[0][0]
            return round(float(mapped[0]), 1), round(float(mapped[1]), 1)

    if mode == "kinematic":
        kin = cal.get("kinematic", {})
        vx, vy, vz = cal["view_pos"]
        ax, ay, az = arm_pose if arm_pose is not None else (vx, vy, vz)
        lat_mm, rad_mm = pixel_to_cam_local_mm(cx, cy, w, h, cal, az)

        d_rad = float(kin.get("d_radial", -60.0))
        d_lat = float(kin.get("d_lateral", 0.0))
        radial, lateral = compute_ee_basis(ax, ay)

        tx = ax + radial[0] * (d_rad + rad_mm) + lateral[0] * (d_lat + lat_mm)
        ty = ay + radial[1] * (d_rad + rad_mm) + lateral[1] * (d_lat + lat_mm)
        return round(tx, 1), round(ty, 1)

    # Fallback: Method A (Static Center Offset + Scale)
    vx, vy, _ = cal["view_pos"]
    x_mult = float(cal["x_mult"])
    y_mult = float(cal["y_mult"])
    off = cal["gripper_offset"]
    dx_off = float(off.get("dx", 0.0))
    dy_off = float(off.get("dy", 0.0))
    angle_rad = math.radians(float(off.get("angle_deg", 0.0)))

    cam_dx = ((cx - w / 2.0) / max(w, 1)) * x_mult
    cam_dy = -((cy - h / 2.0) / max(h, 1)) * y_mult

    rot_dx = cam_dx * math.cos(angle_rad) - cam_dy * math.sin(angle_rad)
    rot_dy = cam_dx * math.sin(angle_rad) + cam_dy * math.cos(angle_rad)

    arm_x = vx + rot_dx + dx_off
    arm_y = vy + rot_dy + dy_off
    return round(arm_x, 1), round(arm_y, 1)


def _generate_virtual_frame(w: int = 800, h: int = 600) -> np.ndarray:
    """Generates a realistic workbench test frame with colored blocks for offline testing."""
    frame = np.full((h, w, 3), (38, 42, 48), dtype=np.uint8)
    for gx in range(0, w, 50):
        cv2.line(frame, (gx, 0), (gx, h), (48, 52, 60), 1)
    for gy in range(0, h, 50):
        cv2.line(frame, (0, gy), (w, gy), (48, 52, 60), 1)

    t = time.time()
    drift_x = int(math.sin(t * 0.7) * 18)
    drift_y = int(math.cos(t * 0.5) * 12)

    pts_blue = np.array([
        [240 + drift_x, 210 + drift_y],
        [315 + drift_x, 225 + drift_y],
        [300 + drift_x, 300 + drift_y],
        [225 + drift_x, 285 + drift_y],
    ], np.int32)
    cv2.fillPoly(frame, [pts_blue], (210, 105, 25))

    cv2.rectangle(frame, (470, 165), (545, 240), (35, 35, 215), -1)
    cv2.rectangle(frame, (365, 385), (435, 455), (20, 200, 235), -1)
    cv2.circle(frame, (585, 415), 42, (50, 175, 45), -1)

    cv2.putText(
        frame,
        "VIRTUAL CAMERA (SIM)",
        (16, 28),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (148, 163, 184),
        1,
        cv2.LINE_AA,
    )
    return frame


class VisionEngine:
    def __init__(
        self,
        config_store: ConfigStore,
        pose_provider: Optional[Callable[[], Tuple[float, float, float]]] = None,
    ) -> None:
        self.config_store = config_store
        self._pose_provider = pose_provider
        self._lock = threading.RLock()
        self._cap: Optional[cv2.VideoCapture] = None
        self.opened = False
        self.virtual_mode = False
        self.camera_index = 1
        self.active_color = "blue"
        self.tracker = SortTracker(max_distance_px=95.0, max_missed=12)

        self._running = False
        self._thread: Optional[threading.Thread] = None

        self._latest_annotated_jpg: Optional[bytes] = None
        self._latest_mask_jpg: Optional[bytes] = None
        self._latest_detections: Dict[str, List[Dict[str, Any]]] = {}
        self._last_frame_ts: float = 0.0
        self._frame_seq: int = 0
        self._frame_size: Tuple[int, int] = (800, 600)
        self._fps: float = 0.0

    @staticmethod
    def list_cameras(max_index: int = 5) -> List[int]:
        available = []
        for idx in range(max_index):
            cap = cv2.VideoCapture(idx, cv2.CAP_DSHOW)
            if cap.isOpened():
                available.append(idx)
                cap.release()
        return available

    def open_camera(self, index: int = 1, virtual: bool = False) -> Dict[str, Any]:
        with self._lock:
            self.close_camera()
            self.camera_index = index
            self.virtual_mode = virtual
            if not virtual:
                cap = cv2.VideoCapture(index, cv2.CAP_DSHOW)
                if not cap.isOpened():
                    cap.release()
                    cap = cv2.VideoCapture(index)
                if not cap.isOpened():
                    cap.release()
                    raise RuntimeError(f"Failed to open camera index {index}")
                cfg = self.config_store.get()["camera"]
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(cfg.get("width", 800)))
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(cfg.get("height", 600)))
                self._cap = cap
            self.opened = True
            self._running = True
            self._thread = threading.Thread(target=self._loop, daemon=True)
            self._thread.start()
            return self.status()

    def close_camera(self) -> Dict[str, Any]:
        self._running = False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.5)
        self._thread = None
        with self._lock:
            if self._cap is not None:
                try:
                    self._cap.release()
                except Exception:
                    pass
                self._cap = None
            self.opened = False
            self.virtual_mode = False
            self._latest_annotated_jpg = None
            self._latest_mask_jpg = None
            self._latest_detections = {}
            self.tracker.lock(None)
        return self.status()

    def set_active_color(self, color: str) -> None:
        self.active_color = color.lower().strip()

    def lock_target(self, track_id: Optional[int]) -> Optional[int]:
        with self._lock:
            return self.tracker.lock(track_id)

    def get_locked_target(self) -> Optional[Dict[str, Any]]:
        with self._lock:
            return self.tracker.get_locked_target()

    def _detect_color(
        self,
        hsv_img: np.ndarray,
        hsv_range: Dict[str, int],
        min_area: int,
        max_area: int,
        shape_filter: str,
        cal: Dict[str, Any],
        arm_pose: Optional[Tuple[float, float, float]],
        w: int,
        h: int,
    ) -> Tuple[np.ndarray, List[Dict[str, Any]]]:
        h_min = int(hsv_range["h_min"])
        h_max = int(hsv_range["h_max"])
        s_min = int(hsv_range["s_min"])
        s_max = int(hsv_range["s_max"])
        v_min = int(hsv_range["v_min"])
        v_max = int(hsv_range["v_max"])

        if h_min <= h_max:
            low = np.array([h_min, s_min, v_min], dtype=np.uint8)
            high = np.array([h_max, s_max, v_max], dtype=np.uint8)
            mask = cv2.inRange(hsv_img, low, high)
        else:
            m1 = cv2.inRange(
                hsv_img,
                np.array([h_min, s_min, v_min], dtype=np.uint8),
                np.array([180, s_max, v_max], dtype=np.uint8),
            )
            m2 = cv2.inRange(
                hsv_img,
                np.array([0, s_min, v_min], dtype=np.uint8),
                np.array([h_max, s_max, v_max], dtype=np.uint8),
            )
            mask = cv2.bitwise_or(m1, m2)

        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        items: List[Dict[str, Any]] = []
        for c in cnts:
            area = cv2.contourArea(c)
            if area < min_area or area > max_area:
                continue
            hull_area = cv2.contourArea(cv2.convexHull(c))
            if hull_area > 0 and (area / hull_area) < 0.72:
                continue
            perim = cv2.arcLength(c, True)
            circularity = (4.0 * math.pi * area / (perim * perim)) if perim > 0 else 0.0
            rect = cv2.minAreaRect(c)
            (cx, cy), (rw, rh), angle = rect
            if rw < 8 or rh < 8:
                continue
            if rw < rh:
                angle += 90.0
            if angle > 45.0:
                angle -= 90.0
            if angle < -45.0:
                angle += 90.0
            aspect = max(rw, rh) / max(min(rw, rh), 1.0)
            if aspect > 2.2:
                continue
            shape = "circle" if circularity > 0.78 else "square" if aspect < 1.35 else "rect"

            if shape_filter == "square" and shape not in ("square", "rect"):
                continue
            if shape_filter == "circle" and shape != "circle":
                continue

            arm_x, arm_y = pixel_to_arm(cx, cy, w, h, cal, arm_pose)
            cam_tx, cam_ty = pixel_to_cam_target(cx, cy, w, h, cal, arm_pose)
            box = cv2.boxPoints(rect).astype(int).tolist()
            items.append({
                "cx": round(float(cx), 1),
                "cy": round(float(cy), 1),
                "width_px": round(float((rw + rh) / 2.0), 1),
                "arm_x": arm_x,
                "arm_y": arm_y,
                "cam_target_x": cam_tx,
                "cam_target_y": cam_ty,
                "angle": round(float(angle), 1),
                "area": round(float(area), 0),
                "shape": shape,
                "box": box,
            })

        items.sort(key=lambda d: d["area"], reverse=True)
        return mask, items

    def _process_frame(self, frame: np.ndarray, dt: float = 0.033) -> None:
        cfg = self.config_store.get()
        cam_cfg = cfg["camera"]
        if cam_cfg.get("flip_h"):
            frame = cv2.flip(frame, 1)
        if cam_cfg.get("flip_v"):
            frame = cv2.flip(frame, 0)

        h, w = frame.shape[:2]
        self._frame_size = (w, h)
        blurred = cv2.GaussianBlur(frame, (5, 5), 0)
        hsv_img = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)

        cal = cfg["calibration"]
        auto = cfg["automation"]
        min_area = int(auto.get("min_area", 500))
        max_area = int(auto.get("max_area", 180000))
        shape_filter = auto.get("shape_filter", "any")
        enabled_colors = set(auto.get("target_colors", [])) | {self.active_color}
        arm_pose = self._pose_provider() if self._pose_provider else None

        annotated = frame.copy()
        raw_detections: Dict[str, List[Dict[str, Any]]] = {}
        active_mask = np.zeros((h, w), dtype=np.uint8)

        for color_name, hsv_range in cfg["hsv_presets"].items():
            if color_name not in enabled_colors:
                raw_detections[color_name] = []
                continue
            mask, items = self._detect_color(
                hsv_img, hsv_range, min_area, max_area, shape_filter, cal, arm_pose, w, h
            )
            raw_detections[color_name] = items
            if color_name == self.active_color:
                active_mask = mask

        tracked_detections = self.tracker.update(raw_detections, dt=dt)

        for color_name, items in tracked_detections.items():
            bgr = COLOR_BGR.get(color_name, (255, 255, 255))
            for item in items:
                pts = np.array(item["box"], dtype=np.int32)
                is_locked = bool(item.get("locked"))
                draw_color = (255, 255, 0) if is_locked else bgr
                thickness = 3 if is_locked else 2
                cv2.drawContours(annotated, [pts], 0, draw_color, thickness)
                cx_i, cy_i = int(item["cx"]), int(item["cy"])
                cv2.circle(annotated, (cx_i, cy_i), 5, draw_color, -1)
                tag = "LOCKED " if is_locked else ""
                label = f"{tag}#{item['track_id']} {color_name.upper()} ({item['arm_x']}, {item['arm_y']})"
                cv2.putText(
                    annotated,
                    label,
                    (max(6, cx_i - 65), max(18, cy_i - 14)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.46,
                    draw_color,
                    2,
                    cv2.LINE_AA,
                )

        # Draw Camera Optical Center Crosshair (Cyan)
        cx0, cy0 = w // 2, h // 2
        cv2.line(annotated, (cx0 - 16, cy0), (cx0 + 16, cy0), (255, 220, 0), 1)
        cv2.line(annotated, (cx0, cy0 - 16), (cx0, cy0 + 16), (255, 220, 0), 1)
        cv2.circle(annotated, (cx0, cy0), 5, (255, 220, 0), 1)

        # Draw Gripper Alignment Reticle (Orange): pixel where the gripper center currently points
        if cal.get("mode", "kinematic") == "kinematic":
            kin = cal.get("kinematic", {})
            px_per_mm = max(0.3, float(kin.get("px_per_mm_ref", 5.0)))
            d_lat = float(kin.get("d_lateral", 0.0))
            d_rad = float(kin.get("d_radial", -60.0))
            mount_rad = math.radians(float(kin.get("cam_mount_deg", 0.0)))
            # Invert cam_mount_deg rotation from local (d_lat, d_rad) back to image (ux, vy)
            ux = d_lat * math.cos(-mount_rad) - d_rad * math.sin(-mount_rad)
            vy = d_lat * math.sin(-mount_rad) + d_rad * math.cos(-mount_rad)
            gx = int(cx0 - ux * px_per_mm)
            gy = int(cy0 + vy * px_per_mm)
        else:
            off = cal["gripper_offset"]
            dx_px = int((float(off.get("dx", 0.0)) / max(float(cal["x_mult"]), 1.0)) * w)
            dy_px = int((-float(off.get("dy", 0.0)) / max(float(cal["y_mult"]), 1.0)) * h)
            gx, gy = cx0 - dx_px, cy0 - dy_px

        if abs(gx - cx0) > 1 or abs(gy - cy0) > 1:
            cv2.line(annotated, (gx - 12, gy), (gx + 12, gy), (0, 165, 255), 2)
            cv2.line(annotated, (gx, gy - 12), (gx, gy + 12), (0, 165, 255), 2)
            cv2.putText(
                annotated,
                "GRIPPER",
                (gx + 8, gy - 8),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.42,
                (0, 165, 255),
                1,
                cv2.LINE_AA,
            )

        ok1, buf_ann = cv2.imencode(".jpg", annotated, [cv2.IMWRITE_JPEG_QUALITY, 82])
        ok2, buf_msk = cv2.imencode(".jpg", active_mask, [cv2.IMWRITE_JPEG_QUALITY, 75])
        with self._lock:
            if ok1:
                self._latest_annotated_jpg = buf_ann.tobytes()
            if ok2:
                self._latest_mask_jpg = buf_msk.tobytes()
            self._latest_detections = tracked_detections
            self._last_frame_ts = time.time()
            self._frame_seq += 1

    def _loop(self) -> None:
        last_t = time.time()
        prev_frame_t = last_t
        frames = 0
        while self._running:
            frame = None
            if self.virtual_mode:
                cfg = self.config_store.get()["camera"]
                frame = _generate_virtual_frame(int(cfg.get("width", 800)), int(cfg.get("height", 600)))
                time.sleep(0.03)
            elif self._cap is not None:
                ok, frm = self._cap.read()
                if ok and frm is not None:
                    frame = frm
                else:
                    time.sleep(0.02)
            if frame is not None:
                now = time.time()
                dt = max(0.01, min(0.2, now - prev_frame_t))
                prev_frame_t = now
                self._process_frame(frame, dt=dt)
                frames += 1
                if now - last_t >= 1.0:
                    self._fps = round(frames / (now - last_t), 1)
                    frames = 0
                    last_t = now

    def get_snapshot(self) -> Dict[str, Any]:
        with self._lock:
            ann_b64 = (
                base64.b64encode(self._latest_annotated_jpg).decode("ascii")
                if self._latest_annotated_jpg
                else None
            )
            msk_b64 = (
                base64.b64encode(self._latest_mask_jpg).decode("ascii")
                if self._latest_mask_jpg
                else None
            )
            return {
                "opened": self.opened,
                "virtual": self.virtual_mode,
                "index": self.camera_index,
                "active_color": self.active_color,
                "fps": self._fps,
                "frame_size": list(self._frame_size),
                "locked_track_id": self.tracker.locked_track_id,
                "detections": self._latest_detections,
                "annotated_b64": ann_b64,
                "mask_b64": msk_b64,
            }

    def get_detections(self) -> Dict[str, List[Dict[str, Any]]]:
        with self._lock:
            return dict(self._latest_detections)

    def get_latest_annotated_bytes(self) -> Optional[bytes]:
        with self._lock:
            return self._latest_annotated_jpg

    def wait_for_fresh_frame(self, after_ts: float, min_frames: int = 4, timeout: float = 1.5) -> Dict[str, List[Dict[str, Any]]]:
        start_seq = None
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self._lock:
                if self._last_frame_ts > after_ts:
                    if start_seq is None:
                        start_seq = self._frame_seq
                    if self._frame_seq - start_seq >= min_frames:
                        return dict(self._latest_detections)
            time.sleep(0.03)
        return self.get_detections()

    def status(self) -> Dict[str, Any]:
        return {
            "opened": self.opened,
            "virtual": self.virtual_mode,
            "index": self.camera_index,
            "active_color": self.active_color,
            "locked_track_id": self.tracker.locked_track_id,
            "fps": self._fps,
        }
