import json
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional

DATASET_DIR = Path(__file__).parent.parent / "dataset"
EPISODES_PATH = DATASET_DIR / "episodes.jsonl"
FRAMES_DIR = DATASET_DIR / "frames"


class ExperienceLogger:
    """Logs autonomous pick-and-place episodes with auto-evaluated success labels."""

    def __init__(self, episodes_path: Path = EPISODES_PATH, frames_dir: Path = FRAMES_DIR) -> None:
        self.episodes_path = episodes_path
        self.frames_dir = frames_dir
        self._lock = threading.RLock()
        self.episodes_path.parent.mkdir(parents=True, exist_ok=True)
        self.frames_dir.mkdir(parents=True, exist_ok=True)

    def log_episode(
        self,
        color: str,
        block_uv: List[float],
        block_vel_px: List[float],
        block_angle: float,
        arm_pose: List[float],
        a_base: List[float],
        delta_a: List[float],
        a_final: List[float],
        success: int,
        mode: str = "static_sort",
        frame_before_jpg: Optional[bytes] = None,
        frame_after_jpg: Optional[bytes] = None,
    ) -> Dict[str, Any]:
        ts = time.time()
        ep_id = f"{int(ts * 1000)}"
        before_rel = None
        after_rel = None

        with self._lock:
            if frame_before_jpg:
                p = self.frames_dir / f"{ep_id}_before.jpg"
                p.write_bytes(frame_before_jpg)
                before_rel = str(p.relative_to(self.episodes_path.parent))
            if frame_after_jpg:
                p = self.frames_dir / f"{ep_id}_after.jpg"
                p.write_bytes(frame_after_jpg)
                after_rel = str(p.relative_to(self.episodes_path.parent))

            record = {
                "id": ep_id,
                "ts": round(ts, 3),
                "mode": mode,
                "color": color,
                "block_uv": [round(float(v), 2) for v in block_uv],
                "block_vel_px": [round(float(v), 2) for v in block_vel_px],
                "block_angle": round(float(block_angle), 2),
                "arm_pose": [round(float(v), 2) for v in arm_pose],
                "a_base": [round(float(v), 2) for v in a_base],
                "delta_a": [round(float(v), 3) for v in delta_a],
                "a_final": [round(float(v), 2) for v in a_final],
                "success": int(success),
                "frame_before": before_rel,
                "frame_after": after_rel,
            }
            with open(self.episodes_path, "a", encoding="utf-8") as f:
                f.write(json.dumps(record) + "\n")
            return record

    def read_episodes(self, limit: int = 200) -> List[Dict[str, Any]]:
        if not self.episodes_path.exists():
            return []
        with self._lock:
            lines = self.episodes_path.read_text(encoding="utf-8").splitlines()
        out = []
        for line in lines[-limit:]:
            if line.strip():
                try:
                    out.append(json.loads(line))
                except Exception:
                    pass
        return out

    def stats(self) -> Dict[str, Any]:
        eps = self.read_episodes(limit=1000)
        total = len(eps)
        successes = sum(1 for e in eps if e.get("success") == 1)
        recent = eps[-20:]
        recent_rate = (
            round(100.0 * sum(1 for e in recent if e.get("success") == 1) / len(recent), 1)
            if recent
            else 0.0
        )
        overall_rate = round(100.0 * successes / total, 1) if total else 0.0
        return {
            "total_episodes": total,
            "successful_episodes": successes,
            "failed_episodes": total - successes,
            "success_rate": overall_rate,
            "recent_20_rate": recent_rate,
        }
