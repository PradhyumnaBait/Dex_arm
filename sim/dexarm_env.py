import math
import sys
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import gymnasium as gym
import mujoco
import numpy as np
from gymnasium import spaces

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "backend"))

from dexarm_controller import compute_ik_theta  # noqa: E402
from ml_policy import (  # noqa: E402
    MAX_DELTA_ANGLE_DEG,
    MAX_DELTA_XY_MM,
    MAX_DELTA_Z_MM,
    build_observation,
)

SCENE_XML = Path(__file__).resolve().parent / "dexarm_scene.xml"


class DexArmResidualEnv(gym.Env):
    """
    MuJoCo Gymnasium environment for training a Residual PPO policy over
    the DexArm kinematic baseline controller with compliant soft-gripper grasping.
    """

    metadata = {"render_modes": ["rgb_array"], "render_fps": 30}

    def __init__(self, domain_randomize: bool = True) -> None:
        super().__init__()
        self.model = mujoco.MjModel.from_xml_path(str(SCENE_XML))
        self.data = mujoco.MjData(self.model)
        self.domain_randomize = domain_randomize

        # Observation: 12-D normalized vector matching backend/ml_policy.py
        self.observation_space = spaces.Box(
            low=-2.5, high=2.5, shape=(12,), dtype=np.float32
        )
        # Action: bounded residual [dx, dy, dz, dangle] in [-1, 1]
        self.action_space = spaces.Box(
            low=-1.0, high=1.0, shape=(4,), dtype=np.float32
        )

        self._tcp_site_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_SITE, "tcp_site"
        )
        self._block_body_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, "target_block"
        )
        self._block_geom_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_GEOM, "block_geom"
        )
        self._block_jnt_qpos_adr = self.model.jnt_qposadr[
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "block_free")
        ]
        self._block_jnt_qvel_adr = self.model.jnt_dofadr[
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "block_free")
        ]

        self._arm_qpos_ids = {
            name: self.model.jnt_qposadr[
                mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            ]
            for name in ["bases", "shoulder", "in1_join", "elbow", "in2_ee", "wrist", "grip_A", "grip_B", "grip_C"]
        }

        self._rng = np.random.default_rng(42)
        self._state_info: Dict[str, Any] = {}

    def _command_arm_ik(
        self, x_mm: float, y_mm: float, z_dex_mm: float, wrist_deg: float, grip_rad: float
    ) -> None:
        th = compute_ik_theta(x_mm, y_mm, z_dex_mm)
        self.data.ctrl[0] = math.radians(th["a"])
        self.data.ctrl[1] = math.radians(th["b"])
        self.data.ctrl[2] = math.radians(th["c"])
        self.data.ctrl[3] = math.radians(max(-90.0, min(90.0, wrist_deg)))
        self.data.ctrl[4] = grip_rad

    def _step_physics(self, n_steps: int) -> None:
        for _ in range(n_steps):
            mujoco.mj_step(self.model, self.data)

    def reset(
        self, *, seed: Optional[int] = None, options: Optional[Dict[str, Any]] = None
    ) -> Tuple[np.ndarray, Dict[str, Any]]:
        super().reset(seed=seed)
        if seed is not None:
            self._rng = np.random.default_rng(seed)

        mujoco.mj_resetData(self.model, self.data)

        # Domain randomize block size, friction, position, and sliding velocity
        half_size = float(self._rng.uniform(0.0115, 0.0135)) if self.domain_randomize else 0.0125
        self.model.geom_size[self._block_geom_id] = [half_size, half_size, half_size]
        if self.domain_randomize:
            fric = float(self._rng.uniform(0.65, 1.35))
            self.model.geom_friction[self._block_geom_id] = [fric, 0.02, 0.002]

        r_mm = float(self._rng.uniform(235.0, 295.0))
        yaw_deg = float(self._rng.uniform(-45.0, 45.0))
        bx_mm = r_mm * math.sin(math.radians(yaw_deg))
        by_mm = r_mm * math.cos(math.radians(yaw_deg))
        block_angle = float(self._rng.uniform(-45.0, 45.0))

        vx_mm_s = float(self._rng.uniform(-16.0, 16.0)) if self.domain_randomize else 0.0
        vy_mm_s = float(self._rng.uniform(-16.0, 16.0)) if self.domain_randomize else 0.0

        # Place block on table
        qadr = self._block_jnt_qpos_adr
        vadr = self._block_jnt_qvel_adr
        quat_half = math.radians(block_angle) / 2.0
        self.data.qpos[qadr : qadr + 7] = [
            bx_mm / 1000.0,
            by_mm / 1000.0,
            half_size + 0.001,
            math.cos(quat_half),
            0.0,
            0.0,
            math.sin(quat_half),
        ]
        self.data.qvel[vadr : vadr + 6] = [vx_mm_s / 1000.0, vy_mm_s / 1000.0, 0.0, 0.0, 0.0, 0.0]

        # Move arm to observation pose (0, 250, -30) -> ~135mm above table
        obs_x, obs_y, obs_z = 0.0, 250.0, -30.0
        th0 = compute_ik_theta(obs_x, obs_y, obs_z)
        a_r, b_r, c_r = math.radians(th0["a"]), math.radians(th0["b"]), math.radians(th0["c"])
        self.data.qpos[self._arm_qpos_ids["bases"]] = a_r
        self.data.qpos[self._arm_qpos_ids["shoulder"]] = b_r
        self.data.qpos[self._arm_qpos_ids["in1_join"]] = -b_r
        self.data.qpos[self._arm_qpos_ids["elbow"]] = c_r
        self.data.qpos[self._arm_qpos_ids["in2_ee"]] = -c_r
        self.data.qpos[self._arm_qpos_ids["wrist"]] = 0.0
        self.data.qpos[self._arm_qpos_ids["grip_A"]] = 0.14
        self.data.qpos[self._arm_qpos_ids["grip_B"]] = 0.14
        self.data.qpos[self._arm_qpos_ids["grip_C"]] = 0.14
        self._command_arm_ik(obs_x, obs_y, obs_z, 0.0, 0.14)
        mujoco.mj_forward(self.model, self.data)

        # Simulate imperfect calibration / measurement noise that residual policy learns to correct
        cal_bias_x = float(self._rng.normal(0.0, 2.2)) if self.domain_randomize else 0.0
        cal_bias_y = float(self._rng.normal(0.0, 2.2)) if self.domain_randomize else 0.0
        # Table height maps tcp_z = 16mm (mid-body of 25mm cube, tips ~5mm above table)
        z_pick_nom = -174.0 + half_size * 1000.0

        est_x = bx_mm + cal_bias_x
        est_y = by_mm + cal_bias_y
        u_err_px = (est_x - obs_x) * 3.2
        v_err_px = -(est_y - obs_y) * 3.2

        self._state_info = {
            "bx_mm": bx_mm,
            "by_mm": by_mm,
            "vx_mm_s": vx_mm_s,
            "vy_mm_s": vy_mm_s,
            "half_size_mm": half_size * 1000.0,
            "base_x": est_x,
            "base_y": est_y,
            "base_z": z_pick_nom,
            "base_angle": block_angle,
        }

        obs = build_observation(
            u_err_px=u_err_px,
            v_err_px=v_err_px,
            vx_px=vx_mm_s * 3.2,
            vy_px=vy_mm_s * 3.2,
            block_angle_deg=block_angle,
            arm_x=obs_x,
            arm_y=obs_y,
            arm_z=obs_z,
            d_radial=0.0,
            d_lateral=0.0,
        )
        return obs, dict(self._state_info)

    def step(self, action: np.ndarray) -> Tuple[np.ndarray, float, bool, bool, Dict[str, Any]]:
        act = np.clip(np.asarray(action, dtype=np.float32), -1.0, 1.0)
        dx = float(act[0]) * MAX_DELTA_XY_MM
        dy = float(act[1]) * MAX_DELTA_XY_MM
        dz = float(act[2]) * MAX_DELTA_Z_MM
        dangle = float(act[3]) * MAX_DELTA_ANGLE_DEG

        tx = self._state_info["base_x"] + dx
        ty = self._state_info["base_y"] + dy
        tz = self._state_info["base_z"] + dz
        t_ang = self._state_info["base_angle"] + dangle
        z_safe = tz + 55.0

        # 1. Move above block with open fingers
        self._command_arm_ik(tx, ty, z_safe, t_ang, 0.30)
        self._step_physics(220)

        # 2. Descend to grasp height
        self._command_arm_ik(tx, ty, tz, t_ang, 0.30)
        self._step_physics(180)

        # Measure TCP-to-block center error right before grasp
        tcp_pos = self.data.site_xpos[self._tcp_site_id]
        blk_pos_pre = self.data.xpos[self._block_body_id]
        dist_mm = math.hypot((tcp_pos[0] - blk_pos_pre[0]) * 1000.0, (tcp_pos[1] - blk_pos_pre[1]) * 1000.0)

        # 3. Close soft gripper fingers (M1001)
        self._command_arm_ik(tx, ty, tz, t_ang, -0.54)
        self._step_physics(150)

        # 4. Lift to z_safe and hold
        self._command_arm_ik(tx, ty, z_safe, t_ang, -0.54)
        self._step_physics(180)

        blk_pos_post = self.data.xpos[self._block_body_id]
        lifted_height_mm = (float(blk_pos_post[2]) * 1000.0) - self._state_info["half_size_mm"]
        success = int(lifted_height_mm > 22.0)

        reward = (
            (10.0 if success else 0.0)
            - 0.25 * dist_mm
            - 0.05 * float(np.sum(act ** 2))
        )

        # Return final observation
        obs = build_observation(
            u_err_px=0.0,
            v_err_px=0.0,
            vx_px=0.0,
            vy_px=0.0,
            block_angle_deg=0.0,
            arm_x=tx,
            arm_y=ty,
            arm_z=z_safe,
            d_radial=0.0,
            d_lateral=0.0,
        )
        info = {
            "success": success,
            "dist_mm": round(dist_mm, 2),
            "lifted_mm": round(lifted_height_mm, 2),
            "delta_a": [round(dx, 2), round(dy, 2), round(dz, 2), round(dangle, 2)],
        }
        return obs, float(reward), True, False, info
