import json
from pathlib import Path
import sys

import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "sim"))
sys.path.insert(0, str(ROOT / "backend"))

from dexarm_env import DexArmResidualEnv  # noqa: E402
from ml_policy import build_observation  # noqa: E402
from train_residual_ppo import MODEL_OUT, SB3_ZIP_OUT, export_onnx  # noqa: E402

EPISODES_PATH = ROOT / "dataset" / "episodes.jsonl"


def load_real_episodes():
    if not EPISODES_PATH.exists():
        return []
    out = []
    for line in EPISODES_PATH.read_text(encoding="utf-8").splitlines():
        if line.strip():
            try:
                out.append(json.loads(line))
            except Exception:
                pass
    return out


def finetune(extra_sim_steps: int = 3000) -> dict:
    episodes = load_real_episodes()
    if SB3_ZIP_OUT.exists():
        vec_env = DummyVecEnv([lambda: DexArmResidualEnv(domain_randomize=True)])
        model = PPO.load(str(SB3_ZIP_OUT), env=vec_env)
    else:
        vec_env = DummyVecEnv([lambda: DexArmResidualEnv(domain_randomize=True)])
        model = PPO("MlpPolicy", vec_env, learning_rate=2e-4, n_steps=256, batch_size=64, policy_kwargs={"net_arch": [64, 64]})

    # Behavior cloning warm-update on successful real episodes (if any)
    succ = [e for e in episodes if e.get("success") == 1]
    if succ:
        optimizer = torch.optim.Adam(model.policy.parameters(), lr=1e-4)
        obs_batch = []
        act_batch = []
        for e in succ[-128:]:
            u, v = e.get("block_uv", [400.0, 300.0])
            vx, vy = e.get("block_vel_px", [0.0, 0.0])
            ax, ay, az = e.get("arm_pose", [0.0, 250.0, 60.0])
            da = e.get("delta_a", [0.0, 0.0, 0.0, 0.0])
            obs_batch.append(
                build_observation(u - 400.0, v - 300.0, vx, vy, e.get("block_angle", 0.0), ax, ay, az, 0.0, 0.0)
            )
            act_batch.append([
                np.clip(da[0] / 8.0, -1.0, 1.0),
                np.clip(da[1] / 8.0, -1.0, 1.0),
                np.clip(da[2] / 4.0, -1.0, 1.0),
                np.clip(da[3] / 10.0, -1.0, 1.0),
            ])
        obs_t = torch.tensor(np.array(obs_batch, dtype=np.float32))
        act_t = torch.tensor(np.array(act_batch, dtype=np.float32))
        for _ in range(15):
            latent_pi, _ = model.policy.mlp_extractor(obs_t)
            pred = torch.tanh(model.policy.action_net(latent_pi))
            loss = torch.nn.functional.mse_loss(pred, act_t)
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()

    # Mix with MuJoCo rollouts to prevent forgetting
    model.learn(total_timesteps=extra_sim_steps, reset_num_timesteps=False)
    model.save(str(SB3_ZIP_OUT))
    export_onnx(model, MODEL_OUT)
    return {
        "real_episodes_used": len(succ),
        "sim_steps": extra_sim_steps,
        "model_path": str(MODEL_OUT),
    }


if __name__ == "__main__":
    print(finetune())
