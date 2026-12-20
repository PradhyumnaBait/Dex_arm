import argparse
from pathlib import Path
import sys

import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "sim"))
from dexarm_env import DexArmResidualEnv  # noqa: E402

MODEL_OUT = ROOT / "backend" / "models" / "residual_policy.onnx"
SB3_ZIP_OUT = ROOT / "backend" / "models" / "residual_ppo.zip"


class OnnxPolicyWrapper(torch.nn.Module):
    """Extracts deterministic actor MLP from SB3 PPO for clean ONNX export."""

    def __init__(self, ppo_model: PPO) -> None:
        super().__init__()
        self.mlp_extractor = ppo_model.policy.mlp_extractor
        self.action_net = ppo_model.policy.action_net

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        latent_pi, _ = self.mlp_extractor(obs)
        return torch.tanh(self.action_net(latent_pi))


def export_onnx(ppo_model: PPO, out_path: Path) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    wrapper = OnnxPolicyWrapper(ppo_model).eval().cpu()
    dummy = torch.zeros((1, 12), dtype=torch.float32)
    torch.onnx.export(
        wrapper,
        dummy,
        str(out_path),
        input_names=["obs"],
        output_names=["action"],
        dynamic_axes={"obs": {0: "batch"}, "action": {0: "batch"}},
        opset_version=18,
    )


def evaluate(env: DexArmResidualEnv, model: PPO, episodes: int = 30) -> float:
    wins = 0
    for ep in range(episodes):
        obs, _ = env.reset(seed=1000 + ep)
        action, _ = model.predict(obs, deterministic=True)
        _, _, _, _, info = env.step(action)
        wins += int(info.get("success", 0))
    return 100.0 * wins / max(episodes, 1)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--timesteps", type=int, default=8000)
    args = parser.parse_args()

    vec_env = DummyVecEnv([lambda: DexArmResidualEnv(domain_randomize=True)])
    model = PPO(
        "MlpPolicy",
        vec_env,
        learning_rate=3e-4,
        n_steps=256,
        batch_size=64,
        n_epochs=6,
        gamma=0.95,
        policy_kwargs={"net_arch": [64, 64]},
        verbose=1,
    )

    model.learn(total_timesteps=args.timesteps)
    SB3_ZIP_OUT.parent.mkdir(parents=True, exist_ok=True)
    model.save(str(SB3_ZIP_OUT))
    export_onnx(model, MODEL_OUT)

    eval_env = DexArmResidualEnv(domain_randomize=True)
    rate = evaluate(eval_env, model, episodes=30)
    print(f"MuJoCo Residual PPO trained ({args.timesteps} steps) | Eval success: {rate:.1f}% | Exported: {MODEL_OUT}")


if __name__ == "__main__":
    main()
