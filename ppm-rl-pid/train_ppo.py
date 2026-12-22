"""PPO training for the balancing-robot PID-gain agent.

The policy runs at 50 Hz and outputs (kp, ki, kd) in [-1, 1]; BalanceGymEnv
maps them into cfg.gain_ranges while the 1 kHz PID loop runs in the simulator.

Requires gymnasium, stable-baselines3 and torch (project venv: ~/.venvs/balancing-rl).
Run from the repo root:

    source ~/.venvs/balancing-rl/bin/activate
    python train_ppo.py --timesteps 500000 --n-envs 4 --seed 0

    # quick smoke run (~8k steps)
    python train_ppo.py --timesteps 8192 --n-envs 2 \
        --out-dir models/ppo_smoke --log-csv results/ppo_smoke.csv

Outputs (defaults):
    models/ppo/ppo_balance.zip    saved policy
    results/ppo_history.csv      per-iteration metrics (timesteps, mean_reward,
                                 policy_loss, value_loss, entropy)
    results/ppo_best_gains.json  mean gains of the deterministic policy
                                 (kp, ki, kd, mean_reward over 10 episodes)
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import random

import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.vec_env import DummyVecEnv

from sim.gym_wrapper import BalanceGymEnv, BridgeGymEnv
from sim.balance_env import teeterbot_params


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="PPO training for the balancing robot's PID gains"
    )
    parser.add_argument("--timesteps", type=int, default=500_000, help="total env steps")
    parser.add_argument("--n-envs", type=int, default=4, help="parallel environments")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--lr", type=float, default=3e-4, help="learning rate")
    parser.add_argument("--ent-coef", type=float, default=0.01,
                        help="entropy bonus (raise it to keep exploring)")
    parser.add_argument("--robot", choices=["balance", "teeterbot", "bridge"],
                        default="balance",
                        help="plant: our small robot, the Gazebo TeeterBot "
                             "cart-pole, or the bridge's exact control law")
    parser.add_argument("--gain-penalty", type=float, default=0.0,
                        help="reward penalty on normalized gain magnitude "
                             "(keeps PPO off the range boundary)")
    parser.add_argument("--out-dir", default="models/ppo", help="where to save the model")
    parser.add_argument(
        "--log-csv", default="results/ppo_history.csv", help="per-iteration metrics CSV"
    )
    parser.add_argument(
        "--gains-out", default=None,
        help="mean-gains JSON (default: ppo_best_gains.json next to --log-csv)"
    )
    parser.add_argument(
        "--render",
        choices=["none", "human"],
        default="none",
        help="render the final evaluation",
    )
    return parser.parse_args()


def set_global_seed(seed: int) -> None:
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(seed)


class CsvMetricsCallback(BaseCallback):
    """Write one CSV row per PPO iteration (rollout + update).

    SB3 calls ``on_rollout_end`` BEFORE the PPO update of that rollout and then
    clears the logger, so the losses are only both final and available at the
    start of the next rollout: rows are flushed there (and once more at
    training end) to keep rewards and losses aligned on the same timesteps.
    """

    def __init__(self, csv_path: str):
        super().__init__()
        self.csv_path = csv_path
        self._file = None
        self._writer = None
        self._episode_rewards: list[float] = []
        self._pending = False

    def _on_training_start(self) -> None:
        parent = os.path.dirname(self.csv_path)
        if parent:
            os.makedirs(parent, exist_ok=True)
        self._file = open(self.csv_path, "w", newline="")
        self._writer = csv.writer(self._file)
        self._writer.writerow(
            ["timesteps", "mean_reward", "policy_loss", "value_loss", "entropy"]
        )

    def _on_step(self) -> bool:
        for info in self.locals.get("infos", []):
            episode = info.get("episode")
            if episode is not None:  # added by the Monitor wrapper
                self._episode_rewards.append(float(episode["r"]))
        self._pending = True
        return True

    def _write_row(self) -> None:
        if self._writer is None or not self._pending:
            return
        logged = self.model.logger.name_to_value
        # sb3 >= 2.0 logs "train/policy_gradient_loss", older versions "train/policy_loss"
        policy_loss = logged.get(
            "train/policy_gradient_loss", logged.get("train/policy_loss", float("nan"))
        )
        value_loss = logged.get("train/value_loss", float("nan"))
        # "train/entropy_loss" is the NEGATIVE mean entropy: report the entropy
        entropy = -logged.get("train/entropy_loss", float("nan"))
        mean_reward = (
            float(np.mean(self._episode_rewards)) if self._episode_rewards else float("nan")
        )
        self._writer.writerow(
            [
                self.model.num_timesteps,
                f"{mean_reward:.4f}",
                f"{policy_loss:.6f}",
                f"{value_loss:.6f}",
                f"{entropy:.6f}",
            ]
        )
        self._file.flush()
        self._episode_rewards.clear()
        self._pending = False

    def _on_rollout_start(self) -> None:
        self._write_row()

    def _on_training_end(self) -> None:
        self._write_row()
        if self._file is not None:
            self._file.close()
            self._file = None
            self._writer = None


def evaluate_gains(
    model: PPO, env: BalanceGymEnv, n_episodes: int = 10, seed: int = 0
) -> dict:
    """Run the deterministic policy and average the PID gains it applies."""
    all_gains, episode_returns = [], []
    for episode in range(n_episodes):
        obs, _ = env.reset(seed=seed + episode)
        done = False
        ep_return = 0.0
        while not done:
            action, _ = model.predict(obs, deterministic=True)
            obs, reward, terminated, truncated, info = env.step(action)
            all_gains.append(np.asarray(info["gains"], dtype=np.float64))
            ep_return += reward
            done = bool(terminated or truncated)
        episode_returns.append(ep_return)
    mean_gains = np.mean(all_gains, axis=0)
    return {
        "kp": float(mean_gains[0]),
        "ki": float(mean_gains[1]),
        "kd": float(mean_gains[2]),
        "mean_reward": float(np.mean(episode_returns)),
    }


def main() -> None:
    args = parse_args()
    device = "cuda" if torch.cuda.is_available() else "cpu"
    print(f"device: {device}")
    set_global_seed(args.seed)

    env_cls = BalanceGymEnv
    if args.robot == "teeterbot":
        from sim.balance_env import SimConfig
        # Ranges sized so the good region is interior (the first run collapsed
        # onto the upper boundary of the wide ranges and stopped adapting).
        env_kwargs = {
            "robot": teeterbot_params(),
            "cfg": SimConfig(gain_ranges=((0.0, 25.0), (0.0, 2.0), (0.0, 5.0)),
                             gain_penalty=args.gain_penalty),
        }
    elif args.robot == "bridge":
        # The bridge's exact 50 Hz control law on TeeterBot (sim/bridge_env.py).
        env_cls = BridgeGymEnv
        env_kwargs = {}
    else:
        env_kwargs = {}
    vec_env = make_vec_env(
        env_cls,
        n_envs=args.n_envs,
        seed=args.seed,
        env_kwargs=env_kwargs,
        vec_env_cls=DummyVecEnv,
    )

    model = PPO(
        "MlpPolicy",
        vec_env,
        n_steps=1024,
        batch_size=256,
        gamma=0.99,
        gae_lambda=0.95,
        ent_coef=args.ent_coef,
        learning_rate=args.lr,
        policy_kwargs=dict(net_arch=[64, 64]),
        device=device,
        seed=args.seed,
        verbose=1,
    )

    os.makedirs(args.out_dir, exist_ok=True)
    model.learn(
        total_timesteps=args.timesteps, callback=CsvMetricsCallback(args.log_csv)
    )
    model_path = os.path.join(args.out_dir, "ppo_balance")
    model.save(model_path)
    print(f"saved policy to {model_path}.zip")

    # Deterministic evaluation: the gains the policy actually settles on.
    eval_env = env_cls(
        render_mode=None if args.render == "none" else "human", **env_kwargs)
    gains = evaluate_gains(model, eval_env, n_episodes=10, seed=args.seed + 10_000)
    # Keep the gains file next to the history CSV: results/ppo_best_gains.json by default.
    gains_path = args.gains_out or os.path.join(
        os.path.dirname(args.log_csv), "ppo_best_gains.json")
    parent = os.path.dirname(gains_path)
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(gains_path, "w") as file:
        json.dump(gains, file, indent=2)
    print(f"saved mean gains to {gains_path}: {gains}")

    vec_env.close()
    eval_env.close()


if __name__ == "__main__":
    main()
