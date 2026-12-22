"""Stage 2: distill the PPO teacher into a tiny MLP (the professor-style epoch study).

Collects (state -> PID gains) pairs from the trained PPO policy in the simulator,
then trains a 4-16-16-3 MLP with MSE loss. Splits by EPISODE (honest split: the
validation episodes were never seen during training).

history CSV columns (same shape as the professor's CNN demo):
    epoch, accuracy, loss, val_accuracy, val_loss

'accuracy' is the fraction of (sample, gain-dim) predictions within 10% of the
gain range from the teacher - a hit-rate, not a classifier accuracy.

Usage:
    python distill.py --epochs 200
    python distill.py --epochs 10 --out results/distill_history_10.csv
    python distill.py --epochs 50 --out results/distill_history_50.csv
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "sim"))
from balance_env import BalanceEnv  # noqa: E402


class GainNet(nn.Module):
    def __init__(self, in_dim: int = 4, hidden: int = 16):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(in_dim, hidden), nn.ReLU(),
            nn.Linear(hidden, hidden), nn.ReLU(),
            nn.Linear(hidden, 3),
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.net(x)


def gains_from_action(action: np.ndarray, ranges) -> np.ndarray:
    return np.array([lo + (a + 1.0) * 0.5 * (hi - lo)
                     for a, (lo, hi) in zip(action, ranges)], dtype=np.float32)


def collect(model, episodes: int, seed0: int = 100, env_kwargs: dict | None = None,
            env_cls=None):
    """Run the PPO teacher; return per-episode lists of (obs, gains)."""
    env_kwargs = env_kwargs or {}
    env_cls = env_cls or BalanceEnv
    rng = np.random.default_rng(seed0)
    ranges = env_cls(seed=0, **env_kwargs).cfg.gain_ranges
    per_episode = []
    for ep in range(episodes):
        env = env_cls(seed=seed0 + ep, **env_kwargs)
        env.cfg.init_tilt_rad = float(np.radians(rng.uniform(0.5, 5.0)))
        obs = env.reset()
        xs, ys, done = [], [], False
        while not done:
            action, _ = model.predict(obs, deterministic=True)
            xs.append(obs.copy())
            ys.append(gains_from_action(action, ranges))
            obs, _, done, _ = env.step(action)
        per_episode.append((np.array(xs, np.float32), np.array(ys, np.float32)))
    return per_episode, np.array([hi - lo for lo, hi in ranges], dtype=np.float32)


def hit_rate(pred: np.ndarray, target: np.ndarray, span: np.ndarray) -> float:
    return float(np.mean(np.abs(pred - target) <= 0.1 * span))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", default="models/ppo/ppo_balance.zip")
    parser.add_argument("--episodes", type=int, default=60)
    parser.add_argument("--val-episodes", type=int, default=15)
    parser.add_argument("--epochs", type=int, default=200)
    parser.add_argument("--hidden", type=int, default=16)
    parser.add_argument("--inputs", type=int, default=4, choices=[2, 4],
                        help="2 = pitch + pitch rate only (matches the real robot, "
                             "which has no wheel encoders)")
    parser.add_argument("--lr", type=float, default=1e-3)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--robot", choices=["balance", "teeterbot", "bridge"],
                        default="balance",
                        help="plant the teacher was trained on")
    parser.add_argument("--out", default="results/distill_history.csv")
    parser.add_argument("--save", default="models/distill_gainnet.pt")
    args = parser.parse_args()

    torch.manual_seed(args.seed)
    np.random.seed(args.seed)
    device = "cuda" if torch.cuda.is_available() else "cpu"

    from stable_baselines3 import PPO
    teacher = PPO.load(args.model, device="cpu")
    env_cls, env_kwargs = BalanceEnv, {}
    if args.robot == "teeterbot":
        from balance_env import SimConfig, teeterbot_params
        env_kwargs = {
            "robot": teeterbot_params(),
            "cfg": SimConfig(gain_ranges=((0.0, 25.0), (0.0, 2.0), (0.0, 5.0))),
        }
    elif args.robot == "bridge":
        from bridge_env import BridgeEnv
        env_cls = BridgeEnv
    per_episode, span = collect(teacher, args.episodes + args.val_episodes,
                                env_kwargs=env_kwargs, env_cls=env_cls)
    train_eps = per_episode[: args.episodes]
    val_eps = per_episode[args.episodes:]

    x_tr = np.concatenate([e[0] for e in train_eps])
    y_tr = np.concatenate([e[1] for e in train_eps])
    x_va = np.concatenate([e[0] for e in val_eps])
    y_va = np.concatenate([e[1] for e in val_eps])

    if args.inputs == 2:
        # The real robot has no wheel encoders: only pitch + pitch rate are
        # observable, so drop x and x_dot from the student's inputs.
        x_tr, x_va = x_tr[:, :2], x_va[:, :2]

    # normalization computed on the TRAIN split only (honest)
    x_mu, x_sd = x_tr.mean(0), x_tr.std(0) + 1e-8
    y_mu, y_sd = y_tr.mean(0), y_tr.std(0) + 1e-8

    def to_t(a, mu, sd):
        return torch.tensor((a - mu) / sd, dtype=torch.float32, device=device)

    tx, ty = to_t(x_tr, x_mu, x_sd), to_t(y_tr, y_mu, y_sd)
    vx, vy = to_t(x_va, x_mu, x_sd), to_t(y_va, y_mu, y_sd)

    model = GainNet(args.inputs, args.hidden).to(device)
    opt = torch.optim.Adam(model.parameters(), lr=args.lr)
    loss_fn = nn.MSELoss()

    rows = []
    for epoch in range(1, args.epochs + 1):
        model.train()
        perm = torch.randperm(len(tx), device=device)
        total = 0.0
        for i in range(0, len(tx), 64):
            idx = perm[i:i + 64]
            opt.zero_grad()
            loss = loss_fn(model(tx[idx]), ty[idx])
            loss.backward()
            opt.step()
            total += float(loss) * len(idx)
        model.eval()
        with torch.no_grad():
            val_loss = float(loss_fn(model(vx), vy))
            pred_va = model(vx).cpu().numpy() * y_sd + y_mu
            pred_tr = model(tx).cpu().numpy() * y_sd + y_mu
        rows.append({
            "epoch": epoch,
            "accuracy": round(hit_rate(pred_tr, y_tr, span), 4),
            "loss": round(total / len(tx), 6),
            "val_accuracy": round(hit_rate(pred_va, y_va, span), 4),
            "val_loss": round(val_loss, 6),
        })

    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    with open(args.out, "w", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=["epoch", "accuracy", "loss", "val_accuracy", "val_loss"])
        writer.writeheader()
        writer.writerows(rows)

    Path(args.save).parent.mkdir(parents=True, exist_ok=True)
    torch.save({
        "state_dict": model.state_dict(),
        "in_dim": args.inputs,
        "x_mu": x_mu, "x_sd": x_sd, "y_mu": y_mu, "y_sd": y_sd,
        "hidden": args.hidden,
    }, args.save)

    best = min(rows, key=lambda r: r["val_loss"])
    print(f"samples: train {len(x_tr)} / val {len(x_va)}  (split by episode)")
    print(f"final: train loss {rows[-1]['loss']:.5f} acc {rows[-1]['accuracy']:.3f} | "
          f"val loss {rows[-1]['val_loss']:.5f} acc {rows[-1]['val_accuracy']:.3f}")
    print(f"best epoch by val loss: {best['epoch']} (val_loss {best['val_loss']:.5f})")
    print(f"wrote {args.out} and {args.save}")


if __name__ == "__main__":
    main()
