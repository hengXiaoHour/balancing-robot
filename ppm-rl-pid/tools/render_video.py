"""Render balancing-robot episodes to MP4 for slides.

Draws the 2-wheel robot (wheel, body, tilt) straight from the simulator and
burns in a live tilt trace. Needs matplotlib + ffmpeg (both installed).

Usage:
    python3 render_video.py --kp 40 --ki 3.46 --kd 0.06 --out ../results/videos/ga.mp4
    python3 render_video.py --model ../models/ppo_v3/ppo_balance.zip \
        --out ../results/videos/ppo.mp4
    python3 render_video.py --compare --out ../results/videos/compare.mp4
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter
from matplotlib.patches import Circle, Rectangle
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "sim"))
from balance_env import BalanceEnv  # noqa: E402
from eval_sim import action_for  # noqa: E402

RESULTS = Path(__file__).resolve().parent.parent / "results"


def load_gains_from_json(name: str) -> tuple[float, float, float]:
    d = json.load(open(RESULTS / name))
    return float(d["kp"]), float(d["ki"]), float(d["kd"])


def rollout_gains(kp: float, ki: float, kd: float, tilt_deg: float, seed: int = 0):
    """Run one episode with constant gains, return per-step states."""
    env = BalanceEnv(seed=seed)
    env.cfg.init_tilt_rad = np.radians(tilt_deg)
    env.reset()
    action = action_for(env, kp, ki, kd)
    states, done = [], False
    while not done:
        _, _, done, _ = env.step(action)
        states.append((env.theta, env.x, env.t))
    return states


def rollout_policy(model_path: str, tilt_deg: float, seed: int = 0):
    """Run one episode with the PPO policy choosing gains at 50 Hz."""
    from stable_baselines3 import PPO

    model = PPO.load(model_path, device="cpu")
    env = BalanceEnv(seed=seed)
    env.cfg.init_tilt_rad = np.radians(tilt_deg)
    obs = env.reset()
    states, done = [], False
    while not done:
        action, _ = model.predict(obs, deterministic=True)
        obs, _, done, _ = env.step(action)
        states.append((env.theta, env.x, env.t))
    return states


def draw_frame(ax, theta, x, t, wheel_radius=0.0325, com_length=0.08):
    """Draw the robot at (x, theta) - wheels on the ground, body tilted."""
    ax.clear()
    ax.set_xlim(-1.2, 1.2)
    ax.set_ylim(-0.05, 0.30)
    ax.set_aspect("equal")
    ax.axhline(0, color="#333", lw=2)
    for ax_off in (-0.03, 0.03):
        ax.add_patch(Circle((x + ax_off, wheel_radius), wheel_radius,
                           color="#222", zorder=3))
    pivot = (x, 2 * wheel_radius)
    tip = (pivot[0] + com_length * np.sin(theta),
           pivot[1] + com_length * np.cos(theta))
    ax.plot([pivot[0], tip[0]], [pivot[1], tip[1]], color="#CC0000", lw=5, zorder=4)
    ax.add_patch(Rectangle((tip[0] - 0.015, tip[1] - 0.005), 0.03, 0.02,
                           color="#CC0000", zorder=5))
    ax.set_title(f"t = {t:4.2f} s   tilt = {np.degrees(theta):+5.2f} deg   x = {x:+.2f} m",
                 fontsize=10)
    ax.set_xticks([])
    ax.set_yticks([])


def render(out_path: Path, runs: dict[str, list], fps: int = 25, title: str = ""):
    """runs: name -> list of (theta, x, t) states. One subplot per run."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    n = len(runs)
    frames = max(len(s) for s in runs.values())
    fig, axes = plt.subplots(1, n, figsize=(5 * n, 3.2))
    axes = np.atleast_1d(axes)
    if title:
        fig.suptitle(title, fontsize=12)
    writer = FFMpegWriter(fps=fps, bitrate=2400)
    with writer.saving(fig, str(out_path), dpi=100):
        for i in range(frames):
            for ax, (name, states) in zip(axes, runs.items()):
                theta, x, t = states[min(i, len(states) - 1)]
                draw_frame(ax, theta, x, t)
                ax.set_title(f"{name}\n" + ax.get_title(), fontsize=9)
            fig.tight_layout()
            writer.grab_frame()
    plt.close(fig)
    print(f"wrote {out_path}  ({frames} frames, {fps} fps)")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--kp", type=float)
    parser.add_argument("--ki", type=float)
    parser.add_argument("--kd", type=float)
    parser.add_argument("--model", help="PPO model .zip")
    parser.add_argument("--compare", action="store_true",
                        help="hand-tuned vs GA vs PPO in one video")
    parser.add_argument("--tilt-deg", type=float, default=3.0)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--fps", type=int, default=25)
    parser.add_argument("--out", default=str(RESULTS / "videos" / "balance.mp4"))
    args = parser.parse_args()

    if args.compare:
        runs = {}
        runs["hand-tuned"] = rollout_gains(30.0, 0.5, 1.0, args.tilt_deg, args.seed)
        try:
            runs["GA baseline"] = rollout_gains(
                *load_gains_from_json("baseline_gains.json"), args.tilt_deg, args.seed)
        except FileNotFoundError:
            pass
        model = RESULTS.parent / "models" / "ppo" / "ppo_balance.zip"
        if model.exists():
            runs["PPO"] = rollout_policy(str(model), args.tilt_deg, args.seed)
        render(Path(args.out), runs, args.fps, "3 deg push - same sim, same seed")
    elif args.model:
        states = rollout_policy(args.model, args.tilt_deg, args.seed)
        render(Path(args.out), {"PPO policy": states}, args.fps)
    else:
        if None in (args.kp, args.ki, args.kd):
            parser.error("give --kp/--ki/--kd, --model, or --compare")
        states = rollout_gains(args.kp, args.ki, args.kd, args.tilt_deg, args.seed)
        render(Path(args.out), {"PID": states}, args.fps)


if __name__ == "__main__":
    main()
