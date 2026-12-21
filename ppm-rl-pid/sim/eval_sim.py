"""Evaluation harness: score a fixed PID gain set on the balance simulator.

Usage:
    python3 eval_sim.py --kp 30 --ki 0.5 --kd 1 --episodes 10 --tilt-deg 3
    python3 eval_sim.py --kp 0 --ki 0 --kd 0 --episodes 3 --json /tmp/out.json
"""

from __future__ import annotations

import argparse
import json

import numpy as np

from balance_env import BalanceEnv

METRIC_KEYS = (
    "survived_seconds", "final_tilt_deg", "rms_tilt_deg",
    "max_tilt_deg", "wheel_drift_m", "return",
)


def action_for(env: BalanceEnv, kp: float, ki: float, kd: float) -> np.ndarray:
    """Inverse of the env's linear gain mapping (same formula as test_env.py)."""
    acts = [
        2.0 * (g - lo) / (hi - lo) - 1.0
        for g, (lo, hi) in zip((kp, ki, kd), env.cfg.gain_ranges)
    ]
    return np.clip(np.array(acts, dtype=np.float64), -1.0, 1.0)


def run_episode(kp: float, ki: float, kd: float, tilt_deg: float, seed: int) -> dict:
    """One episode with constant gains. A fall ends it early with fell=True."""
    env = BalanceEnv(seed=seed)
    env.cfg.init_tilt_rad = float(np.radians(tilt_deg))
    env.reset()
    action = action_for(env, kp, ki, kd)
    tilts: list[float] = []
    total, done = 0.0, False
    while not done:
        _, reward, done, _ = env.step(action)
        total += reward
        tilts.append(float(np.degrees(env.theta)))
    fell = bool(abs(env.theta) > env.cfg.max_tilt_rad
                or abs(env.x) > env.cfg.max_position_m)
    return {
        "seed": seed,
        "survived_seconds": float(env.t),
        "fell": fell,
        "final_tilt_deg": float(np.degrees(env.theta)),
        "rms_tilt_deg": float(np.sqrt(np.mean(np.square(tilts)))),
        "max_tilt_deg": float(np.max(np.abs(tilts))),
        "wheel_drift_m": float(abs(env.x)),
        "return": float(total),
    }


def evaluate_gains(kp: float, ki: float, kd: float, episodes: int = 10,
                   tilt_deg: float = 3.0, seed0: int = 0) -> dict:
    """Score one fixed gain set over `episodes` seeded episodes."""
    eps = [run_episode(kp, ki, kd, tilt_deg, seed0 + i) for i in range(episodes)]
    aggregate = {
        key: {
            "mean": float(np.mean([e[key] for e in eps])),
            "min": float(np.min([e[key] for e in eps])),
            "max": float(np.max([e[key] for e in eps])),
        }
        for key in METRIC_KEYS
    }
    aggregate["falls"] = int(sum(e["fell"] for e in eps))
    aggregate["fall_rate"] = aggregate["falls"] / episodes
    return {
        "gains": {"kp": kp, "ki": ki, "kd": kd},
        "tilt_deg": tilt_deg,
        "episodes": eps,
        "aggregate": aggregate,
    }


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--kp", type=float, required=True)
    parser.add_argument("--ki", type=float, required=True)
    parser.add_argument("--kd", type=float, required=True)
    parser.add_argument("--episodes", type=int, default=10)
    parser.add_argument("--tilt-deg", type=float, default=3.0,
                        dest="tilt_deg")
    parser.add_argument("--seed0", type=int, default=0)
    parser.add_argument("--json", metavar="PATH", default=None,
                        help="write the full result dict as JSON to PATH")
    args = parser.parse_args(argv)

    result = evaluate_gains(args.kp, args.ki, args.kd, args.episodes,
                            args.tilt_deg, args.seed0)

    print(f"gains kp={args.kp} ki={args.ki} kd={args.kd}  "
          f"episodes={args.episodes}  tilt={args.tilt_deg} deg")
    print(f"{'ep':>2} {'seed':>4} {'surv_s':>6} {'fell':>4} {'final':>7} "
          f"{'rms':>6} {'max':>6} {'drift':>6} {'return':>8}")
    for i, e in enumerate(result["episodes"]):
        print(f"{i:>2} {e['seed']:>4} {e['survived_seconds']:>6.2f} "
              f"{'YES' if e['fell'] else 'no':>4} {e['final_tilt_deg']:>7.2f} "
              f"{e['rms_tilt_deg']:>6.2f} {e['max_tilt_deg']:>6.2f} "
              f"{e['wheel_drift_m']:>6.3f} {e['return']:>8.2f}")

    agg = result["aggregate"]
    print()
    print(f"{'metric':<16} {'mean':>8} {'min':>8} {'max':>8}")
    for key in METRIC_KEYS:
        a = agg[key]
        print(f"{key:<16} {a['mean']:>8.3f} {a['min']:>8.3f} {a['max']:>8.3f}")
    print(f"falls: {agg['falls']}/{args.episodes}")

    if args.json:
        with open(args.json, "w", encoding="utf-8") as fh:
            json.dump(result, fh, indent=2)
        print(f"wrote {args.json}")


if __name__ == "__main__":
    main()
