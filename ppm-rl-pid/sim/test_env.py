"""Sanity tests for balance_env.py (run: python test_env.py)."""

import numpy as np

from balance_env import BalanceEnv


def action_for(env: BalanceEnv, kp: float, ki: float, kd: float) -> np.ndarray:
    """Inverse of the env's gain mapping: gains -> normalized action."""
    vals, acts = [], []
    for g, (lo, hi) in zip((kp, ki, kd), env.cfg.gain_ranges):
        vals.append(g)
        acts.append(2.0 * (g - lo) / (hi - lo) - 1.0)
    return np.clip(np.array(acts), -1.0, 1.0)


def rollout(action: np.ndarray, init_tilt: float = 0.05, seed: int = 0):
    env = BalanceEnv(seed=seed)
    env.cfg.init_tilt_rad = init_tilt
    env.reset()
    total, done = 0.0, False
    while not done:
        _, r, done, info = env.step(action)
        total += r
    return env, total, info


def test_uncontrolled_falls():
    env = BalanceEnv(seed=0)
    zero = action_for(env, 0.0, 0.0, 0.0)
    env, _, info = rollout(zero, init_tilt=0.1)
    assert abs(env.theta) > env.cfg.max_tilt_rad, (
        f"uncontrolled robot did not fall, tilt={np.degrees(env.theta):.1f} deg"
    )
    print(f"PASS uncontrolled falls at t={info['t']:.2f}s "
          f"(tilt {np.degrees(env.theta):.1f} deg)")


def test_hand_tuned_balances():
    env = BalanceEnv(seed=0)
    good = action_for(env, 30.0, 0.5, 1.0)
    env, ret, info = rollout(good, init_tilt=0.05)
    assert abs(env.theta) <= env.cfg.max_tilt_rad, (
        f"hand-tuned gains fell, tilt={np.degrees(env.theta):.1f} deg"
    )
    print(f"PASS hand-tuned balances for {info['t']:.2f}s "
          f"(return {ret:.2f}, final tilt {np.degrees(env.theta):.2f} deg)")


def test_deterministic():
    env = BalanceEnv(seed=3)
    a = action_for(env, 30.0, 0.5, 1.0)
    e1, r1, _ = rollout(a, seed=3)
    e2, r2, _ = rollout(a, seed=3)
    assert np.isclose(r1, r2) and np.isclose(e1.theta, e2.theta), "not deterministic"
    print(f"PASS deterministic (return {r1:.4f})")


if __name__ == "__main__":
    test_uncontrolled_falls()
    test_hand_tuned_balances()
    test_deterministic()
    print("all sim tests passed")
