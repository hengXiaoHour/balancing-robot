"""Gymnasium wrapper around BalanceEnv, for Stable Baselines3 / PPO.

Keeps balance_env.py dependency-free: this module is the only place that
imports gymnasium.

    from sim.gym_wrapper import BalanceGymEnv
    env = BalanceGymEnv(seed=0)
    obs, info = env.reset(seed=0)
    obs, reward, terminated, truncated, info = env.step(env.action_space.sample())

Smoke test (needs gymnasium): python sim/gym_wrapper.py
"""

from __future__ import annotations

import gymnasium as gym
import numpy as np
from gymnasium import spaces

try:  # normal use: imported as sim.gym_wrapper from the repo root
    from sim.balance_env import BalanceEnv, RobotParams, SimConfig
    from sim.bridge_env import BridgeEnv
except ImportError:  # running inside sim/ (python gym_wrapper.py)
    from balance_env import BalanceEnv, RobotParams, SimConfig
    from bridge_env import BridgeEnv


class BalanceGymEnv(gym.Env):
    """BalanceEnv with the Gymnasium API (5-tuple step, seeded reset).

    - action: Box(-1, 1, (3,)), mapped by BalanceEnv to the (kp, ki, kd) gains.
    - observation: Box(4,), [theta, theta_dot, x, x_dot].

    An episode is terminated when the robot falls (|theta| > max_tilt_rad or
    |x| > max_position_m) and truncated when it reaches episode_seconds.
    """

    metadata = {"render_modes": ["human"], "render_fps": 50}

    def __init__(
        self,
        robot: RobotParams | None = None,
        cfg: SimConfig | None = None,
        seed: int | None = None,
        render_mode: str | None = None,
    ):
        super().__init__()
        if render_mode not in (None, "human"):
            raise ValueError(f"unsupported render_mode: {render_mode!r}")
        self.render_mode = render_mode
        self.env = BalanceEnv(robot=robot, cfg=cfg, seed=seed)
        # Generous safety bounds: the sim terminates at |theta| > 0.5 rad and
        # |x| > 2 m, so these are never hit in practice; they are kept finite
        # so normalizers / env checkers accept the space.
        self.observation_space = spaces.Box(
            low=np.array([-np.pi, -50.0, -10.0, -50.0], dtype=np.float32),
            high=np.array([np.pi, 50.0, 10.0, 50.0], dtype=np.float32),
            dtype=np.float32,
        )
        self.action_space = spaces.Box(
            low=-np.ones(3, dtype=np.float32),
            high=np.ones(3, dtype=np.float32),
            dtype=np.float32,
        )

    def reset(self, *, seed: int | None = None, options: dict | None = None):
        super().reset(seed=seed)
        if seed is not None:  # re-seed the simulator so episodes are reproducible
            self.env.rng = np.random.default_rng(seed)
        obs = self.env.reset()
        return obs.astype(np.float32), {}

    def step(self, action):
        obs, reward, done, info = self.env.step(action)
        terminated = bool(
            abs(obs[0]) > self.env.cfg.max_tilt_rad
            or abs(obs[2]) > self.env.cfg.max_position_m
        )
        # BalanceEnv sets done=True both on a fall and on timeout; only the
        # timeout is a truncation as far as Gymnasium is concerned.
        truncated = bool(done and not terminated)
        if self.render_mode == "human":
            self.render()
        return obs.astype(np.float32), float(reward), terminated, truncated, info

    def render(self):
        if self.render_mode != "human":
            return None
        print(
            f"t={self.env.t:5.2f}s  theta={np.degrees(self.env.theta):7.2f} deg  "
            f"x={self.env.x:6.3f} m"
        )
        return None

    def close(self):
        super().close()


class BridgeGymEnv(BalanceGymEnv):
    """BridgeEnv (the Gazebo bridge's control law) with the Gymnasium API.

    Same observation/action interface as BalanceGymEnv - action: Box(-1, 1, (3,))
    mapped to the bridge PID gains (kp, ki, kd).
    """

    def __init__(self, cfg: SimConfig | None = None, seed: int | None = None,
                 render_mode: str | None = None):
        gym.Env.__init__(self)
        if render_mode not in (None, "human"):
            raise ValueError(f"unsupported render_mode: {render_mode!r}")
        self.render_mode = render_mode
        self.env = BridgeEnv(cfg=cfg, seed=seed)
        self.observation_space = spaces.Box(
            low=np.array([-np.pi, -50.0, -30.0, -50.0], dtype=np.float32),
            high=np.array([np.pi, 50.0, 30.0, 50.0], dtype=np.float32),
            dtype=np.float32,
        )
        self.action_space = spaces.Box(
            low=-np.ones(3, dtype=np.float32),
            high=np.ones(3, dtype=np.float32),
            dtype=np.float32,
        )


if __name__ == "__main__":
    env = BalanceGymEnv(seed=0)
    obs, info = env.reset(seed=0)
    total, terminated, truncated = 0.0, False, False
    while not (terminated or truncated):
        obs, reward, terminated, truncated, info = env.step(env.action_space.sample())
        total += reward
    print(
        f"smoke episode: {env.env.steps} RL steps, return {total:.2f}, "
        f"terminated={terminated}, truncated={truncated}"
    )
