"""Replica of the Gazebo bridge's control law on the TeeterBot wheel drive.

The bridge (gazebo/ui_bridge.py) runs at 50 Hz, in degrees:

    v_des = stick / 15 * 1.5                      # stick in deg -> m/s target
    lean  = clamp(4.0 * (v_des - xdot), +-8)      # outer speed loop
    err   = pitch - lean
    v_cmd = clamp(kp*err + ki*I + kd*rate, +-V_LIMIT)

and Gazebo's DiffDrive turns v_cmd into wheel speeds - a velocity servo with
a ~20 m/s^2 acceleration limit - NOT a force like BalanceEnv's cart-pole.
That structural difference (velocity command + speed loop vs. force + pure
balance) is why a policy trained in BalanceEnv does not transfer.

Free parameters (tau, a_max, damping) are set to match the Gazebo TeeterBot
qualitatively: stationary balance with kp~0.2/kd~0.026, tipping under a
sustained large stick at speed.

Smoke test: python sim/bridge_env.py
"""

from __future__ import annotations

import numpy as np

try:  # normal use: imported from the repo root
    from sim.balance_env import SimConfig
except ImportError:  # running inside sim/
    from balance_env import SimConfig

# TeeterBot / bridge constants (gazebo/ui_bridge.py + the SDF).
COM_LENGTH = 0.39      # m, body COM above the axle
GRAVITY = 9.81
ANGLE_DAMPING = 0.2     # 1/s on pitch rate
WHEEL_TAU = 0.06       # s, wheel speed servo time constant
WHEEL_A_MAX = 20.0     # m/s^2, DiffDrive acceleration limit
V_LIMIT = 4.0          # m/s, bridge output clamp (BAL_VLIM used in tests)
MAX_STICK_PITCH = 15.0  # deg
MAX_SPEED = 1.5        # m/s at full stick
LEAN_KV = 4.0          # deg of lean per m/s of speed error
MAX_LEAN = 8.0         # deg


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


class BridgeEnv:
    """RL environment: action = (kp, ki, kd) of the bridge's 50 Hz PID.

    Observation [pitch (rad), pitch rate (rad/s), x (m), xdot (m/s)] - the
    stick command is a hidden disturbance (a random profile per episode), so
    the gains must be robust across driving, like the deployed 2-input net.
    """

    def __init__(self, cfg: SimConfig | None = None, seed: int | None = None):
        self.cfg = cfg or SimConfig(
            physics_dt=0.002,
            rl_step_dt=0.1,
            episode_seconds=6.0,
            max_position_m=20.0,  # driving is the point - no arena wall
            gain_ranges=((0.05, 1.2), (0.0, 0.2), (0.0, 0.2)),
        )
        self.bridge_dt = 0.02   # the real bridge ticks at 50 Hz
        self.rng = np.random.default_rng(seed)
        self.obs_dim = 4
        self.act_dim = 3
        self.reset()

    # ---------------------------------------------------------------- helpers
    def _stick_profile(self) -> None:
        """Random piecewise-constant stick (deg) for this episode."""
        self._profile, t = [], 0.0
        while t < self.cfg.episode_seconds + 1.0:
            stick = float(self.rng.choice([-10.0, -5.0, 0.0, 5.0, 10.0, 15.0]))
            dur = float(self.rng.uniform(1.0, 2.0))
            self._profile.append((t, t + dur, stick))
            t += dur

    def _stick(self) -> float:
        for t0, t1, stick in self._profile:
            if t0 <= self.t < t1:
                return stick
        return 0.0

    def _observe(self) -> np.ndarray:
        return np.array([self.theta, self.theta_dot, self.x, self.x_dot],
                        dtype=np.float32)

    # ------------------------------------------------------------------- API
    def reset(self) -> np.ndarray:
        self.theta = self.cfg.init_tilt_rad * self.rng.uniform(-1, 1)
        self.theta_dot = 0.0
        self.x = 0.0
        self.x_dot = 0.0
        self.t = 0.0
        self.integral = 0.0
        self._stick_profile()
        return self._observe()

    def step(self, action: np.ndarray) -> tuple[np.ndarray, float, bool, dict]:
        action = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        gains = np.array([
            lo + (a + 1.0) * 0.5 * (hi - lo)
            for a, (lo, hi) in zip(action, self.cfg.gain_ranges)
        ])
        kp, ki, kd = gains
        n_bridge = int(round(self.cfg.rl_step_dt / self.bridge_dt))
        n_phys = int(round(self.bridge_dt / self.cfg.physics_dt))
        reward = 0.0
        done = False

        for _ in range(n_bridge):
            # --- the bridge's 50 Hz PID (degrees, exactly as ui_bridge.py) ---
            pitch_deg = np.degrees(self.theta)
            rate_dps = np.degrees(self.theta_dot)
            v_des = (self._stick() / MAX_STICK_PITCH) * MAX_SPEED
            lean_sp = clamp(LEAN_KV * (v_des - self.x_dot), -MAX_LEAN, MAX_LEAN)
            error = pitch_deg - lean_sp
            self.integral = clamp(self.integral + error * self.bridge_dt, -50.0, 50.0)
            v_cmd = clamp(kp * error + ki * self.integral + kd * rate_dps,
                          -V_LIMIT, V_LIMIT)

            # --- TeeterBot wheel velocity servo + pendulum ---------------
            for _ in range(n_phys):
                x_ddot = clamp((v_cmd - self.x_dot) / WHEEL_TAU,
                               -WHEEL_A_MAX, WHEEL_A_MAX)
                th_ddot = (GRAVITY / COM_LENGTH) * np.sin(self.theta) \
                    - (x_ddot / COM_LENGTH) * np.cos(self.theta) \
                    - ANGLE_DAMPING * self.theta_dot
                self.theta_dot += th_ddot * self.cfg.physics_dt
                self.theta += self.theta_dot * self.cfg.physics_dt
                self.x_dot += x_ddot * self.cfg.physics_dt
                self.x += self.x_dot * self.cfg.physics_dt

                reward += (
                    1.0 * self.cfg.physics_dt
                    - 4.0 * self.theta ** 2 * self.cfg.physics_dt
                    - 0.3 * (self.x_dot - v_des) ** 2 * self.cfg.physics_dt
                )
                if abs(self.theta) > self.cfg.max_tilt_rad \
                        or abs(self.x) > self.cfg.max_position_m:
                    done = True
                    reward -= 1.0
                    break
            if done:
                break

        self.t += self.cfg.rl_step_dt
        if self.t >= self.cfg.episode_seconds:
            done = True
        info = {"gains": gains, "t": self.t, "stick": self._stick()}
        return self._observe(), float(reward), done, info


if __name__ == "__main__":
    import sys
    sys.path.insert(0, ".")

    def run(kp, ki, kd, seed=0):
        env = BridgeEnv(seed=seed)
        env.reset()
        a = np.array([2 * (g - lo) / (hi - lo) - 1
                      for g, (lo, hi) in zip((kp, ki, kd), env.cfg.gain_ranges)])
        total, done = 0.0, False
        while not done:
            _, r, done, _ = env.step(a)
            total += r
        return env.t, np.degrees(env.theta), total

    for kp, kd in ((0.0, 0.0), (0.2, 0.026), (0.4, 0.05), (0.6, 0.08),
                   (0.1, 0.01), (1.0, 0.1)):
        t, th, ret = run(kp, 0.0, kd)
        print(f"kp={kp:4} kd={kd:5} -> survived {t:4.1f}s  final tilt {th:+6.1f} deg  "
              f"return {ret:+.2f}")
