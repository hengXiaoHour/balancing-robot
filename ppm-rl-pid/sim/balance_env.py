"""2-wheel self-balancing robot simulator for RL-based PID tuning.

Plant: inverted pendulum on a cart (cart = wheel/body base, driven by motor force).
Controller: the robot's own PID loop runs at 1 kHz inside the sim; the RL agent
only sets the PID gains (Kp, Ki, Kd) at a slower rate (default 50 Hz).

Pure numpy, no gym dependency: BalanceEnv exposes the usual
reset()/step(action) API.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class RobotParams:
    """Physical parameters. Defaults are first guesses; measure the real robot."""

    body_mass: float = 0.45      # kg, pendulum body (ESP32, battery, chassis)
    base_mass: float = 0.25      # kg, wheels + motors equivalent mass
    com_length: float = 0.08     # m, pivot -> center of mass
    inertia: float = 0.002       # kg m^2, body inertia about its COM
    wheel_radius: float = 0.0325 # m
    gravity: float = 9.81
    cart_friction: float = 0.8   # N s/m on horizontal motion
    angle_damping: float = 0.002 # N m s/rad on the pendulum
    motor_force_gain: float = 30.0  # N per unit PID output
    motor_deadzone: float = 0.03    # fraction of full output
    control_delay_steps: int = 1    # 1 kHz steps of actuation delay


def teeterbot_params() -> RobotParams:
    """TeeterBot (github.com/robustify/teeterbot, BSD-2) from gazebo/models.

    Wheels r=0.2 m, 2 x 1 kg; body 10 kg with its COM 0.39 m above the axle
    (link at z=0.6, axle at z=0.21) and iyy=0.6083. DiffDrive allows 20 m/s^2,
    i.e. ~240 N on 12 kg at full command.
    """
    return RobotParams(
        body_mass=10.0, base_mass=2.0, com_length=0.39, inertia=0.6083,
        wheel_radius=0.2, cart_friction=0.5, angle_damping=0.2,
        motor_force_gain=240.0,
    )


@dataclass
class SimConfig:
    """Simulation / episode settings."""

    physics_dt: float = 0.0005   # s, integrator step
    pid_dt: float = 0.001        # s, PID loop (matches firmware 1 kHz)
    rl_step_dt: float = 0.02     # s, how often the agent updates gains (50 Hz)
    episode_seconds: float = 5.0
    max_tilt_rad: float = 0.5    # terminate near ~28.6 deg
    max_position_m: float = 2.0
    init_tilt_rad: float = 0.05
    sensor_noise_rad: float = 0.0
    gain_ranges: tuple[tuple[float, float], ...] = field(
        default_factory=lambda: ((0.0, 40.0), (0.0, 5.0), (0.0, 20.0))
    )
    # Reward penalty on normalized gain magnitude. The alive bonus saturates
    # for any gains that balance, so without it PPO parks on a range boundary
    # instead of picking interior, state-dependent gains.
    gain_penalty: float = 0.0


class PID:
    """The firmware-style PID the RL agent tunes (output clamped, integral clamped)."""

    def __init__(self, kp: float, ki: float, kd: float,
                 out_limit: float = 1.0, integral_limit: float = 0.5):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_limit = out_limit
        self.integral_limit = integral_limit
        self.integral = 0.0
        self.prev_error = 0.0

    def set_gains(self, kp: float, ki: float, kd: float) -> None:
        self.kp, self.ki, self.kd = kp, ki, kd

    def reset(self) -> None:
        self.integral = 0.0
        self.prev_error = 0.0

    def update(self, error: float, dt: float) -> float:
        self.integral = float(
            np.clip(self.integral + error * dt, -self.integral_limit, self.integral_limit)
        )
        derivative = (error - self.prev_error) / dt
        self.prev_error = error
        out = self.kp * error + self.ki * self.integral + self.kd * derivative
        return float(np.clip(out, -self.out_limit, self.out_limit))


class BalanceEnv:
    """RL environment: action = PID gains, reward = stay upright near origin."""

    def __init__(self, robot: RobotParams | None = None,
                 cfg: SimConfig | None = None, seed: int | None = None):
        self.robot = robot or RobotParams()
        self.cfg = cfg or SimConfig()
        self.rng = np.random.default_rng(seed)
        self.pid = PID(0.0, 0.0, 0.0)
        self.obs_dim = 4  # [theta, theta_dot, x, x_dot]
        self.act_dim = 3
        self._act_queue: list[float] = []
        self.reset()

    # ---------------------------------------------------------------- helpers
    def _derivatives(self, theta: float, theta_dot: float, x_dot: float,
                     force: float) -> tuple[float, float]:
        """Solve the cart-pole equations for (x_ddot, theta_ddot)."""
        p, c = self.robot, self.cfg
        sin_t, cos_t = np.sin(theta), np.cos(theta)
        a11 = p.base_mass + p.body_mass
        a12 = p.body_mass * p.com_length * cos_t
        a21 = a12
        a22 = p.inertia + p.body_mass * p.com_length ** 2
        b1 = force - p.cart_friction * x_dot \
            + p.body_mass * p.com_length * theta_dot ** 2 * sin_t
        b2 = p.body_mass * p.gravity * p.com_length * sin_t \
            - p.angle_damping * theta_dot
        det = a11 * a22 - a12 * a21
        x_ddot = (b1 * a22 - a12 * b2) / det
        theta_ddot = (a11 * b2 - a21 * b1) / det
        return x_ddot, theta_ddot

    def _motor_force(self, pid_out: float) -> float:
        """Apply deadzone and delay to the PID output, return a force in N."""
        u = pid_out
        if abs(u) < self.robot.motor_deadzone:
            u = 0.0
        else:
            u = np.sign(u) * (abs(u) - self.robot.motor_deadzone) / (
                1.0 - self.robot.motor_deadzone
            )
        self._act_queue.append(u)
        if len(self._act_queue) > self.robot.control_delay_steps:
            u = self._act_queue.pop(0)
        else:
            u = 0.0
        return u * self.robot.motor_force_gain

    def _observe(self) -> np.ndarray:
        return np.array(
            [self.theta, self.theta_dot, self.x, self.x_dot], dtype=np.float32
        )

    # ------------------------------------------------------------------- API
    def reset(self) -> np.ndarray:
        self.theta = self.cfg.init_tilt_rad * self.rng.uniform(-1, 1)
        self.theta_dot = 0.0
        self.x = 0.0
        self.x_dot = 0.0
        self.t = 0.0
        self.steps = 0
        self.pid.reset()
        self._act_queue = []
        self._last_gains = None
        return self._observe()

    def set_gains(self, kp: float, ki: float, kd: float) -> None:
        self.pid.set_gains(kp, ki, kd)

    def step(self, action: np.ndarray) -> tuple[np.ndarray, float, bool, dict]:
        """One RL step: clip action, map to gains, run the 1 kHz PID + physics."""
        action = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        gains = np.array([
            lo + (a + 1.0) * 0.5 * (hi - lo)
            for a, (lo, hi) in zip(action, self.cfg.gain_ranges)
        ])
        prev_gains = self._last_gains if self._last_gains is not None else gains.copy()
        self._last_gains = gains.copy()
        self.pid.set_gains(*gains)
        n_pid = int(round(self.cfg.rl_step_dt / self.cfg.pid_dt))
        n_phys = int(round(self.cfg.pid_dt / self.cfg.physics_dt))
        reward = 0.0
        done = False

        for _ in range(n_pid):
            measured = self.theta + self.rng.normal(0, self.cfg.sensor_noise_rad)
            # positive tilt needs positive motor force (drive the base under the body)
            pid_out = self.pid.update(measured, self.cfg.pid_dt)
            force = self._motor_force(pid_out)
            for _ in range(n_phys):
                x_ddot, th_ddot = self._derivatives(
                    self.theta, self.theta_dot, self.x_dot, force
                )
                self.theta_dot += th_ddot * self.cfg.physics_dt
                self.theta += self.theta_dot * self.cfg.physics_dt
                self.x_dot += x_ddot * self.cfg.physics_dt
                self.x += self.x_dot * self.cfg.physics_dt

            # reward shaping at PID rate
            reward += (
                1.0 * self.cfg.pid_dt
                - 4.0 * self.theta ** 2 * self.cfg.pid_dt
                - 0.5 * self.x ** 2 * self.cfg.pid_dt
                - 0.05 * self.x_dot ** 2 * self.cfg.pid_dt
            )
            if abs(self.theta) > self.cfg.max_tilt_rad or abs(self.x) > self.cfg.max_position_m:
                done = True
                reward -= 1.0
                break

        # small penalty for jerky gain changes (normalized by gain range so it
        # cannot dwarf the alive bonus at large kp values)
        ranges = np.array([hi - lo for lo, hi in self.cfg.gain_ranges])
        reward -= 0.01 * float(np.sum(((gains - prev_gains) / ranges) ** 2))
        if self.cfg.gain_penalty:
            reward -= self.cfg.gain_penalty * float(np.sum((gains / ranges) ** 2))

        self.t += self.cfg.rl_step_dt
        self.steps += 1
        if self.t >= self.cfg.episode_seconds:
            done = True
        obs = self._observe()
        info = {"gains": np.array(gains), "t": self.t}
        return obs, float(reward), done, info


if __name__ == "__main__":
    env = BalanceEnv(seed=0)
    obs = env.reset()
    total, steps = 0.0, 0
    done = False
    while not done:
        # keep the same gains (action maps to the middle of each range)
        obs, r, done, info = env.step(np.array([0.25, -0.6, -0.4]))
        total += r
        steps += 1
    print(f"episode: {steps} RL steps, return {total:.2f}, "
          f"final tilt {np.degrees(env.theta):.1f} deg, x {env.x:.2f} m")
