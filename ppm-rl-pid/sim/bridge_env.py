"""Replica of the Gazebo bridge's control law on the TeeterBot wheel drive.

The bridge (gazebo/ui_bridge.py) runs at 50 Hz, in degrees:

    stick = lowpass(stick, 0.35)                  # 50 Hz smoothing
    guard = clamp((10 - |pitch|) / 6, 0, 1)       # fade driving as it tilts
    v_des = stick / 15 * 0.45 * guard             # stick in deg -> m/s target
    v_eff = slew(v_des, BAL_SLEW)                 # optional acceleration limit
    lean  = clamp(4.0 * lp(v_eff - xdot), +-5)    # outer speed loop
    err   = pitch - lean
    v_cmd = clamp(kp*err + ki*I + kd*lp(rate), +-0.8)  # balance loop (V_LIMIT)
    v_cmd += 0.3 * (v_eff - xdot)                 # direct speed term (BAL_KV)
    v_cmd += FF * v_eff                          # speed feedforward (BAL_FF)

`lp` is a 50 Hz low-pass (BAL_LEAN_LP / BAL_RATE_LP) and kp/ki/kd are scaled
by BAL_GAIN_SCALE after the net's clamp.

and Gazebo's DiffDrive turns v_cmd into wheel speeds - a velocity servo with
an acceleration limit, NOT a force like BalanceEnv's cart-pole.

Calibration (2026-12-23): the plant constants below are fitted to a recorded
Gazebo trace (`results/gazebo_trace.csv`) with the real bridge in closed loop
(`tools/calibrate_bridge.py`). The fit matches pitch to 1.8 deg RMSE and
reproduces the recorded behaviour: back-and-forth at 0.4 m/s stays up, a 0.8
m/s step tips it. The earlier replica had none of this: it used V_LIMIT=4.0
(eight times the real clamp), had no direct speed term and trained gains on a
different scale than the bridge deployed - the main reason its policy did not
transfer.

Gains are absolute values in the bridge's own units (kp: m/s per deg,
ki: m/s per deg*s, kd: m/s per deg/s), so a policy trained here can be deployed
without a unit conversion.

Smoke test: python sim/bridge_env.py
"""

from __future__ import annotations

import numpy as np

try:  # normal use: imported from the repo root
    from sim.balance_env import SimConfig
except ImportError:  # running inside sim/
    from balance_env import SimConfig

# TeeterBot / bridge constants (gazebo/ui_bridge.py + the SDF).
COM_LENGTH = 0.9       # m, effective pendulum length (fitted)
GRAVITY = 9.81
ANGLE_DAMPING = 3.0    # 1/s on pitch rate (fitted; a velocity-servoed wheel
                       # strongly damps body tilt)
WHEEL_TAU = 0.0303     # s, wheel speed servo time constant (fitted)
WHEEL_A_MAX = 33.04    # m/s^2, wheel acceleration limit (fitted)
V_LIMIT = 0.8          # m/s, bridge output clamp (BAL_VLIM)
KV_SPEED = 0.3         # m/s per m/s of speed error (BAL_KV)
FF_SPEED = 0.0        # feedforward of the speed target (BAL_FF)
DELAY_TICKS = 1        # bridge ticks of actuation delay (fitted: 20 ms)
MAX_STICK_PITCH = 15.0  # deg
# Full stick must stay well below V_LIMIT: at 0.8 m/s the wheel servo has no
# headroom left to accelerate and lean the body back, so the robot tips
# forward at the speed cap (the "faster and faster then collapse" bug).
MAX_SPEED = 0.45       # m/s at full stick (BAL_VMAX)
LEAN_KV = 4.0          # deg of lean per m/s of speed error
MAX_LEAN = 5.0         # deg
SLEW = 0.0             # m/s^2 speed-target slew limit (BAL_SLEW), 0 = off
LEAN_LP = 1.0         # low-pass alpha on the lean speed error (BAL_LEAN_LP)
RATE_LP = 0.15        # low-pass alpha on the pitch rate (BAL_RATE_LP), 1 = off
GAIN_SCALE = 0.6      # scale on kp/ki/kd after the net's clamp (BAL_GAIN_SCALE)
# Same input shaping as the bridge (gazebo/ui_bridge.py).
STICK_SMOOTH = 0.35    # 50 Hz low-pass alpha on the stick
GUARD_START = 4.0      # deg |pitch| where the driving request starts to fade
GUARD_END = 10.0       # deg |pitch| where only balancing is left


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
            episode_seconds=10.0,
            max_position_m=20.0,  # driving is the point - no arena wall
            # Absolute gains in the bridge's units; the hand-tuned baseline
            # (0.6, 0.0, 0.05) sits inside the ranges. ki is capped at the
            # bridge's clamp (0.008) so training matches deployment.
            gain_ranges=((0.35, 0.8), (0.0, 0.008), (0.01, 0.09)),
        )
        self.bridge_dt = 0.02   # the real bridge ticks at 50 Hz
        self.rng = np.random.default_rng(seed)
        self.obs_dim = 4
        self.act_dim = 3
        self.reset()

    # ---------------------------------------------------------------- helpers
    def _stick_profile(self) -> None:
        """Adversarial full-range stick (deg) for this episode.

        Includes holds at full stick, random partial values, zeros and fast
        reversals (0.3-2.5 s segments) so the gains must survive any joystick
        input the user can give.
        """
        self._profile, t = [], 0.0
        while t < self.cfg.episode_seconds + 1.0:
            r = float(self.rng.random())
            if r < 0.25:
                stick = 0.0
            elif r < 0.55:
                stick = float(self.rng.choice([-MAX_STICK_PITCH, MAX_STICK_PITCH]))
            else:
                stick = float(self.rng.uniform(-MAX_STICK_PITCH, MAX_STICK_PITCH))
            dur = float(self.rng.uniform(0.3, 2.5))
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
        self.pitch_sp = 0.0   # smoothed stick, same as the bridge
        self._v_eff = 0.0
        self._lean_err = 0.0
        self._rate_f = 0.0
        self._cmd_delay = [0.0] * (DELAY_TICKS + 1)
        self._stick_profile()
        return self._observe()

    def step(self, action: np.ndarray) -> tuple[np.ndarray, float, bool, dict]:
        action = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        gains = np.array([
            lo + (a + 1.0) * 0.5 * (hi - lo)
            for a, (lo, hi) in zip(action, self.cfg.gain_ranges)
        ])
        kp, ki, kd = gains
        kp *= GAIN_SCALE
        ki *= GAIN_SCALE
        kd *= GAIN_SCALE
        n_bridge = int(round(self.cfg.rl_step_dt / self.bridge_dt))
        n_phys = int(round(self.bridge_dt / self.cfg.physics_dt))
        reward = 0.0
        done = False

        for _ in range(n_bridge):
            # --- the bridge's 50 Hz PID (degrees, exactly as ui_bridge.py) ---
            pitch_deg = np.degrees(self.theta)
            self._rate_f += RATE_LP * (np.degrees(self.theta_dot) - self._rate_f)
            rate_dps = self._rate_f
            self.pitch_sp += STICK_SMOOTH * (self._stick() - self.pitch_sp)
            guard = clamp((GUARD_END - abs(pitch_deg)) / (GUARD_END - GUARD_START),
                          0.0, 1.0)
            v_des = (self.pitch_sp / MAX_STICK_PITCH) * MAX_SPEED
            v_raw = v_des * guard
            if SLEW > 0.0:
                self._v_eff += clamp(v_raw - self._v_eff,
                                     -SLEW * self.bridge_dt, SLEW * self.bridge_dt)
            else:
                self._v_eff = v_raw
            v_eff = self._v_eff
            self._lean_err += LEAN_LP * ((v_eff - self.x_dot) - self._lean_err)
            lean_sp = clamp(LEAN_KV * self._lean_err, -MAX_LEAN, MAX_LEAN)
            error = pitch_deg - lean_sp
            self.integral = clamp(self.integral + error * self.bridge_dt, -50.0, 50.0)
            v_cmd = kp * error + ki * self.integral + kd * rate_dps
            v_cmd += KV_SPEED * (v_eff - self.x_dot)  # direct speed control
            v_cmd += FF_SPEED * v_eff                # speed feedforward
            self._cmd_delay.append(clamp(v_cmd, -V_LIMIT, V_LIMIT))
            v_cmd = self._cmd_delay.pop(0)            # actuation delay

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
                    - 8.0 * self.theta ** 2 * self.cfg.physics_dt
                    - 0.2 * (self.x_dot - v_eff) ** 2 * self.cfg.physics_dt
                )
                if abs(self.theta) > self.cfg.max_tilt_rad \
                        or abs(self.x) > self.cfg.max_position_m:
                    done = True
                    reward -= 10.0
                    break
            if done:
                break

        self.t += self.cfg.rl_step_dt
        if self.t >= self.cfg.episode_seconds:
            done = True
        info = {"gains": gains, "t": self.t, "stick": self._stick(),
                "v_eff": self._v_eff}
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

    for kp, kd in ((0.0, 0.0), (0.3, 0.03), (0.6, 0.05), (0.9, 0.08),
                   (0.2, 0.02), (1.2, 0.12)):
        t, th, ret = run(kp, 0.02, kd)
        print(f"kp={kp:4} kd={kd:5} -> survived {t:4.1f}s  final tilt {th:+6.1f} deg  "
              f"return {ret:+.2f}")
