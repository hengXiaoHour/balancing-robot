"""Fit the bridge-replica plant (sim/bridge_env.py) to a recorded Gazebo trace.

The replica is

    x_ddot = clamp((v_cmd - x_dot) / WHEEL_TAU, +-WHEEL_A_MAX)
    th_ddot = (g/COM_LENGTH) sin(th) - (x_ddot/COM_LENGTH) cos(th)
              - ANGLE_DAMPING * th_dot

An open-loop replay of the logged v_cmd diverges: the plant is unstable, so the
tiniest model error explodes and every parameter walks to its bound. Instead
the model runs the SAME 50 Hz bridge control law as the real one, driven by the
logged stick command (v_des). That keeps the comparison in closed loop, like
Gazebo.

Usage:
    python tools/calibrate_bridge.py [--trace results/gazebo_trace.csv]
"""

from __future__ import annotations

import argparse
import csv
import json
import math

import numpy as np

PHYSICS_DT = 0.002
BRIDGE_DT = 0.02
XDOT_ALPHA = 0.3    # gz_io.py's low-pass on the differentiated pose speed
PITCH_WEIGHT = 1.0  # loss weight on pitch (deg^2)
XDOT_WEIGHT = 20.0  # loss weight on speed ((m/s)^2)
MAX_FIT_PITCH = 20.0  # ignore rows past this tilt (post-fall data)

# The gazebo bridge gains the trace was recorded with (ui_bridge.py defaults).
KP, KD, KI, KV = 0.6, 0.05, 0.0, 0.3
V_LIMIT = 0.8
LEAN_KV, MAX_LEAN = 4.0, 8.0


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def load_segments(path: str) -> list[dict]:
    """Armed, upright, contiguous runs of the trace."""
    rows = list(csv.DictReader(open(path)))
    t = np.array([float(r["t"]) for r in rows])
    armed = np.array([int(r["armed"]) for r in rows])
    pitch = np.array([float(r["pitch"]) for r in rows])
    xdot = np.array([float(r["xdot"]) for r in rows])
    rate = np.array([float(r["rate"]) for r in rows])
    v_des = np.array([float(r["v_des"]) for r in rows])

    segments, i = [], 0
    while i < len(t):
        if armed[i] == 1 and abs(pitch[i]) < MAX_FIT_PITCH:
            j = i
            while (j + 1 < len(t) and armed[j + 1] == 1
                   and abs(pitch[j + 1]) < MAX_FIT_PITCH
                   and t[j + 1] - t[j] < 0.2):
                j += 1
            if j - i > 40:  # at least ~1 s
                segments.append(dict(
                    t=t[i:j + 1].copy(), pitch=pitch[i:j + 1].copy(),
                    rate=rate[i:j + 1].copy(), xdot=xdot[i:j + 1].copy(),
                    v_des=v_des[i:j + 1].copy(), start=i))
            i = j + 1
        else:
            i += 1
    return segments


def simulate(seg: dict, tau: float, a_max: float, damping: float,
             com_len: float, delay_ticks: int = 0) -> tuple[np.ndarray, np.ndarray]:
    """Closed-loop replay of seg['v_des'] with the bridge law; (pitch, xdot)."""
    theta = math.radians(seg["pitch"][0])
    theta_dot = math.radians(seg["rate"][0])
    x_dot = float(seg["xdot"][0])
    xdot_est = float(seg["xdot"][0])
    times = seg["t"]
    v_des = seg["v_des"]

    n = int(round((times[-1] - times[0]) / PHYSICS_DT))
    model_pitch = np.empty(len(times))
    model_xdot = np.empty(len(times))
    m = 0
    model_pitch[0] = math.degrees(theta)
    model_xdot[0] = xdot_est
    v_cmd = 0.0
    cmd_delay: list[float] = [0.0] * (delay_ticks + 1)
    last_tick = -1
    for step in range(1, n + 1):
        now = times[0] + step * PHYSICS_DT
        while m + 1 < len(times) and times[m + 1] <= now + 1e-9:
            m += 1
            model_pitch[m] = math.degrees(theta)
            model_xdot[m] = xdot_est

        # --- the bridge's 50 Hz PID, exactly as ui_bridge.py ---
        tick = int(now / BRIDGE_DT)
        if tick != last_tick:
            last_tick = tick
            pitch_deg = math.degrees(theta)
            rate_dps = math.degrees(theta_dot)
            v_set = float(v_des[m])
            lean_sp = clamp(LEAN_KV * (v_set - xdot_est), -MAX_LEAN, MAX_LEAN)
            error = pitch_deg - lean_sp
            raw = clamp(KP * error + KI * 0.0 + KD * rate_dps, -V_LIMIT, V_LIMIT)
            raw += KV * (v_set - xdot_est)
            cmd_delay.append(clamp(raw, -V_LIMIT, V_LIMIT))
            v_cmd = cmd_delay.pop(0)
            # The bridge's speed estimate is a 0.3 low-pass at the pose rate
            # (~60 Hz); one 50 Hz update per tick is close enough.
            xdot_est += XDOT_ALPHA * (x_dot - xdot_est)

        x_ddot = clamp((v_cmd - x_dot) / tau, -a_max, a_max)
        th_ddot = (9.81 / com_len) * math.sin(theta) \
            - (x_ddot / com_len) * math.cos(theta) \
            - damping * theta_dot
        theta_dot += th_ddot * PHYSICS_DT
        theta += theta_dot * PHYSICS_DT
        x_dot += x_ddot * PHYSICS_DT
    return model_pitch, model_xdot


def loss_of(segments: list[dict], params: dict) -> tuple[float, float, float]:
    sq_pitch, sq_xdot = [], []
    for seg in segments:
        mp, mx = simulate(seg, **params)
        sq_pitch.append((mp - seg["pitch"]) ** 2)
        sq_xdot.append((mx - seg["xdot"]) ** 2)
    p = float(np.mean(np.concatenate(sq_pitch)))
    x = float(np.mean(np.concatenate(sq_xdot)))
    return PITCH_WEIGHT * p + XDOT_WEIGHT * x, p, x


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--trace", default="results/gazebo_trace.csv")
    parser.add_argument("--out", default="results/bridge_calibration.json")
    args = parser.parse_args()

    segments = load_segments(args.trace)
    print(f"{len(segments)} fit segments, "
          f"{sum(len(s['t']) for s in segments)} rows")
    for seg in segments:
        print(f"  t {seg['t'][0]:6.2f}-{seg['t'][-1]:6.2f}  "
              f"{len(seg['t']):4d} rows  max|pitch| "
              f"{np.abs(seg['pitch']).max():5.1f} deg")

    params = dict(tau=0.06, a_max=20.0, damping=0.2, com_len=0.39,
                  delay_ticks=0)
    best, _, _ = loss_of(segments, params)
    print(f"start {params} loss {best:.4f}")

    # Coordinate descent with multiplicative steps; the plant is cheap.
    steps = [0.5, 0.7, 0.85, 1.18, 1.4, 2.0]
    bounds = dict(tau=(0.01, 0.5), a_max=(2.0, 40.0),
                  damping=(0.0, 3.0), com_len=(0.15, 0.8))
    for _ in range(10):
        improved = False
        for name, (lo, hi) in bounds.items():
            base = params[name]
            candidates = [base]
            for s in steps:
                v = min(hi, max(lo, base * s))
                if v != base:
                    candidates.append(v)
            for value in candidates:
                trial = dict(params, **{name: value})
                score, _, _ = loss_of(segments, trial)
                if score < best - 1e-9:
                    best, params, improved = score, trial, True
        # discrete delay search
        for delay in (0, 1, 2, 3):
            trial = dict(params, delay_ticks=delay)
            score, _, _ = loss_of(segments, trial)
            if score < best - 1e-9:
                best, params, improved = score, trial, True
        if not improved:
            break
    score, pitch_mse, xdot_mse = loss_of(segments, params)
    print(f"fit   {json.dumps({k: round(v, 5) for k, v in params.items()})}")
    print(f"loss {score:.4f}  pitch RMSE {math.sqrt(pitch_mse):.2f} deg  "
          f"xdot RMSE {math.sqrt(xdot_mse):.3f} m/s")

    with open(args.out, "w") as fh:
        json.dump({**{k: round(v, 5) for k, v in params.items()},
                   "loss": round(score, 5),
                   "pitch_rmse_deg": round(math.sqrt(pitch_mse), 3),
                   "xdot_rmse_mps": round(math.sqrt(xdot_mse), 4),
                   "segments": [[round(s["t"][0], 2), round(s["t"][-1], 2)]
                                for s in segments]}, fh, indent=2)
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
