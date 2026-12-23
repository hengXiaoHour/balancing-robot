#!/usr/bin/env python3
"""Host bridge: the REAL firmware Web UI <-> Gazebo (Route C).

Serves the firmware UI unchanged from UI/ on HTTP :8080, speaks the
firmware's WebSocket protocol on :81, accepts gz_io.py's TCP JSON stream on
127.0.0.1:5555, and runs a 50 Hz PID that turns the UI stick into cmd_vel for
the Gazebo robot:

    cmd_vel = kp * (pitch_deg - stick_pitch_deg) + kd * pitch_rate_dps
    yaw     = stick_yaw (deg/s) -> Twist.angular.z (wheel speed difference)

cmd_vel is forced to 0 while disarmed. The UI's hardcoded ESP IP is rewritten
at serve time to whatever host served the page, so the browser dials this
bridge instead of the real robot.

Run with: /home/chenla/.venvs/balancing-rl/bin/python ui_bridge.py
Options:  --http-port 8080 --ws-port 81 --gz-port 5555 --ui-dir <path>
Tuning:   BAL_KP (m/s per deg), BAL_KD (m/s per deg/s), BAL_VLIM (m/s).
"""

import argparse
import json
import math
import mimetypes
import os
import signal
import time

import tornado.httpserver
import tornado.ioloop
import tornado.iostream
import tornado.tcpserver
import tornado.web
import tornado.websocket

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_UI_DIR = os.path.normpath(os.path.join(HERE, "..", "..", "UI"))

# Balance PID defaults (override with BAL_KP / BAL_KD / BAL_VLIM).
# 0.6 / 0.05 / 0.8 with BAL_KV=0.3 is the best-tested combo on the TeeterBot:
# survives stand -> back-and-forth and yaw reversals (3/3 trials). kp 0.5
# (and the lower clamps) fell 2/3 times after a 1.5 s stand: at a reversal the
# pitch rate spikes and the clamped wheel command had no recovery authority.
KP = float(os.environ.get("BAL_KP", "0.6"))         # m/s per deg of error
KD = float(os.environ.get("BAL_KD", "0.05"))        # m/s per deg/s of rate
V_LIMIT = float(os.environ.get("BAL_VLIM", "0.8"))  # m/s
BAL_DEBUG = os.environ.get("BAL_DEBUG", "") == "1"  # log the loop internals
BAL_TRACE = os.environ.get("BAL_TRACE", "")  # CSV path: per-tick internal trace (50 Hz)
# Wheel speed difference from the yaw stick. 0.8 rad/s (~46 deg/s) is inside
# the range the A/B runs kept upright; 2.0 rad/s made one wheel run backward
# and the robot tipped whenever the user held full yaw.
YAW_LIMIT = float(os.environ.get("BAL_YAWRATE", "0.8"))  # rad/s
# At high forward speed the same wheel difference is far more destabilising
# (full forward + full yaw tipped the robot in 2.9 s), so fade yaw authority
# out as the speed target rises. 0.85 = only 15% yaw left at full stick.
YAW_SPEED_FALLOFF = float(os.environ.get("BAL_YAW_FALLOFF", "0.85"))

MAX_STICK_PITCH = 15.0   # deg - matches the UI's maxAngle cap
# Full stick must stay well below V_LIMIT: at 0.8 m/s the wheel servo has no
# headroom left to accelerate and lean the body back, so the robot tips
# forward at the speed cap (the "faster and faster then collapse" bug).
# 0.45 m/s full stick survived 8/8 random-stick fuzz episodes on the PID bridge.
MAX_SPEED = float(os.environ.get("BAL_VMAX", "0.45"))    # m/s at full stick
LEAN_KV = float(os.environ.get("BAL_LEANKV", "4.0"))     # deg of lean per m/s of speed error
# 8 deg of lean was too much for the NN balance loop to recover from;
# 5 deg keeps a strong push without tipping.
MAX_LEAN = float(os.environ.get("BAL_MAXLEAN", "5.0"))   # deg - lean setpoint clamp
# Direct speed term on the wheel command: linear += KV*(v_des - xdot).
# The lean-setpoint loop cannot brake this plant - the balance loop keeps the
# wheels ahead of the body, so the speed error never turns into deceleration.
KV_SPEED = float(os.environ.get("BAL_KV", "0.3"))        # m/s per m/s of speed error
# Feedforward of the speed target on the wheel command: linear += FF*v_eff.
# At FF=1 the wheels are commanded to the target speed directly, so the
# steady-state speed equals the stick target without the lean loop's static
# offset (the lean loop cannot hold a speed without also holding a lean).
FF_SPEED = float(os.environ.get("BAL_FF", "0"))          # m/s per m/s of target
# Speed-target slew limit (m/s^2): ramp the driving request instead of
# stepping it, so a stick change becomes a gentle acceleration.
SLEW = float(os.environ.get("BAL_SLEW", "0"))            # 0 = off
# Low-pass alpha on the speed error that feeds the lean loop (1 = off).
# The lean loop is the slow, oscillating part of the speed control; filtering
# its input keeps it from chasing the wheel-speed ripple.
LEAN_LP = float(os.environ.get("BAL_LEAN_LP", "1.0"))
# Low-pass alpha on the pitch rate used by the gain policy and the kd term
# (1 = off). The IMU rate is noisy at 50 Hz; raw rate * kd saturated the wheel
# command 40% of the time and put 70-80% of the wheel-speed power in a 3-10 Hz
# rock. 0.15 (tau ~ 130 ms) removed that rock entirely with 0/8 fuzz falls.
RATE_LP = float(os.environ.get("BAL_RATE_LP", "0.15"))
# Scale on the controller gains after the safety clamp (1 = as trained).
# 0.6 keeps the pendulum stable (0.5 and below fell during forward dither)
# while cutting the pitch rock; with RATE_LP 0.15 the A/B peak dropped from
# 3.2-6.9 deg (v3 defaults) to 1.9 deg.
GAIN_SCALE = float(os.environ.get("BAL_GAIN_SCALE", "0.6"))
MAX_STICK_YAW = 200.0    # deg/s - matches the UI's yawRate cap
# Stick low-pass (50 Hz alpha): softens a slam from full forward to full back.
STICK_SMOOTH = float(os.environ.get("BAL_SMOOTH", "0.35"))
# Tilt guard: when |pitch| rises above GUARD_START the stick's driving request
# and yaw are faded out; above GUARD_END the controller only balances. This
# makes the robot recover instead of chasing a lean target while tipping.
GUARD_START = float(os.environ.get("BAL_GUARD_START", "4.0"))  # deg
GUARD_END = float(os.environ.get("BAL_GUARD_END", "10.0"))    # deg
PID_INTERVAL_MS = 20     # 50 Hz
TELEMETRY_INTERVAL_MS = 100  # 10 Hz, same as the firmware's TELEMETRY_INTERVAL
DEFAULT_ESP_IP = "192.168.100.27"  # hardcoded in UI/index.html and UI/js/state.js

# Neural gain policy (the distilled PPO student exported from ppm-rl-pid).
# This is the policy trained on the calibrated bridge replica
# (sim/bridge_env.py), not the old cart-pole net (distill_gainnet_2in.pt)
# which does not transfer. The net outputs ABSOLUTE gains in the bridge's
# units (kp m/s per deg, ki m/s per deg*s, kd m/s per deg/s), so no scale
# conversion is applied: trained and deployed gains are the same numbers.
NN_MODEL_PATH = os.environ.get(
    "BAL_NN_MODEL",
    os.path.normpath(os.path.join(HERE, "..", "models", "distill_gainnet_bridge_v3.pt")))
# Hard safety clamp on whatever the net asks for.
# The hand-tuned baseline runs ki=0; the RL integral was not validated on the
# real speed loop (a 0.06 integral winds up and tips the robot), so keep it tiny.
# With this clamp the v3 net survived 2 of 3 Gazebo A/B runs (one fall at the
# start of hold_fwd_bwd); v2 fell 2 of 6 phases, PID fell on stress in 2 of 2.
NN_GAIN_LIMITS = ((0.2, 1.0), (0.0, 0.008), (0.0, 0.12))


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def wrap_deg(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


class GainPolicy:
    """The distilled 2-16-16-3 policy (torch) mapping pitch/rate to PID gains.

    The output is absolute gains in this bridge's units. `scale` is accepted
    for old checkpoints but unused.
    """

    def __init__(self, path: str, scale: float = 1.0):
        import torch

        self.torch = torch
        ckpt = torch.load(path, map_location="cpu", weights_only=False)
        hidden = int(ckpt["hidden"])
        in_dim = int(ckpt.get("in_dim", 2))
        self.net = torch.nn.Sequential(
            torch.nn.Linear(in_dim, hidden), torch.nn.ReLU(),
            torch.nn.Linear(hidden, hidden), torch.nn.ReLU(),
            torch.nn.Linear(hidden, 3),
        )
        self.net.load_state_dict(
            {k.removeprefix("net."): v for k, v in ckpt["state_dict"].items()})
        self.net.eval()
        self.x_mu, self.x_sd = ckpt["x_mu"], ckpt["x_sd"]
        self.y_mu, self.y_sd = ckpt["y_mu"], ckpt["y_sd"]

    def gains(self, pitch_deg: float, rate_dps: float) -> tuple[float, float, float]:
        """(kp, ki, kd) in the network's raw gain units."""
        x = (pitch_deg * math.pi / 180.0, rate_dps * math.pi / 180.0)
        xn = [(v - mu) / sd for v, mu, sd in zip(x, self.x_mu, self.x_sd)]
        with self.torch.no_grad():
            y = self.net(self.torch.tensor([xn], dtype=self.torch.float32)).numpy()[0]
        gains = y * self.y_sd + self.y_mu
        return tuple(
            float(min(hi, max(lo, g))) for g, (lo, hi) in zip(gains, NN_GAIN_LIMITS))


class BridgeState:
    """Latest robot + stick state shared by the TCP, WS and PID loop.

    Everything runs on the tornado IOLoop thread, so no locks are needed.
    """

    def __init__(self) -> None:
        self.pitch = 0.0      # deg, from the Gazebo IMU
        self.rate = 0.0       # deg/s
        self.x = 0.0          # m
        self.xdot = 0.0       # m/s
        self.sim_t = 0.0      # s, sim time of the latest gz pose sample
        self._trace = None
        if BAL_TRACE:
            self._trace = open(BAL_TRACE, "w", newline="", buffering=1)
            self._trace.write("t,pitch,rate,xdot,x,v_des,lean,err,v_pre,v_cmd,armed,yaw_deg\n")
        self.policy = None   # GainPolicy when the NN controller is enabled
        self.integral = 0.0  # deg*s, PID integral
        self.setpoint = 0.0   # deg, stick pitch (raw UI value)
        self.yaw_cmd = 0.0    # deg/s, stick yaw (raw UI value)
        self.pitch_sp = 0.0   # deg, smoothed stick pitch actually used
        self.yaw_sp = 0.0     # deg/s, smoothed yaw actually used
        self._lean_err = 0.0  # filtered (v_eff - xdot) feeding the lean loop
        self._v_eff = 0.0     # slew-limited driving request
        self._rate_f = 0.0    # filtered pitch rate used by the PID
        self.roll_cmd = 0.0
        self.throttle = 0.0
        self.armed = False
        self._ready = False   # arm handshake: wait for an upright post-reset robot
        self._upright_ticks = 0
        self.yaw_angle = 0.0  # integrated from the commanded yaw rate (display)
        self.cmd_linear = 0.0
        self.cmd_angular = 0.0
        self.pid_pitch = 0.0
        self.pid_yaw = 0.0
        self.motor_left = 0.0
        self.motor_right = 0.0
        self.loop_rate = 0.0
        self.cpu_load = 0.0
        self.gz_stream = None
        self._tick_times = []
        self._last_tick = None

    # ------------------------------------------------------------ inputs
    def feed_gz(self, msg: dict) -> None:
        """One line from gz_io.py: {"pitch","rate","x","xdot"}."""
        try:
            self.pitch = float(msg.get("pitch", self.pitch))
            self.rate = float(msg.get("rate", self.rate))
            self.x = float(msg.get("x", self.x))
            self.xdot = float(msg.get("xdot", self.xdot))
            self.sim_t = float(msg.get("t", self.sim_t))
        except (TypeError, ValueError):
            pass

    def set_armed(self, armed: bool) -> None:
        was_armed = self.armed
        self.armed = bool(armed)
        if not self.armed:
            self._ready = False
            self._upright_ticks = 0
            self.integral = 0.0  # do not wind up on a fallen/disarmed robot
        elif not was_armed:
            # Arming sends a world reset; keep the motors off until the robot
            # reports upright for a few ticks, or the first commands hit a
            # robot that is still mid-teleport with a huge pitch error.
            self._ready = False
            self._upright_ticks = 0
            self.integral = 0.0

    def _send_reset(self) -> None:
        """Ask gz_io to reset the Gazebo world (robot back to the origin, upright)."""
        print(f"[bridge] sending world reset (stream={self.gz_stream is not None})", flush=True)
        # the world reset zeroes the real velocities - drop our stale estimate too
        self.x = 0.0
        self.xdot = 0.0
        self.integral = 0.0
        self.pitch_sp = 0.0
        self.yaw_sp = 0.0
        if self.gz_stream is not None:
            try:
                self.gz_stream.write(json.dumps({"reset": True}).encode() + b"\n")
            except tornado.iostream.StreamClosedError:
                self.gz_stream = None

    def handle_ui(self, data: dict) -> list:
        """Apply one UI frame; returns reply frames (console / state)."""
        replies = []
        try:
            if "pitch" in data:
                self.setpoint = clamp(float(data["pitch"]), -MAX_STICK_PITCH, MAX_STICK_PITCH)
            if "roll" in data:
                self.roll_cmd = clamp(float(data["roll"]), -MAX_STICK_PITCH, MAX_STICK_PITCH)
            if "yaw" in data:
                self.yaw_cmd = clamp(float(data["yaw"]), -MAX_STICK_YAW, MAX_STICK_YAW)
            if "throttle" in data:
                self.throttle = clamp(float(data["throttle"]), 0.0, 100.0)
        except (TypeError, ValueError):
            pass
        if "arm" in data:
            arm = data["arm"]
            new_armed = arm is True or arm in (1, "true", "1")
            if new_armed and not self.armed:
                self._send_reset()  # arm = start from the initial state (middle, upright)
            self.set_armed(new_armed)
        if "reboot" in data:
            self.set_armed(False)
            replies.append({"console": "[INFO] Gazebo bridge: reboot -> disarmed (no restart)"})
        if "cli" in data:
            replies.extend(self.run_cli(str(data["cli"])))
        if "load" in data:
            replies.append(self.state())
        if "pid_tune" in data:
            replies.append({"console": "[PID] Gazebo bridge gains are fixed (BAL_KP/BAL_KD) - not changed"})
        return replies

    def run_cli(self, line: str) -> list:
        """Tiny console: a short frame per command, firmware-style."""
        parts = line.strip().split()
        cmd = parts[0].lower() if parts else ""
        try:
            if cmd in ("help", "?"):
                return [{"console": "gz-bridge CLI: help status arm disarm zero pitch <deg> yaw <deg/s>"}]
            if cmd == "status":
                return [{"console": f"pitch={self.pitch:+.1f}deg sp={self.setpoint:+.1f}deg "
                                    f"speed={self.xdot:+.2f}m/s armed={self.armed} "
                                    f"cmd={self.cmd_linear:+.2f}m/s "
                                    f"yaw={math.degrees(self.cmd_angular):+.0f}deg/s"}]
            if cmd == "arm":
                self.set_armed(True)
                return [{"console": "[INFO] ARMED via CLI"}]
            if cmd == "disarm":
                self.set_armed(False)
                return [{"console": "[INFO] DISARMED via CLI"}]
            if cmd == "zero":
                self.setpoint = 0.0
                self.yaw_cmd = 0.0
                return [{"console": "[INFO] stick setpoints zeroed"}]
            if cmd == "pitch" and len(parts) > 1:
                self.setpoint = clamp(float(parts[1]), -MAX_STICK_PITCH, MAX_STICK_PITCH)
                return [{"console": f"[INFO] pitch setpoint {self.setpoint:+.1f}deg"}]
            if cmd == "yaw" and len(parts) > 1:
                self.yaw_cmd = clamp(float(parts[1]), -MAX_STICK_YAW, MAX_STICK_YAW)
                return [{"console": f"[INFO] yaw setpoint {self.yaw_cmd:+.0f}deg/s"}]
        except ValueError:
            return [{"console": f"gz-bridge: bad value in '{line.strip()}'"}]
        return [{"console": f"gz-bridge: unknown command '{line.strip()}' (try help)"}]

    # ----------------------------------------------------------- 50 Hz PID
    def pid_step(self) -> None:
        now = time.monotonic()
        dt = (now - self._last_tick) if self._last_tick else PID_INTERVAL_MS / 1000.0
        self._last_tick = now
        tic = time.perf_counter()
        self._rate_f += RATE_LP * (self.rate - self._rate_f)
        rate = self._rate_f

        # Outer velocity loop (Segway-style): the stick is a SPEED target; the
        # balance loop only sees a small lean setpoint. Without this the robot
        # keeps accelerating to hold a lean and eventually falls over.
        if not self.armed or not self._ready:
            self.pitch_sp = 0.0
            self.yaw_sp = 0.0
            self._v_eff = 0.0
            self._lean_err = 0.0
            self._rate_f = 0.0
            rate = 0.0
            if self.armed:
                self._upright_ticks = (self._upright_ticks + 1
                                       if abs(self.pitch) < 5.0 else 0)
                if self._upright_ticks >= 10:  # 0.2 s upright, past any reset glitch
                    self._ready = True
        if not self.armed or not self._ready:
            self.pitch_sp = 0.0
            self.yaw_sp = 0.0
        else:
            self.pitch_sp += STICK_SMOOTH * (self.setpoint - self.pitch_sp)
            self.yaw_sp += STICK_SMOOTH * (self.yaw_cmd - self.yaw_sp)
        # Fade the driving request out as the robot tilts (1 = normal, 0 = balance only).
        guard = clamp((GUARD_END - abs(self.pitch)) / (GUARD_END - GUARD_START), 0.0, 1.0)
        v_des = (self.pitch_sp / MAX_STICK_PITCH) * MAX_SPEED
        v_raw = v_des * guard
        if SLEW > 0.0:
            self._v_eff += clamp(v_raw - self._v_eff, -SLEW * dt, SLEW * dt)
        else:
            self._v_eff = v_raw
        v_eff = self._v_eff
        self._lean_err += LEAN_LP * ((v_eff - self.xdot) - self._lean_err)
        lean_sp = clamp(LEAN_KV * self._lean_err, -MAX_LEAN, MAX_LEAN)
        # Same effective sign as the firmware: pidOutput = -(setpoint - pitch)
        error = self.pitch - lean_sp
        if self.policy is not None:
            kp, ki, kd = self.policy.gains(self.pitch, rate)
        else:
            kp, ki, kd = KP, 0.0, KD
        kp *= GAIN_SCALE
        ki *= GAIN_SCALE
        kd *= GAIN_SCALE
        if self.armed and self._ready:
            self.integral = clamp(self.integral + error * dt, -50.0, 50.0)
        else:
            self.integral = 0.0
        linear = kp * error + ki * self.integral + kd * rate
        linear += KV_SPEED * (v_eff - self.xdot)  # direct speed control (brakes)
        linear += FF_SPEED * v_eff                # speed feedforward
        yaw_scale = guard * (1.0 - YAW_SPEED_FALLOFF * min(1.0, abs(v_des) / MAX_SPEED))
        angular = math.radians(self.yaw_sp) * yaw_scale
        if BAL_DEBUG:
            print(f"[pid] t={now % 1000:7.3f} pitch={self.pitch:+6.2f} rate={self.rate:+7.2f} "
                  f"xdot={self.xdot:+6.3f} lean={lean_sp:+5.2f} err={error:+6.2f} "
                  f"kp={kp:5.3f} kd={kd:5.3f} v={linear:+6.3f}", flush=True)
        v_pre = linear
        if not self.armed or not self._ready:
            linear = 0.0
            angular = 0.0
        linear = clamp(linear, -V_LIMIT, V_LIMIT)
        angular = clamp(angular, -YAW_LIMIT, YAW_LIMIT)
        if self._trace is not None:
            self._trace.write(
                f"{self.sim_t:.4f},{self.pitch:.3f},{self.rate:.2f},{self.xdot:.4f},"
                f"{self.x:.4f},{v_des:.4f},{lean_sp:.3f},{error:.3f},{v_pre:.3f},"
                f"{linear:.3f},{int(self.armed)},{self.yaw_cmd:.1f}\n")
        self.cmd_linear = linear
        self.cmd_angular = angular
        self.pid_pitch = linear
        self.pid_yaw = math.degrees(angular)
        # Differential wheel speeds -> the UI's [L,R] motor telemetry.
        self.motor_left = clamp(255.0 * (linear / V_LIMIT - angular / YAW_LIMIT), -255.0, 255.0)
        self.motor_right = clamp(255.0 * (linear / V_LIMIT + angular / YAW_LIMIT), -255.0, 255.0)
        self.yaw_angle = wrap_deg(self.yaw_angle + math.degrees(angular) * dt)

        # Loop-rate and CPU-load KPIs from the real tick timing.
        self._tick_times.append(now)
        while self._tick_times and now - self._tick_times[0] > 1.0:
            self._tick_times.pop(0)
        self.loop_rate = float(len(self._tick_times))
        spent = (time.perf_counter() - tic) / (PID_INTERVAL_MS / 1000.0) * 100.0
        self.cpu_load = 0.9 * self.cpu_load + 0.1 * spent

        if self.gz_stream is not None:
            line = json.dumps({"cmd_vel": round(linear, 3),
                               "yaw_rate": round(angular, 3)}) + "\n"
            try:
                self.gz_stream.write(line.encode())
            except tornado.iostream.StreamClosedError:
                self.gz_stream = None  # gz_io went away; handler already cleaned up

    # ------------------------------------------------------------ outputs
    def telemetry(self) -> dict:
        """The frame the UI renders - same keys as the firmware's broadcast."""
        return {
            "pitch": round(self.pitch, 2),
            "roll": 0.0,
            "yaw": round(self.yaw_angle, 1),
            "motor_left": round(self.motor_left, 1),
            "motor_right": round(self.motor_right, 1),
            "pid_pitch": round(self.pid_pitch, 3),
            "pid_yaw": round(self.pid_yaw, 1),
            "armed": self.armed and self._ready,
            "throttle": round(self.throttle, 1),
            "battery": 12.0,          # no pack in Gazebo - a healthy level
            "loop_rate": round(self.loop_rate, 1),
            "filter_time": 120,      # no MCU filter/heap here: plausible
            "avg_filter_time": 110,  # stand-ins keep the UI fields populated
            "heap_free": 200000,
            "heap_min": 180000,
            "cpu_load": round(self.cpu_load, 1),
            "filter": "Complementary",
        }

    def state(self) -> dict:
        """The firmware's buildStateJson() shape (autofills the UI inputs)."""
        return {
            "pitch_p": KP, "pitch_i": 0.0, "pitch_d": KD,
            "roll_p": 0.0, "roll_i": 0.0, "roll_d": 0.0,
            "yaw_p": 1.0, "yaw_i": 0.0, "yaw_d": 0.0,
            "trim_pitch": 0.0, "trim_roll": 0.0,
        }


STATE = BridgeState()
WS_CLIENTS = set()


def broadcast_telemetry() -> None:
    if not WS_CLIENTS:
        return
    frame = json.dumps(STATE.telemetry())
    for client in list(WS_CLIENTS):
        try:
            client.write_message(frame)
        except tornado.websocket.WebSocketClosedError:
            WS_CLIENTS.discard(client)


class FirmwareWsHandler(tornado.websocket.WebSocketHandler):
    """The firmware's WebSocket protocol (:81) - same frames the UI already speaks."""

    def check_origin(self, origin):
        return True  # UI is served from :8080, the firmware never checked origins

    def open(self):
        WS_CLIENTS.add(self)
        self.write_message(json.dumps(STATE.state()))  # like broadcastState()

    def on_close(self):
        WS_CLIENTS.discard(self)

    def on_message(self, message):
        try:
            data = json.loads(message)
        except ValueError:
            return
        if not isinstance(data, dict):
            return
        was_armed = STATE.armed
        replies = STATE.handle_ui(data)
        if STATE.armed != was_armed:
            replies.append({"console": "[INFO] ARMED via WebSocket" if STATE.armed
                            else "[INFO] DISARMED via WebSocket"})
        for reply in replies:
            self.write_message(json.dumps(reply))


class GzIoServer(tornado.tcpserver.TCPServer):
    """Accepts gz_io.py's TCP JSON stream on 127.0.0.1:5555."""

    async def handle_stream(self, stream, address):
        print(f"[gz] gz_io connected from {address}", flush=True)
        STATE.gz_stream = stream
        try:
            while True:
                line = await stream.read_until(b"\n")
                try:
                    msg = json.loads(line.decode("utf-8", "replace"))
                except ValueError:
                    continue
                if isinstance(msg, dict):
                    STATE.feed_gz(msg)
        except tornado.iostream.StreamClosedError:
            pass
        finally:
            if STATE.gz_stream is stream:
                STATE.gz_stream = None
            print("[gz] gz_io disconnected", flush=True)


class UiFileHandler(tornado.web.RequestHandler):
    """Serves UI/ as-is, except the hardcoded ESP IP (and WS port) are rewritten."""

    def initialize(self, ui_dir, ws_port):
        self.ui_dir = os.path.realpath(ui_dir)
        self.ws_port = ws_port

    def get(self, path):
        rel = path or "index.html"
        full = os.path.realpath(os.path.join(self.ui_dir, rel))
        if full != self.ui_dir and not full.startswith(self.ui_dir + os.sep):
            raise tornado.web.HTTPError(404)  # path traversal
        if os.path.isdir(full):
            full = os.path.join(full, "index.html")
        if not os.path.isfile(full):
            raise tornado.web.HTTPError(404)
        mime = mimetypes.guess_type(full)[0] or "application/octet-stream"
        with open(full, "rb") as f:
            body = f.read()
        if mime.startswith("text/") or mime in ("application/javascript",
                                               "application/json", "image/svg+xml"):
            text = body.decode("utf-8", "replace")
            # The UI dials the IP it was built with; point it at the host that
            # served this page so the browser connects to THIS bridge.
            host = self.request.host_name or "127.0.0.1"
            body = text.replace(DEFAULT_ESP_IP, host)
            # binding :81 needs root - follow the actual --ws-port
            if self.ws_port != 81:
                body = body.replace(":81", f":{self.ws_port}")
            body = body.encode("utf-8")
        self.set_header("Content-Type", mime)
        self.set_header("Cache-Control", "no-cache")  # mirrors the firmware
        self.write(body)


def main() -> None:
    parser = argparse.ArgumentParser(description="Firmware Web UI <-> Gazebo bridge")
    parser.add_argument("--http-port", type=int, default=8080)
    parser.add_argument("--ws-port", type=int, default=81)
    parser.add_argument("--gz-port", type=int, default=5555)
    parser.add_argument("--ui-dir", default=DEFAULT_UI_DIR)
    parser.add_argument("--controller", choices=["pid", "nn"],
                        default=os.environ.get("BAL_CONTROLLER", "pid"),
                        help="pid = hand-set gains, nn = distilled RL policy")
    parser.add_argument("--nn-model", default=NN_MODEL_PATH)
    parser.add_argument("--nn-scale", type=float, default=1.0,
                        help="unused (kept for old command lines)")
    args = parser.parse_args()

    if args.controller == "nn":
        try:
            STATE.policy = GainPolicy(args.nn_model, args.nn_scale)
            print(f"[bridge] controller: NN ({args.nn_model}, scale {args.nn_scale})", flush=True)
        except Exception as exc:  # torch/model missing -> keep PID
            print(f"[bridge] NN load failed ({exc}) - falling back to PID", flush=True)
    else:
        print("[bridge] controller: PID", flush=True)

    io_loop = tornado.ioloop.IOLoop.current()
    http_app = tornado.web.Application(
        [(r"/(.*)", UiFileHandler, {"ui_dir": args.ui_dir, "ws_port": args.ws_port})])
    ws_app = tornado.web.Application([(r"/", FirmwareWsHandler)])
    http_app.listen(args.http_port)
    ws_app.listen(args.ws_port)
    GzIoServer().listen(args.gz_port, address="127.0.0.1")

    tornado.ioloop.PeriodicCallback(STATE.pid_step, PID_INTERVAL_MS).start()
    tornado.ioloop.PeriodicCallback(broadcast_telemetry, TELEMETRY_INTERVAL_MS).start()

    def stop(*_):
        io_loop.add_callback(io_loop.stop)

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    print(f"[bridge] UI http://0.0.0.0:{args.http_port}/  ws://0.0.0.0:{args.ws_port}  "
          f"gz_io tcp 127.0.0.1:{args.gz_port}  kp={KP} kd={KD} vlim={V_LIMIT}", flush=True)
    io_loop.start()


if __name__ == "__main__":
    main()
