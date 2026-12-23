#!/usr/bin/env python3
"""Gazebo transport <-> TCP JSON bridge for the balancing robot.

Runs INSIDE the Gazebo container (python3.10 with the gz python bindings).
It subscribes to the robot's "imu" topic and the world pose info, streams
compact JSON lines over TCP to 127.0.0.1:5555 (the host-side ui_bridge.py),
and publishes Twist commands on "cmd_vel" for every command line it
receives back.

Wire protocol - one JSON object per line:
  out: {"pitch": deg, "rate": deg/s, "x": m, "xdot": m/s}
  in : {"cmd_vel": m/s}                 -> Twist.linear.x
       {"cmd_vel": m/s, "yaw_rate": rad/s} -> also Twist.angular.z

Usage: python3 gz_io.py [host] [port]

Pure stdlib + gz bindings only.
"""

import json
import math
import socket
import subprocess
import sys
import threading
import time

from gz.msgs10.imu_pb2 import IMU
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist
from gz.transport13 import Node

HOST = sys.argv[1] if len(sys.argv) > 1 else "127.0.0.1"
PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 5555
SEND_HZ = 50.0
MODEL_NAME = "teeterbot"
# /odom publishes an empty twist and a wheel-integrated pose (it showed x=25 m
# while the robot stood at the origin), so speed comes from differentiating
# the TRUE model pose - without it the bridge's speed loop never brakes or
# caps speed (xdot was always 0).
XDOT_ALPHA = 0.3  # low-pass on the differentiated speed


def pitch_from_quat(q) -> float:
    """Pitch (rad) about the y axis from a quaternion (same as balance_controller)."""
    s = 2.0 * (q.w * q.y - q.z * q.x)
    return math.asin(max(-1.0, min(1.0, s)))


def yaw_from_quat(q) -> float:
    """Yaw (rad) about the z axis from a quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class GzIo:
    def __init__(self) -> None:
        self.node = Node()
        self.pub = self.node.advertise("cmd_vel", Twist)
        # gz callbacks run on gz's own thread; the sender thread reads these.
        self._lock = threading.Lock()
        self._sock = None
        self._pitch = 0.0  # deg
        self._rate = 0.0  # deg/s
        self._x = 0.0  # m (world x, display only)
        self._xdot = 0.0  # m/s, BODY-forward speed
        self._t = 0.0  # s, sim time of the last pose sample
        self._prev_x = None
        self._prev_y = None
        self._prev_t = None
        self.running = True

    # -------------------------------------------------------- gz callbacks
    def on_imu(self, msg) -> None:
        with self._lock:
            self._pitch = math.degrees(pitch_from_quat(msg.orientation))
            self._rate = math.degrees(msg.angular_velocity.y)

    def on_pose(self, msg) -> None:
        for pose in msg.pose:
            if pose.name != MODEL_NAME:
                continue
            x, y = pose.position.x, pose.position.y
            if abs(x) > 50.0 or abs(y) > 50.0:  # a stale/parallel world stream
                continue  # interleaves on this topic - the robot stays near 0
            # The old estimate differentiated WORLD x, so when the robot yawed
            # while moving, the speed reading swung with the heading and the
            # bridge chased fake speed errors (the yaw-stick fall). Rotate the
            # world displacement into the body frame with the pose yaw.
            yaw = yaw_from_quat(pose.orientation)
            now = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
            with self._lock:
                self._x = x
                self._t = now
                if self._prev_x is not None and now > self._prev_t:
                    dx, dy = x - self._prev_x, y - self._prev_y
                    raw = (dx * math.cos(yaw) + dy * math.sin(yaw)) / (now - self._prev_t)
                    self._xdot += XDOT_ALPHA * (raw - self._xdot)
                self._prev_x, self._prev_y = x, y
                self._prev_t = now

    # ------------------------------------------------------------- tcp io
    def _reset_world(self) -> None:
        """Put the robot back at the origin, upright, and brake the wheels.

        reset {all: true} leaves DiffDrive undrivable afterwards and
        reset {model_only: true} does not restore the pose, so we set the
        model pose directly instead.
        """
        # The service call sometimes returns before the pose is applied (the
        # trace showed a fallen robot still reporting -86 deg after a "reset"),
        # so retry a few times and check the IMU between attempts.
        for attempt in range(3):
            try:
                res = subprocess.run(
                    ["gz", "service", "-s", "/world/balance/set_pose",
                     "--reqtype", "gz.msgs.Pose",
                     "--reptype", "gz.msgs.Boolean",
                     "--timeout", "500",
                     "--req", 'name: "teeterbot", position: {z: 0.01}, orientation: {w: 1.0}'],
                    capture_output=True, timeout=5,
                )
            except (OSError, subprocess.TimeoutExpired) as exc:
                print(f"[gz_io] robot reset failed: {exc}", flush=True)
                return
            self.pub.publish(Twist())  # brake the wheels right after the teleport
            with self._lock:  # the teleport is not real motion - drop the speed estimate
                self._prev_x = None
                self._prev_y = None
                self._x = 0.0
                self._xdot = 0.0
                pitch = self._pitch
            print(f"[gz_io] robot reset attempt {attempt + 1} rc={res.returncode} "
                  f"out={res.stdout.strip()!r} err={res.stderr.strip()!r} "
                  f"pitch={pitch:+.1f}", flush=True)
            if abs(pitch) < 20.0:
                return
            time.sleep(0.1)

    def _publish_command(self, line: bytes) -> None:
        line = line.strip()
        if not line:
            return
        try:
            msg = json.loads(line)
        except ValueError:
            return
        if not isinstance(msg, dict):
            return
        if msg.get("reset"):
            self._reset_world()
            return
        if "cmd_vel" not in msg:
            return
        twist = Twist()
        twist.linear.x = float(msg["cmd_vel"])
        # Optional differential term: angular.z is the wheel-speed difference
        # that DiffDrive turns into a yaw rate.
        if "yaw_rate" in msg:
            twist.angular.z = float(msg["yaw_rate"])
        self.pub.publish(twist)

    def _read_loop(self, sock) -> None:
        buf = b""
        while self.running:
            try:
                data = sock.recv(4096)
            except TimeoutError:
                continue  # idle is normal; the timeout lets us see closes
            if not data:
                return
            buf += data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self._publish_command(line)

    def _connect_loop(self) -> None:
        while self.running:
            try:
                sock = socket.create_connection((HOST, PORT), timeout=2.0)
            except OSError:
                time.sleep(0.5)
                continue
            sock.settimeout(1.0)
            with self._lock:
                self._sock = sock
            print(f"[gz_io] connected to {HOST}:{PORT}", flush=True)
            try:
                self._read_loop(sock)
            except OSError:
                pass
            finally:
                with self._lock:
                    if self._sock is sock:
                        self._sock = None
                try:
                    sock.close()
                except OSError:
                    pass
                print("[gz_io] bridge disconnected - retrying", flush=True)
                time.sleep(0.5)

    def _send_loop(self) -> None:
        period = 1.0 / SEND_HZ
        while self.running:
            tic = time.time()
            with self._lock:
                sock = self._sock
                if sock is not None:
                    payload = json.dumps({
                        "pitch": round(self._pitch, 3),
                        "rate": round(self._rate, 2),
                        "x": round(self._x, 4),
                        "xdot": round(self._xdot, 4),
                        "t": round(self._t, 4),
                    }) + "\n"
            if sock is not None:
                try:
                    sock.sendall(payload.encode())
                except OSError:
                    with self._lock:
                        if self._sock is sock:
                            self._sock = None
                    try:
                        sock.close()
                    except OSError:
                        pass
            rest = period - (time.time() - tic)
            if rest > 0:
                time.sleep(rest)

    def run(self) -> None:
        ok_imu = self.node.subscribe(IMU, "imu", self.on_imu)
        ok_pose = self.node.subscribe(Pose_V, "/world/balance/pose/info", self.on_pose)
        print(f"[gz_io] subscribed imu={ok_imu} pose={ok_pose}", flush=True)
        threading.Thread(target=self._connect_loop, daemon=True).start()
        self._send_loop()


if __name__ == "__main__":
    GzIo().run()
