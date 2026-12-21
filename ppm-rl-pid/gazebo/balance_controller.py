#!/usr/bin/env python3
"""PID bridge for the Gazebo balancing robot.

Subscribes to the Gazebo IMU, publishes wheel velocity commands on /cmd_vel
(DiffDrive). Runs inside the Gazebo container where the gz python bindings
live (python3.10).

Usage: python3 balance_controller.py [kp ki kd [seconds]]
"""

import math
import os
import sys
import time

from gz.msgs10.imu_pb2 import IMU
from gz.msgs10.twist_pb2 import Twist
from gz.transport13 import Node

KP = float(sys.argv[1]) if len(sys.argv) > 1 else 3.0
KI = float(sys.argv[2]) if len(sys.argv) > 2 else 0.1
KD = float(sys.argv[3]) if len(sys.argv) > 3 else 0.25
SECONDS = float(sys.argv[4]) if len(sys.argv) > 4 else None
V_LIMIT = float(os.environ.get("BAL_VLIM", "0.8"))


def pitch_from_quat(q) -> float:
    """Pitch (rad) about the y axis from a quaternion."""
    s = 2.0 * (q.w * q.y - q.z * q.x)
    return math.asin(max(-1.0, min(1.0, s)))


class BalanceBridge:
    def __init__(self) -> None:
        self.node = Node()
        self.pub = self.node.advertise("cmd_vel", Twist)
        self.integral = 0.0
        self.pitch = 0.0
        self.rate = 0.0
        ok = self.node.subscribe(IMU, "imu", self.on_imu)
        print(f"subscribed to /imu: {ok}", flush=True)

    def on_imu(self, msg) -> None:
        self.pitch = pitch_from_quat(msg.orientation)
        self.rate = msg.angular_velocity.y

    def run(self, hz: float = 50.0) -> None:
        dt = 1.0 / hz
        t0 = time.time()
        last_print = -1.0
        max_pitch = 0.0
        while SECONDS is None or time.time() - t0 < SECONDS:
            tic = time.time()
            max_pitch = max(max_pitch, abs(math.degrees(self.pitch)))
            self.integral = max(-1.0, min(1.0, self.integral + self.pitch * dt))
            cmd = KP * self.pitch + KI * self.integral + KD * self.rate
            cmd = max(-V_LIMIT, min(V_LIMIT, cmd))
            twist = Twist()
            twist.linear.x = cmd
            self.pub.publish(twist)
            el = time.time() - t0
            if el - last_print >= 0.5:
                last_print = el
                print(f"t={el:5.1f}s pitch={math.degrees(self.pitch):+7.2f} deg "
                      f"rate={math.degrees(self.rate):+7.1f} deg/s cmd={cmd:+.3f}",
                      flush=True)
            rest = dt - (time.time() - tic)
            if rest > 0:
                time.sleep(rest)
        print(f"RESULT max_pitch={max_pitch:.1f} survived={max_pitch < 20.0}", flush=True)


if __name__ == "__main__":
    BalanceBridge().run()
