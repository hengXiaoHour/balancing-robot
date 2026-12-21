#!/usr/bin/env python3
"""Give the Gazebo balancing robot a short forward kick (for demo footage)."""

import sys
import time

from gz.msgs10.twist_pb2 import Twist
from gz.transport13 import Node

FORCE = float(sys.argv[1]) if len(sys.argv) > 1 else 1.5
SECONDS = float(sys.argv[2]) if len(sys.argv) > 2 else 0.5

node = Node()
pub = node.advertise("cmd_vel", Twist)
t0 = time.time()
while time.time() - t0 < SECONDS:
    twist = Twist()
    twist.linear.x = FORCE
    pub.publish(twist)
    time.sleep(0.02)
print(f"kicked with cmd {FORCE} for {SECONDS}s", flush=True)
