#!/usr/bin/env python3
"""Capture raw camera frames from the Gazebo balancing-robot world.

Subscribes to the "camera" topic and appends each frame's raw pixel bytes to
an output file (RGBA or RGB, as reported by the first message). Convert with:

    ffmpeg -f rawvideo -pix_fmt rgba -s 640x480 -framerate 20 -i cam.raw out.mp4

Usage (inside the Gazebo container): python3 camera_capture.py [seconds] [out]
"""

import sys
import time

from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node

SECONDS = float(sys.argv[1]) if len(sys.argv) > 1 else 8.0
OUT = sys.argv[2] if len(sys.argv) > 2 else "/out/cam.raw"

frames = 0
out = open(OUT, "wb")


def on_image(msg) -> None:
    global frames
    if frames == 0:
        print(f"first frame: {msg.width}x{msg.height} fmt={msg.pixel_format_type} "
              f"step={msg.step}", flush=True)
    out.write(msg.data)
    frames += 1


node = Node()
node.subscribe(Image, "camera", on_image)
time.sleep(SECONDS)
out.close()
print(f"saved {frames} frames to {OUT}", flush=True)
