"""Random-joystick fuzz test against a live bridge WebSocket.

Drives a running bridge (gazebo/ui_bridge.py) with random full-range joystick
frames and reports how often the robot falls. Each episode starts with a fresh
reset; the robot falls when |pitch| passes FALL_DEG.

Usage:
    python tools/fuzz_test.py --port 8081 --episodes 8 --seconds 8 --mode mix
    python tools/fuzz_test.py --port 8081 --mode fwd    # full stick + full yaw
"""

import argparse
import asyncio
import json
import random
import sys

from tornado.websocket import websocket_connect

ZERO = {"pitch": 0.0, "throttle": 0, "yaw": 0.0}
FALL_DEG = 30.0


def stick(p, y=0.0):
    return {"pitch": float(p), "throttle": 0, "yaw": float(y)}


class Client:
    def __init__(self, url):
        self.url = url
        self.ws = None
        self.latest = {}

    async def connect(self):
        self.ws = await websocket_connect(self.url)
        await self.drain(0.05)

    async def drain(self, quiet=0.005):
        while True:
            try:
                msg = await asyncio.wait_for(self.ws.read_message(), quiet)
            except asyncio.TimeoutError:
                return
            if msg:
                try:
                    d = json.loads(msg)
                except ValueError:
                    continue
                if isinstance(d, dict) and "pitch" in d:
                    self.latest.update(d)

    async def send(self, f):
        await self.ws.write_message(json.dumps(f))

    async def reset(self):
        for _ in range(3):
            await self.send({"arm": False, **ZERO})
            await asyncio.sleep(0.8)
            await self.drain(0.01)
            await self.send({"arm": True, **ZERO})
            await asyncio.sleep(0.8)
            for _ in range(20):
                await asyncio.sleep(0.1)
                await self.drain(0.005)
                if self.latest.get("armed") and abs(self.latest.get("pitch", 99)) < 5:
                    return True
        return False


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8081)
    ap.add_argument("--episodes", type=int, default=8)
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--mode", choices=["mix", "pitch", "yaw", "fwd"], default="mix")
    args = ap.parse_args()
    rng = random.Random(args.seed)

    c = Client(f"ws://127.0.0.1:{args.port}/")
    await c.connect()
    total_falls = 0
    for ep in range(args.episodes):
        ok = await c.reset()
        if not ok:
            print(f"ep{ep} reset failed", flush=True)
            continue
        peaks, fell_at = [], None
        history = []
        t, nxt = 0.0, 0.0
        frame = stick(0, 0)
        while t < args.seconds:
            if t >= nxt:
                if args.mode == "mix":
                    p = rng.uniform(-15, 15) if rng.random() < 0.8 else 0.0
                    y = rng.uniform(-200, 200) if rng.random() < 0.6 else 0.0
                elif args.mode == "pitch":
                    p = rng.choice([-15.0, 15.0, rng.uniform(-15, 15)])
                    y = 0.0
                elif args.mode == "yaw":
                    p = 0.0
                    y = rng.choice([-200.0, 200.0, rng.uniform(-200, 200)])
                else:  # fwd: full forward/back and full yaw
                    p = rng.choice([-15.0, 15.0])
                    y = rng.uniform(-200, 200)
                frame = stick(round(p, 1), round(y, 1))
                nxt = t + rng.uniform(0.3, 2.5)
            await c.send(frame)
            await asyncio.sleep(0.05)
            await c.drain(0.002)
            t += 0.05
            p = c.latest.get("pitch", 0.0)
            peaks.append(abs(p))
            history.append((round(t, 2), frame["pitch"], frame["yaw"], round(p, 1)))
            if fell_at is None and abs(p) > FALL_DEG:
                fell_at = round(t, 2)
                break
        fell = fell_at is not None
        total_falls += int(fell)
        print(f"ep{ep:2d} armed_ok={ok} peak={max(peaks):5.1f} fell={fell} "
              f"at={fell_at}", flush=True)
        if fell:
            print("   last inputs (t, stick, yaw, pitch):",
                  history[-25::5], flush=True)
    await c.send({"arm": False, **ZERO})
    await asyncio.sleep(0.2)
    c.ws.close()
    print(f"TOTAL falls {total_falls}/{args.episodes}", flush=True)


if __name__ == "__main__":
    asyncio.run(main())
