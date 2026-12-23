"""Drive a fixed forward/back stick profile against a live bridge.

Meant to be used together with the bridge's BAL_TRACE CSV: this script only
drives the sticks (and arms/resets), the trace file holds the loop internals.

The profile is the "feels junky when going forward" case: a steady forward
hold, a human-like dither on the stick while holding, release, reverse, and a
second forward hold. Same profile for every controller so traces compare.

Usage:
    BAL_TRACE=/tmp/opencode/trace_x.csv python gazebo/ui_bridge.py ...
    python tools/smooth_test.py --port 8093
"""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import sys

from tornado.websocket import websocket_connect

UPRIGHT_DEG = 3.0
RESET_TIMEOUT = 6.0
ZERO = {"pitch": 0.0, "throttle": 0, "yaw": 0.0}


def stick(p: float, y: float = 0.0) -> dict:
    return {"pitch": round(float(p), 2), "throttle": 0, "yaw": round(float(y), 2)}


class Client:
    def __init__(self, host: str, port: int) -> None:
        self.url = f"ws://{host}:{port}"
        self.conn = None
        self.latest: dict | None = None

    async def connect(self) -> None:
        self.conn = await websocket_connect(self.url)
        await self.drain(0.05)

    async def drain(self, quiet: float = 0.01) -> dict | None:
        while True:
            try:
                msg = await asyncio.wait_for(self.conn.read_message(), quiet)
            except asyncio.TimeoutError:
                break
            if msg is None:
                break
            try:
                frame = json.loads(msg)
            except ValueError:
                continue
            if isinstance(frame, dict) and "pitch" in frame and "armed" in frame:
                self.latest = frame
        return self.latest

    async def send(self, frame: dict) -> None:
        await self.conn.write_message(json.dumps(frame))

    async def step(self, frame: dict, wait: float = 0.05) -> dict | None:
        await self.send(frame)
        await asyncio.sleep(wait)
        return await self.drain(0.002)


async def wait_upright(c: Client) -> bool:
    deadline = asyncio.get_running_loop().time() + RESET_TIMEOUT
    while asyncio.get_running_loop().time() < deadline:
        await asyncio.sleep(0.1)
        last = await c.drain(0.005)
        if last is not None and abs(last["pitch"]) < UPRIGHT_DEG:
            return True
    print("  reset failed", flush=True)
    return False


async def reset(c: Client) -> bool:
    for _ in range(3):
        await c.send({"arm": False, **ZERO})
        await asyncio.sleep(0.8)
        await c.drain(0.02)
        await c.send({"arm": True, **ZERO})
        await asyncio.sleep(0.8)
        if await wait_upright(c):
            return True
    return False


async def drive(c: Client, pitches: list[float], seconds: float) -> None:
    """Send a frame every 50 ms."""
    n = int(round(seconds / 0.05))
    for i in range(n):
        p = pitches[min(i, len(pitches) - 1)]
        await c.step(stick(p), 0.05)


async def profile(c: Client) -> None:
    # steady forward hold
    await drive(c, [4.0], 5.0)
    # human dither around the hold (1.5 Hz, +-0.6 deg)
    dither = [4.0 + 0.6 * math.sin(2 * math.pi * 1.5 * i * 0.05) for i in range(60)]
    await drive(c, dither, 3.0)
    # release
    await drive(c, [0.0], 3.0)
    # reverse hold
    await drive(c, [-3.0], 4.0)
    # release, then forward again
    await drive(c, [0.0], 2.0)
    await drive(c, [5.0], 4.0)
    await drive(c, [0.0], 2.0)


async def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8093)
    args = ap.parse_args()

    c = Client(args.host, args.port)
    await c.connect()
    ok = await reset(c)
    print(f"armed_ok={ok}", flush=True)
    if ok:
        await profile(c)
    await c.send({"arm": False, **ZERO})
    await asyncio.sleep(0.3)
    c.conn.close()
    return 0


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
