"""Record Gazebo TeeterBot trajectories under fixed stick profiles.

Runs against a live bridge (ws://127.0.0.1:8081) with BAL_TRACE=... set on the
bridge process. Every phase starts only after a verified upright reset: the
first recording attempt started phases on a fallen robot (a stale -86 deg IMU
reading) and produced mostly unusable data.

Phases: stand, stick steps, back-and-forth reversals, forward/backward hold,
yaw, a deliberate fall, and a final stand. A phase that falls is marked and
abandoned; the next phase starts from a fresh reset.

Usage:
    BAL_TRACE=/tmp/trace.csv python tools/record_trace.py [--host 127.0.0.1]
                                                          [--port 8081]
"""

from __future__ import annotations

import argparse
import asyncio
import json
import sys

from tornado.websocket import websocket_connect

UPRIGHT_DEG = 3.0       # |pitch| under this counts as upright
FALLEN_DEG = 45.0       # a phase is abandoned once |pitch| passes this
RESET_TIMEOUT = 6.0     # s to wait for an upright robot after arming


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

    async def step(self, frame: dict, wait: float = 0.1) -> dict | None:
        await self.send(frame)
        await asyncio.sleep(wait)
        return await self.drain(0.005)


async def wait_upright(c: Client, timeout: float = RESET_TIMEOUT) -> dict | None:
    """Poll until the robot stands upright; None on timeout."""
    deadline = asyncio.get_running_loop().time() + timeout
    last = None
    while asyncio.get_running_loop().time() < deadline:
        await asyncio.sleep(0.1)
        last = await c.drain(0.005)
        if last is not None and abs(last["pitch"]) < UPRIGHT_DEG:
            return last
    print(f"  reset failed: pitch={last['pitch'] if last else 'n/a'}",
          flush=True)
    return None


async def reset(c: Client) -> dict | None:
    """Disarm, re-arm (the bridge resets the world on the rising edge), verify."""
    for attempt in range(3):
        await c.send({"arm": False, "pitch": 0.0, "throttle": 0, "yaw": 0.0})
        await asyncio.sleep(0.8)
        await c.drain(0.02)
        await c.send({"arm": True, "pitch": 0.0, "throttle": 0, "yaw": 0.0})
        await asyncio.sleep(0.8)
        state = await wait_upright(c)
        if state is not None:
            return state
        print(f"  reset attempt {attempt + 1} not upright; retrying", flush=True)
    return None


async def hold(c: Client, frame: dict, seconds: float) -> tuple[dict | None, bool]:
    """Apply a frame at 10 Hz; return (last state, fell)."""
    state = None
    for _ in range(int(round(seconds * 10))):
        state = await c.step(frame, 0.1)
        if state is not None and abs(state["pitch"]) > FALLEN_DEG:
            return state, True
    return state, False


async def phase(c: Client, name: str, moves: list[tuple[dict, float]]) -> bool:
    """Reset, then run a list of (stick frame, seconds). True if it stayed up."""
    print(f"phase {name}", flush=True)
    state = await reset(c)
    if state is None:
        print(f"  {name}: SKIPPED (no upright reset)", flush=True)
        return False
    for frame, seconds in moves:
        state, fell = await hold(c, frame, seconds)
        if fell:
            print(f"  {name}: FELL at pitch={state['pitch']:+.1f}", flush=True)
            return False
    final = abs(state["pitch"]) if state else float("nan")
    print(f"  {name}: ok (final pitch {final:.1f})", flush=True)
    return True


async def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8081)
    args = parser.parse_args()

    c = Client(args.host, args.port)
    await c.connect()

    zero = {"pitch": 0.0, "throttle": 0, "yaw": 0.0}
    stick = lambda pitch, yaw=0.0: {"pitch": float(pitch), "throttle": 0,
                                    "yaw": float(yaw)}

    ok = True
    ok &= await phase(c, "stand", [(zero, 3.0)])
    ok &= await phase(c, "steps", [
        (stick(4), 1.0), (zero, 0.7), (stick(-4), 1.0), (zero, 0.7),
        (stick(8), 1.0), (zero, 0.7), (stick(-8), 1.0), (zero, 0.7),
        (stick(1), 1.0), (zero, 1.0),
    ])
    ok &= await phase(c, "back_forth", [
        (stick(4), 1.0), (stick(-4), 1.0), (stick(4), 1.0),
        (stick(-4), 1.0), (stick(4), 1.0), (stick(-4), 1.0), (zero, 1.0),
    ])
    ok &= await phase(c, "hold_fwd_bwd", [
        (stick(3), 4.0), (zero, 2.0), (stick(-3), 4.0), (zero, 2.0),
    ])
    ok &= await phase(c, "yaw", [
        (stick(0, 30), 1.5), (stick(0, -30), 1.5),
        (stick(0, 30), 1.5), (stick(0, -30), 1.5), (zero, 1.0),
    ])
    # Deliberate fall: big stick at full speed. Expected to fall, so the
    # return value is not part of `ok`.
    print("phase fall_test (expected to fall)", flush=True)
    await reset(c)
    await hold(c, stick(12), 3.0)
    print("  fall_test done", flush=True)
    ok &= await phase(c, "final_stand", [(zero, 2.0)])

    await c.send({"arm": False, **zero})
    await asyncio.sleep(0.3)
    c.conn.close()
    print("recording done, all phases ok" if ok else "recording done with FAILED phases",
          flush=True)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
