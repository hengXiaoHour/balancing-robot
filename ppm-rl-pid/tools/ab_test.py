"""Run the same stick maneuvers against a live bridge and report the results.

Start the bridge with BAL_CONTROLLER=pid or BAL_CONTROLLER=nn, run this script
once per controller, then compare the JSON files.

Every phase starts only after a verified upright reset. A phase that falls is
reported and abandoned; the next phase starts from a fresh reset.

Usage:
    python tools/ab_test.py --label pid --out results/ab_pid.json
    python tools/ab_test.py --label nn  --out results/ab_nn.json
"""

from __future__ import annotations

import argparse
import asyncio
import json
import sys

from tornado.websocket import websocket_connect

UPRIGHT_DEG = 3.0
FALLEN_DEG = 30.0
RESET_TIMEOUT = 6.0

ZERO = {"pitch": 0.0, "throttle": 0, "yaw": 0.0}


def stick(pitch: float, yaw: float = 0.0) -> dict:
    return {"pitch": float(pitch), "throttle": 0, "yaw": float(yaw)}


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


async def wait_upright(c: Client) -> dict | None:
    deadline = asyncio.get_running_loop().time() + RESET_TIMEOUT
    last = None
    while asyncio.get_running_loop().time() < deadline:
        await asyncio.sleep(0.1)
        last = await c.drain(0.005)
        if last is not None and abs(last["pitch"]) < UPRIGHT_DEG:
            return last
    print(f"  reset failed: pitch={last['pitch'] if last else 'n/a'}", flush=True)
    return None


async def reset(c: Client) -> dict | None:
    for _ in range(3):
        await c.send({"arm": False, **ZERO})
        await asyncio.sleep(0.8)
        await c.drain(0.02)
        await c.send({"arm": True, **ZERO})
        await asyncio.sleep(0.8)
        state = await wait_upright(c)
        if state is not None:
            return state
    return None


async def phase(c: Client, name: str, moves: list[tuple[dict, float]]) -> dict:
    state = await reset(c)
    if state is None:
        return {"phase": name, "skipped": True}
    pitches, fell_at = [], None
    elapsed = 0.0
    for frame, seconds in moves:
        for _ in range(int(round(seconds * 10))):
            state = await c.step(frame, 0.1)
            elapsed += 0.1
            if state is None:
                continue
            pitches.append(float(state["pitch"]))
            if fell_at is None and abs(state["pitch"]) > FALLEN_DEG:
                fell_at = round(elapsed, 2)
                break
        if fell_at is not None:
            break
    result = {
        "phase": name,
        "fell": fell_at is not None,
        "fell_at_s": fell_at,
        "peak_deg": round(max(abs(p) for p in pitches), 2),
        "rms_deg": round((sum(p * p for p in pitches) / len(pitches)) ** 0.5, 2),
        "final_deg": round(pitches[-1], 2),
    }
    print(f"  {name:14s} peak {result['peak_deg']:5.1f} rms {result['rms_deg']:4.1f} "
          f"fell={result['fell']}"
          + (f" at {fell_at:.1f}s" if fell_at else ""), flush=True)
    return result


async def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8081)
    parser.add_argument("--label", default="run")
    parser.add_argument("--out", default="")
    args = parser.parse_args()

    c = Client(args.host, args.port)
    await c.connect()

    phases = [
        ("stand", [(ZERO, 3.0)]),
        ("back_forth", [(stick(4), 1.0), (stick(-4), 1.0)] * 3 + [(ZERO, 1.0)]),
        ("steps", [(stick(4), 1.0), (ZERO, 0.7), (stick(-4), 1.0),
                   (ZERO, 0.7), (stick(8), 1.0), (ZERO, 1.0)]),
        ("hold_fwd_bwd", [(stick(3), 4.0), (ZERO, 2.0),
                          (stick(-3), 4.0), (ZERO, 2.0)]),
        ("yaw", [(stick(0, 30), 1.5), (stick(0, -30), 1.5),
                 (stick(0, 30), 1.5), (stick(0, -30), 1.5), (ZERO, 1.0)]),
        ("stress", [(stick(8, 60), 1.0), (stick(-8, -60), 1.0),
                    (stick(8, 60), 1.0), (stick(-8, -60), 1.0)]),
    ]
    print(f"AB test: {args.label}", flush=True)
    results = [await phase(c, name, moves) for name, moves in phases]

    await reset(c)
    await c.send({"arm": False, **ZERO})
    await asyncio.sleep(0.3)
    c.conn.close()

    summary = {
        "label": args.label,
        "falls": sum(1 for r in results if r.get("fell")),
        "skipped": sum(1 for r in results if r.get("skipped")),
        "phases": results,
    }
    print(f"summary {args.label}: {summary['falls']} falls, "
          f"{summary['skipped']} skipped", flush=True)
    if args.out:
        with open(args.out, "w") as fh:
            json.dump(summary, fh, indent=2)
        print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
