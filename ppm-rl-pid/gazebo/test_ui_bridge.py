#!/usr/bin/env python3
"""End-to-end test for ui_bridge.py using a fake gz_io TCP client.

Starts the real ui_bridge process, pretends to be gz_io.py (JSON lines on
127.0.0.1:5555, recording every cmd_vel the bridge writes back), speaks the
firmware WebSocket protocol on :81 (arm + stick), checks the telemetry JSON,
and GETs the static UI on :8080.

Run with: /home/chenla/.venvs/balancing-rl/bin/python test_ui_bridge.py

Port 81 is privileged on stock Linux (ip_unprivileged_port_start=1024), so
when :81 cannot be bound the test re-executes itself inside `unshare -Urn`
(rootless user namespace - the same mechanism podman uses) with loopback
brought up. The ports stay exactly 81/8080/5555.
"""

import asyncio
import fcntl
import json
import os
import socket
import struct
import subprocess
import sys
import tempfile
import time

from tornado.httpclient import AsyncHTTPClient, HTTPClientError
from tornado.websocket import websocket_connect

HERE = os.path.dirname(os.path.abspath(__file__))
UI_BRIDGE = os.path.join(HERE, "ui_bridge.py")
GZ_IO = os.path.join(HERE, "gz_io.py")

HTTP_PORT, WS_PORT, GZ_PORT = 8080, 81, 5555
WS_URL = f"ws://127.0.0.1:{WS_PORT}/"
UI_URL = f"http://127.0.0.1:{HTTP_PORT}/index.html"

TELEMETRY_KEYS = {
    "pitch", "roll", "yaw", "motor_left", "motor_right", "pid_pitch", "pid_yaw",
    "armed", "throttle", "battery", "loop_rate", "filter_time", "avg_filter_time",
    "heap_free", "heap_min", "cpu_load", "filter",
}

FAILURES = []


def check(name, ok, detail=""):
    line = ("  ok    " if ok else "  FAIL  ") + name
    if detail:
        line += f"  ({detail})"
    print(line, flush=True)
    if not ok:
        FAILURES.append(name)


# --------------------------------------------------- privileged port 81 setup
def _in_user_namespace():
    try:
        with open("/proc/self/uid_map") as f:
            return f.read().strip() != "0 0 4294967295"
    except OSError:
        return False


def _bring_loopback_up():
    """ip link set lo up, via ioctl (no iproute2 needed inside the namespace)."""
    siocgifflags, siocsifflags, iff_up = 0x8913, 0x8914, 0x1
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        ifreq = struct.pack("16sh", b"lo", 0)
        flags = struct.unpack("16sh", fcntl.ioctl(sock.fileno(), siocgifflags, ifreq))[1]
        if not flags & iff_up:
            fcntl.ioctl(sock.fileno(), siocsifflags,
                        struct.pack("16sh", b"lo", flags | iff_up))
    finally:
        sock.close()


def _can_bind(port, host="127.0.0.1"):
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.bind((host, port))
        return True
    except OSError:
        return False
    finally:
        sock.close()


def _ensure_ports_usable():
    if not _can_bind(WS_PORT):
        if os.environ.get("_UI_BRIDGE_TEST_UNSHARED") == "1":
            raise SystemExit(f"FAILED: :{WS_PORT} still not bindable inside the user namespace")
        env = dict(os.environ, _UI_BRIDGE_TEST_UNSHARED="1")
        os.execvpe("unshare", ["unshare", "-Urn", sys.executable,
                               os.path.abspath(__file__)] + sys.argv[1:], env)
    for port in (HTTP_PORT, GZ_PORT):
        if not _can_bind(port):
            raise SystemExit(f"FAILED: port {port} is already in use")


# ------------------------------------------------------------- fake gz_io.py
class FakeGzIo:
    """Pretends to be gz_io.py: streams IMU/odom JSON, records cmd_vel."""

    def __init__(self):
        self.received = []
        self.reader = None
        self.writer = None
        self._tasks = []

    async def connect(self, timeout=20.0):
        deadline = time.monotonic() + timeout
        while True:
            try:
                self.reader, self.writer = await asyncio.open_connection("127.0.0.1", GZ_PORT)
                break
            except OSError:
                if time.monotonic() > deadline:
                    raise TimeoutError(f"ui_bridge never listened on :{GZ_PORT}")
                await asyncio.sleep(0.05)
        self._tasks = [asyncio.create_task(self._send_loop()),
                       asyncio.create_task(self._recv_loop())]

    async def _send_loop(self):
        while True:
            line = json.dumps({"pitch": 2.0, "rate": 1.0, "x": 0.1, "xdot": 0.2}) + "\n"
            try:
                self.writer.write(line.encode())
                await self.writer.drain()
            except (ConnectionError, OSError):
                return
            await asyncio.sleep(0.02)

    async def _recv_loop(self):
        while True:
            try:
                line = await self.reader.readline()
            except (ConnectionError, OSError):
                return
            if not line:
                return
            try:
                self.received.append(json.loads(line))
            except ValueError:
                pass

    async def close(self):
        for task in self._tasks:
            task.cancel()
        if self.writer:
            self.writer.close()
            try:
                await self.writer.wait_closed()
            except (ConnectionError, OSError):
                pass


# ------------------------------------------------------------------- helpers
async def wait_ws(url, timeout=20.0):
    deadline = time.monotonic() + timeout
    while True:
        try:
            return await websocket_connect(url)
        except (OSError, HTTPClientError, ConnectionError):
            if time.monotonic() > deadline:
                raise TimeoutError(f"websocket {url} never came up")
            await asyncio.sleep(0.1)


async def read_frame(ws, timeout=5.0):
    message = await asyncio.wait_for(ws.read_message(), timeout)
    if message is None:
        raise ConnectionError("websocket closed")
    return json.loads(message)


async def read_until(ws, predicate, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        frame = await read_frame(ws, timeout=deadline - time.monotonic())
        if predicate(frame):
            return frame
    raise TimeoutError("expected frame never arrived")


def tail(path, lines=30):
    try:
        with open(path, "r", errors="replace") as f:
            return "".join(f.readlines()[-lines:])
    except OSError:
        return "(no log)"


# ---------------------------------------------------------------------- test
async def run_test():
    log = tempfile.NamedTemporaryFile(prefix="ui_bridge_", suffix=".log", delete=False)
    proc = subprocess.Popen([sys.executable, UI_BRIDGE], stdout=log,
                           stderr=subprocess.STDOUT)
    fake = FakeGzIo()
    ws = None
    try:
        await fake.connect()
        print("  ok    fake gz_io connected to :5555", flush=True)
        ws = await wait_ws(WS_URL)
        print("  ok    UI websocket connected to :81", flush=True)

        # The firmware sends its state frame first (autofills the UI inputs).
        first = await read_frame(ws)
        check("state frame on connect", "pitch_p" in first, f"keys={sorted(first)[:4]}...")

        # Arm, then drive the stick like the UI does every 50 ms.
        ws.write_message(json.dumps({"arm": True}))
        for _ in range(10):
            ws.write_message(json.dumps({"pitch": 5.0, "roll": 0.0, "yaw": 10.0,
                                         "throttle": 20.0, "arm": True}))
            await asyncio.sleep(0.02)

        telemetry = await read_until(
            ws, lambda f: "pitch" in f and "pitch_p" not in f
            and f.get("armed") is True and TELEMETRY_KEYS <= set(f))
        check("telemetry has every key the UI reads", TELEMETRY_KEYS <= set(telemetry))
        check("telemetry reports armed", telemetry.get("armed") is True)

        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not any(m.get("cmd_vel") for m in fake.received):
            await asyncio.sleep(0.02)
        driven = [m["cmd_vel"] for m in fake.received if m.get("cmd_vel")]
        check("cmd_vel goes out to the fake gz_io client", bool(driven),
              f"e.g. {driven[:3]}")

        # Disarm: the bridge keeps streaming cmd_vel, but it must be 0.
        ws.write_message(json.dumps({"arm": False}))
        disarmed = await read_until(ws, lambda f: f.get("armed") is False)
        check("telemetry reports disarmed", disarmed.get("armed") is False)
        await asyncio.sleep(0.15)
        mark = len(fake.received)
        await asyncio.sleep(0.2)
        after = [m.get("cmd_vel") for m in fake.received[mark:]]
        check("cmd_vel is 0 after disarm", bool(after) and all(v == 0 for v in after),
              f"tail={after[-3:]}")

        # Console CLI and reboot, as the UI sends them.
        ws.write_message(json.dumps({"cli": "help"}))
        reply = await read_until(ws, lambda f: "console" in f and "gz-bridge CLI" in f["console"])
        check("cli console reply", True, reply["console"][:50])
        ws.write_message(json.dumps({"reboot": True}))
        reply = await read_until(ws, lambda f: "console" in f and "reboot" in f["console"])
        check("reboot disarms (console reply)", True, reply["console"][:50])

        # The UI itself must be served, with the hardcoded robot IP rewritten.
        response = await AsyncHTTPClient().fetch(UI_URL)
        check("GET /index.html returns 200", response.code == 200)
        body = response.body.decode("utf-8", "replace")
        check("hardcoded ESP IP rewritten to this host",
              "192.168.100.27" not in body and "127.0.0.1" in body)
        state_js = await AsyncHTTPClient().fetch(
            f"http://127.0.0.1:{HTTP_PORT}/js/state.js")
        check("state.js fallback IP rewritten too",
              "192.168.100.27" not in state_js.body.decode("utf-8", "replace"))

        # gz_io.py cannot run on the host (needs the gz bindings) - at least
        # prove it is valid python without importing it.
        source = open(GZ_IO, "rb").read()
        compile(source, GZ_IO, "exec")
        check("gz_io.py compiles", True)
    finally:
        if ws is not None:
            ws.close()
        await fake.close()
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
        log.close()
        if FAILURES:
            print("\n--- ui_bridge log (tail) ---")
            print(tail(log.name))
        else:
            os.unlink(log.name)


def main():
    if _in_user_namespace():
        _bring_loopback_up()
    _ensure_ports_usable()
    asyncio.run(run_test())
    if FAILURES:
        print(f"FAILED: {len(FAILURES)} check(s): {', '.join(FAILURES)}")
        raise SystemExit(1)
    print("DONE: all checks passed")


if __name__ == "__main__":
    main()
