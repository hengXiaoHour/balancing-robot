#!/usr/bin/env python3
"""Start (or stop) the whole Gazebo + firmware-Web-UI demo with one command.

    python3 init.py          # Gazebo GUI + gz I/O shim + UI bridge
    python3 init.py --stop   # stop everything

Then open http://localhost:8080 in a browser, connect, arm and drive with the
joystick. Ports: UI 8080, WebSocket 8081, gz I/O 5555.
"""

from __future__ import annotations

import argparse
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent          # .../ppm-rl-pid/gazebo
REPO = ROOT.parent.parent                     # .../balancing-robot
VENV_PY = Path.home() / ".venvs" / "balancing-rl" / "bin" / "python"
IMAGE = "ghcr.io/j-rivero/gazebo:harmonic-full"
NAME = "gazebo-balance"
HTTP_PORT, WS_PORT, GZ_PORT = 8080, 8081, 5555
PID_FILE = Path("/tmp/opencode/ui_bridge.pid")
BRIDGE_LOG = Path("/tmp/opencode/ui_bridge_live.log")


def find_xauthority() -> str:
    xa = os.environ.get("XAUTHORITY")
    if xa and Path(xa).exists():
        return xa
    runtime = Path(f"/run/user/{os.getuid()}")
    if runtime.exists():
        cands = sorted(runtime.glob("xauth_*"))
        if cands:
            return str(cands[-1])
    home = Path.home() / ".Xauthority"
    if home.exists():
        return str(home)
    sys.exit("no Xauthority file found - run this inside a graphical session")


def stop() -> None:
    if PID_FILE.exists():
        try:
            os.kill(int(PID_FILE.read_text()), signal.SIGTERM)
        except (ValueError, ProcessLookupError):
            pass
        PID_FILE.unlink(missing_ok=True)
    subprocess.run(["podman", "rm", "-f", NAME], capture_output=True)
    # also catch bridges/io left over from an older manual start
    subprocess.run(
        ["fuser", "-k", f"{HTTP_PORT}/tcp", f"{WS_PORT}/tcp", f"{GZ_PORT}/tcp"],
        capture_output=True)
    print("stopped.")


def start() -> None:
    stop()  # clean slate
    xauth = find_xauthority()
    display = os.environ.get("DISPLAY", ":0")
    podman_run = [
        "podman", "run", "-d", "--rm", "--name", NAME, "--network=host",
        "-v", "/tmp/.X11-unix:/tmp/.X11-unix:ro",
        "-v", f"{xauth}:/tmp/.Xauthority:ro",
        "-v", "/usr/share/icons/breeze_cursors:/usr/share/icons/breeze_cursors:ro",
        "-e", "GZ_IP=127.0.0.1", "-e", f"DISPLAY={display}",
        "-e", "XAUTHORITY=/tmp/.Xauthority", "-e", "QT_QPA_PLATFORM=xcb",
        "-e", "LIBGL_ALWAYS_SOFTWARE=1", "-e", "XDG_RUNTIME_DIR=/tmp/runtime-root",
        "-e", "XCURSOR_SIZE=24", "-e", "XCURSOR_THEME=breeze_cursors",
        "-e", "GZ_SIM_RESOURCE_PATH=/work/ppm-rl-pid/gazebo/models",
        "-v", f"{REPO}:/work:ro", IMAGE,
        "sh", "-c", "mkdir -p /tmp/runtime-root && chmod 700 /tmp/runtime-root "
                    "&& exec gz sim -r /work/ppm-rl-pid/gazebo/balance_world.sdf "
                    "--render-engine-gui ogre",
    ]
    res = subprocess.run(podman_run, capture_output=True, text=True)
    if res.returncode != 0:
        sys.exit(f"podman run failed: {res.stderr.strip()}")
    print("gazebo starting (GUI window should appear)...")
    time.sleep(12)

    alive = subprocess.run(
        ["podman", "ps", "--filter", f"name={NAME}", "--format", "{{.Names}}"],
        capture_output=True, text=True).stdout.strip()
    if alive != NAME:
        sys.exit(f"gazebo container died - check: podman logs {NAME}")

    subprocess.run(["podman", "exec", "-d", NAME, "python3",
                    "/work/ppm-rl-pid/gazebo/gz_io.py"])

    env = dict(os.environ,
               BAL_KP=os.environ.get("BAL_KP", "0.6"),
               BAL_KD=os.environ.get("BAL_KD", "0.05"),
               BAL_VLIM=os.environ.get("BAL_VLIM", "0.8"),
               BAL_KV=os.environ.get("BAL_KV", "0.3"),
               BAL_CONTROLLER=os.environ.get("BAL_CONTROLLER", "nn"))
    BRIDGE_LOG.parent.mkdir(parents=True, exist_ok=True)
    log = open(BRIDGE_LOG, "a")
    bridge = subprocess.Popen(
        [str(VENV_PY), str(ROOT / "ui_bridge.py"), "--ws-port", str(WS_PORT)],
        env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    PID_FILE.write_text(str(bridge.pid))
    time.sleep(2)
    print(f"UI bridge running (pid {bridge.pid})")
    print(f"open http://localhost:{HTTP_PORT}/ , connect, arm, drive with the joystick")
    print("stop everything with: python3 init.py --stop")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--stop", action="store_true", help="stop gazebo + the UI bridge")
    args = parser.parse_args()
    stop() if args.stop else start()
