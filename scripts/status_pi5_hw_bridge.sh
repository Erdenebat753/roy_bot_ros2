#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=./common.sh
source "$SCRIPT_DIR/common.sh"

python3 - <<'PY'
import json
import os
import pathlib
import pexpect
import shlex
import sys


def remote_command() -> str:
    remote_ws = os.getenv("PI5_WS", "/home/pi5/ros2_ws")
    ros_domain_id = os.getenv("ROS_DOMAIN_ID", "7")
    return (
        "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1 || true; "
        f"source {shlex.quote(remote_ws)}/install/setup.bash >/dev/null 2>&1 || true; "
        'if [[ -f "$HOME/ros2_cyclone_env.sh" ]]; then '
        'source "$HOME/ros2_cyclone_env.sh" >/dev/null 2>&1; '
        "fi; "
        f"export ROS_DOMAIN_ID={shlex.quote(ros_domain_id)}; "
        r"""
python3 - <<'PY2'
import json
import pathlib
import subprocess


def read_bus():
    buses = []
    for name_path in sorted(pathlib.Path("/sys/class/i2c-dev").glob("i2c-*/name")):
        try:
            name = name_path.read_text(encoding="utf-8").strip()
        except OSError:
            continue
        if "CH341 I2C USB" not in name:
            continue
        buses.append(
            {
                "bus": int(name_path.parent.name.split("-", 1)[1]),
                "name": name,
            }
        )
    return buses


def run_text(command: str) -> list[str]:
    completed = subprocess.run(
        ["bash", "-lc", command],
        check=False,
        capture_output=True,
        text=True,
    )
    return [line for line in completed.stdout.splitlines() if line.strip()]


payload = {
    "service_active": "active" in run_text("timeout 5s systemctl is-active pi5-hw-bridge.service"),
    "nodes": run_text("timeout 10s ros2 node list | sort"),
    "topics": run_text("timeout 10s ros2 topic list | sort"),
    "services": run_text("timeout 10s ros2 service list | sort"),
    "i2c_buses": read_bus(),
}
print(json.dumps(payload, ensure_ascii=False))
PY2
"""
    )


def run_remote(command: str, timeout: int = 40) -> tuple[int, str]:
    host = os.getenv("PI5_HOST", "pi5")
    user = os.getenv("PI5_USER", "pi5")
    password = os.getenv("PI5_PASSWORD", "")
    target = f"{user}@{host}"

    child = pexpect.spawn(
        "ssh",
        ["-o", "StrictHostKeyChecking=no", target, command],
        encoding="utf-8",
        timeout=timeout,
    )
    chunks: list[str] = []

    first = child.expect(
        [
            r"Are you sure you want to continue connecting \(yes/no/\[fingerprint\]\)\?",
            r"[Pp]assword:",
            pexpect.EOF,
        ]
    )
    chunks.append(child.before or "")

    if first == 0:
        child.sendline("yes")
        second = child.expect([r"[Pp]assword:", pexpect.EOF])
        chunks.append(child.before or "")
        if second == 0:
            child.sendline(password)
    elif first == 1:
        child.sendline(password)
    else:
        child.close()
        return int(child.exitstatus or child.signalstatus or 1), "".join(chunks).strip()

    child.expect(pexpect.EOF)
    chunks.append(child.before or "")
    child.close()
    return int(child.exitstatus or child.signalstatus or 0), "".join(chunks).strip()


def parse_json(output: str) -> dict | None:
    for raw_line in reversed(output.splitlines()):
        line = raw_line.strip()
        if not line.startswith("{"):
            continue
        try:
            payload = json.loads(line)
        except json.JSONDecodeError:
            continue
        if isinstance(payload, dict):
            return payload
    return None


rc, output = run_remote(remote_command())
payload = parse_json(output)
if payload is None:
    payload = {
        "ok": False,
        "host": os.getenv("PI5_HOST", "pi5"),
        "error": output or "No status output",
    }
else:
    payload["ok"] = rc == 0
    payload["host"] = os.getenv("PI5_HOST", "pi5")

print(json.dumps(payload, ensure_ascii=False, indent=2))
sys.exit(0 if payload.get("ok") else 1)
PY
