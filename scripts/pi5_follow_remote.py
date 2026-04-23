#!/usr/bin/env python3

from __future__ import annotations

import argparse
import json
import os
import shlex
import subprocess
import sys
import time
from pathlib import Path

import pexpect


SENSOR_MODE_ARGS = {
    "follow": (
        "camera_enabled:=true "
        "color_enabled:=false "
        "pointcloud_enable:=true "
        "align_depth_enable:=false "
        "depth_profile:=424x240x15 "
        "filtered_obstacles_enable:=true "
        "filtered_obstacles_min_range_m:=0.45 "
        "filtered_obstacles_max_range_m:=3.00 "
        "filtered_obstacles_max_abs_x_m:=0.85 "
        "filtered_obstacles_min_y_m:=-0.25 "
        "filtered_obstacles_max_y_m:=0.45 "
        "filtered_obstacles_row_stride:=6 "
        "filtered_obstacles_col_stride:=6 "
        "filtered_obstacles_max_points:=320 "
        "filtered_obstacles_max_publish_hz:=8.0 "
        "lidar_enabled:=true"
    ),
    "lidar_only": (
        "camera_enabled:=false "
        "color_enabled:=false "
        "pointcloud_enable:=false "
        "align_depth_enable:=false "
        "filtered_obstacles_enable:=false "
        "lidar_enabled:=true"
    ),
}

SENSOR_MODE_RULES = {
    "follow": {
        "present_nodes": [
            "/camera/camera",
            "/camera/depth_obstacle_cloud",
            "/rplidar_node",
        ],
        "absent_nodes": [],
        "present_topics": [
            "/scan",
        ],
        "absent_topics": [],
    },
    "lidar_only": {
        "present_nodes": ["/rplidar_node"],
        "absent_nodes": [
            "/camera/camera",
            "/camera/depth_obstacle_cloud",
        ],
        "present_topics": ["/scan"],
        "absent_topics": [],
    },
}


def _config() -> dict[str, str]:
    remote_ws = os.getenv("PI5_WS", "/home/pi5/ros2_ws")
    return {
        "host": os.getenv("PI5_HOST", "pi5"),
        "user": os.getenv("PI5_USER", "pi5"),
        "password": os.getenv("PI5_PASSWORD", ""),
        "remote_ws": remote_ws,
        "remote_run_script": os.getenv("PI5_FOLLOW_RUN_SCRIPT", f"{remote_ws}/run_person_follow.sh"),
        "remote_log_dir": os.getenv("PI5_FOLLOW_LOG_DIR", "/home/pi5/ros_logs"),
        "status_path": os.getenv("PI5_FOLLOW_STATUS_PATH", "/tmp/pi5_person_follow_status.json"),
        "process_pattern": os.getenv("PI5_FOLLOW_PROCESS_PATTERN", "[p]erson_follow_controller"),
        "ros_domain_id": os.getenv("ROS_DOMAIN_ID", "7"),
        "extra_ros_args": os.getenv("PI5_FOLLOW_ROS_ARGS", ""),
        "cmd_vel_topic": os.getenv("PI5_FOLLOW_CMD_VEL_TOPIC", "/cmd_vel"),
        "sensor_service": os.getenv("PI5_SENSOR_SERVICE", "pi5-sensors.service"),
        "sensor_env_path": os.getenv("PI5_SENSOR_ENV_PATH", f"{remote_ws}/pi5_sensors.env"),
    }


def _run_remote(command: str, *, timeout: int = 120) -> tuple[int, str]:
    cfg = _config()
    target = f"{cfg['user']}@{cfg['host']}"

    if not cfg["password"]:
        completed = subprocess.run(
            ["ssh", "-o", "StrictHostKeyChecking=no", target, command],
            check=False,
            capture_output=True,
            text=True,
            timeout=timeout,
        )
        output = "\n".join(
            part for part in (completed.stdout.strip(), completed.stderr.strip()) if part
        )
        return completed.returncode, output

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
            child.sendline(cfg["password"])
    elif first == 1:
        child.sendline(cfg["password"])
    else:
        child.close()
        output = "".join(chunks).strip()
        exitstatus = child.exitstatus if child.exitstatus is not None else (child.signalstatus or 1)
        return int(exitstatus), output

    child.expect(pexpect.EOF)
    chunks.append(child.before or "")
    child.close()
    output = "".join(chunks).strip()
    exitstatus = child.exitstatus if child.exitstatus is not None else (child.signalstatus or 1)
    return int(exitstatus), output


def _parse_json_from_output(output: str) -> dict | None:
    for raw_line in reversed(output.splitlines()):
        line = raw_line.strip()
        if not line or not line.startswith("{"):
            continue
        try:
            payload = json.loads(line)
        except json.JSONDecodeError:
            continue
        if isinstance(payload, dict):
            return payload
    return None


def _run_remote_json(command: str, *, timeout: int = 120) -> tuple[int, dict | None, str]:
    returncode, output = _run_remote(command, timeout=timeout)
    return returncode, _parse_json_from_output(output), output


def _print(payload: dict) -> int:
    print(json.dumps(payload, ensure_ascii=False, indent=2))
    return 0 if payload.get("ok", False) else 1


def _remote_ros_command(cfg: dict[str, str], command: str) -> str:
    remote_ws_q = shlex.quote(cfg["remote_ws"])
    ros_domain_id_q = shlex.quote(cfg["ros_domain_id"])
    return (
        "source /opt/ros/jazzy/setup.bash >/dev/null 2>&1 || true; "
        f"source {remote_ws_q}/install/setup.bash >/dev/null 2>&1 || true; "
        "if [[ -f \"$HOME/ros2_cyclone_env.sh\" ]]; then "
        "source \"$HOME/ros2_cyclone_env.sh\" >/dev/null 2>&1; "
        "fi; "
        f"export ROS_DOMAIN_ID={ros_domain_id_q}; "
        + command
    )


def _sudo_prefix(cfg: dict[str, str]) -> str:
    if cfg["password"]:
        return f"echo {shlex.quote(cfg['password'])} | sudo -S"
    return "sudo -n"


def _sensor_status() -> dict:
    cfg = _config()
    node_command_literal = json.dumps(_remote_ros_command(cfg, "ros2 node list | sort"))
    topic_command_literal = json.dumps(_remote_ros_command(cfg, "ros2 topic list -t | sort"))
    service_literal = json.dumps(cfg["sensor_service"])
    env_path_literal = json.dumps(cfg["sensor_env_path"])

    remote_command = f"""
python3 - <<'PY'
import json
import shlex
import subprocess
from pathlib import Path

service_name = {service_literal}
env_path = Path({env_path_literal})
node_command = {node_command_literal}
topic_command = {topic_command_literal}

mode = "unknown"
args = ""
if env_path.exists():
    for raw in env_path.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or "=" not in line:
            continue
        key, value = line.split("=", 1)
        value = value.strip().strip('"').strip("'")
        if key == "PI5_SENSORS_MODE":
            mode = value or mode
        elif key == "PI5_SENSORS_ARGS":
            args = value

active_proc = subprocess.run(
    ["bash", "-lc", "systemctl is-active " + shlex.quote(service_name)],
    check=False,
    capture_output=True,
    text=True,
)
service_active = active_proc.stdout.strip() == "active"

topic_proc = subprocess.run(
    ["bash", "-lc", topic_command],
    check=False,
    capture_output=True,
    text=True,
)
node_proc = subprocess.run(
    ["bash", "-lc", node_command],
    check=False,
    capture_output=True,
    text=True,
)
nodes = [line.strip() for line in node_proc.stdout.splitlines() if line.strip()]
topics = []
for raw in topic_proc.stdout.splitlines():
    line = raw.strip()
    if not line:
        continue
    topics.append(line.split(" [", 1)[0].strip())

payload = {{
    "mode": mode,
    "args": args,
    "service_active": service_active,
    "camera_active": "/camera/camera" in nodes or "/camera/depth_obstacle_cloud" in nodes,
    "nodes": nodes,
    "topics": topics,
}}
print(json.dumps(payload, ensure_ascii=False))
PY
""".strip()

    returncode, payload, output = _run_remote_json(remote_command, timeout=45)
    if payload is None:
        payload = {
            "mode": "unknown",
            "args": "",
            "service_active": False,
            "camera_active": False,
            "topics": [],
            "raw_output": output,
        }
    payload["ok"] = returncode == 0
    payload["host"] = cfg["host"]
    return payload


def _set_sensor_mode(mode: str) -> dict:
    cfg = _config()
    if mode not in SENSOR_MODE_ARGS:
        return {
            "ok": False,
            "mode": mode,
            "error": f"Unsupported sensor mode: {mode}",
            "host": cfg["host"],
        }

    args = SENSOR_MODE_ARGS[mode]
    rules = SENSOR_MODE_RULES[mode]
    env_path_literal = json.dumps(cfg["sensor_env_path"])
    mode_literal = json.dumps(mode)
    args_literal = json.dumps(args)
    present_nodes_literal = json.dumps(rules["present_nodes"])
    absent_nodes_literal = json.dumps(rules["absent_nodes"])
    present_topics_literal = json.dumps(rules["present_topics"])
    absent_topics_literal = json.dumps(rules["absent_topics"])
    node_command_literal = json.dumps(_remote_ros_command(cfg, "ros2 node list | sort"))
    topic_command_literal = json.dumps(_remote_ros_command(cfg, "ros2 topic list -t | sort"))
    service_literal = json.dumps(cfg["sensor_service"])
    sudo_prefix = _sudo_prefix(cfg)

    remote_command = f"""
set -e
python3 - <<'PY'
from pathlib import Path

env_path = Path({env_path_literal})
env_path.parent.mkdir(parents=True, exist_ok=True)
env_path.write_text(
    "PI5_SENSORS_MODE=" + {mode_literal} + "\\n"
    + "PI5_SENSORS_ARGS=" + {args_literal} + "\\n",
    encoding="utf-8",
)
print(env_path)
PY
{sudo_prefix} systemctl daemon-reload >/dev/null 2>&1 || true
{sudo_prefix} systemctl restart {shlex.quote(cfg["sensor_service"])}
python3 - <<'PY'
import json
import shlex
import subprocess
import sys
import time
from pathlib import Path

env_path = Path({env_path_literal})
service_name = {service_literal}
node_command = {node_command_literal}
topic_command = {topic_command_literal}
desired_mode = {mode_literal}
present_nodes = {present_nodes_literal}
absent_nodes = {absent_nodes_literal}
present_topics = {present_topics_literal}
absent_topics = {absent_topics_literal}
deadline = time.time() + 35.0
last_payload = {{}}

def read_env() -> tuple[str, str]:
    mode = "unknown"
    args = ""
    if env_path.exists():
        for raw in env_path.read_text(encoding="utf-8").splitlines():
            line = raw.strip()
            if not line or "=" not in line:
                continue
            key, value = line.split("=", 1)
            value = value.strip().strip('"').strip("'")
            if key == "PI5_SENSORS_MODE":
                mode = value or mode
            elif key == "PI5_SENSORS_ARGS":
                args = value
    return mode, args

while time.time() < deadline:
    service_proc = subprocess.run(
        ["bash", "-lc", "systemctl is-active " + shlex.quote(service_name)],
        check=False,
        capture_output=True,
        text=True,
    )
    topic_proc = subprocess.run(
        ["bash", "-lc", topic_command],
        check=False,
        capture_output=True,
        text=True,
    )
    node_proc = subprocess.run(
        ["bash", "-lc", node_command],
        check=False,
        capture_output=True,
        text=True,
    )

    nodes = [line.strip() for line in node_proc.stdout.splitlines() if line.strip()]
    topics = []
    for raw in topic_proc.stdout.splitlines():
        line = raw.strip()
        if not line:
            continue
        topics.append(line.split(" [", 1)[0].strip())

    mode_now, args_now = read_env()
    service_active = service_proc.stdout.strip() == "active"
    ready = (
        service_active
        and mode_now == desired_mode
        and all(node in nodes for node in present_nodes)
        and all(node not in nodes for node in absent_nodes)
        and all(topic in topics for topic in present_topics)
        and all(topic not in topics for topic in absent_topics)
    )
    last_payload = {{
        "mode": mode_now,
        "args": args_now,
        "service_active": service_active,
        "camera_active": "/camera/camera" in nodes or "/camera/depth_obstacle_cloud" in nodes,
        "nodes": nodes,
        "topics": topics,
        "ready": ready,
    }}
    if ready:
        print(json.dumps(last_payload, ensure_ascii=False))
        sys.exit(0)
    time.sleep(1.0)

print(json.dumps(last_payload, ensure_ascii=False))
sys.exit(1)
PY
""".strip()

    returncode, payload, output = _run_remote_json(remote_command, timeout=90)
    if payload is None:
        payload = {
            "mode": mode,
            "args": args,
            "service_active": False,
            "camera_active": False,
            "topics": [],
            "ready": False,
            "raw_output": output,
        }
    payload["ok"] = returncode == 0 and bool(payload.get("ready"))
    payload["host"] = cfg["host"]
    return payload


def _start_follow_process() -> dict:
    cfg = _config()
    log_name = f"person_follow_{time.strftime('%Y%m%d_%H%M%S')}.log"
    remote_log_path = str(Path(cfg["remote_log_dir"]) / log_name)
    pattern_q = shlex.quote(cfg["process_pattern"])
    log_q = shlex.quote(remote_log_path)
    run_script_q = shlex.quote(cfg["remote_run_script"])
    status_path_q = shlex.quote(cfg["status_path"])
    cmd_vel_topic_q = shlex.quote(cfg["cmd_vel_topic"])
    ros_domain_id_q = shlex.quote(cfg["ros_domain_id"])
    extra_args = cfg["extra_ros_args"].strip()

    remote_command = f"""
set -e
mkdir -p {shlex.quote(cfg["remote_log_dir"])}
pkill -INT -f {pattern_q} >/dev/null 2>&1 || true
sleep 1
pkill -TERM -f {pattern_q} >/dev/null 2>&1 || true
sleep 1
export ROS_DOMAIN_ID={ros_domain_id_q}
nohup setsid {run_script_q} --ros-args -p status_path:={status_path_q} -p cmd_vel_topic:={cmd_vel_topic_q} {extra_args} >{log_q} 2>&1 </dev/null &
PID=$!
sleep 1
if ! ps -p "$PID" >/dev/null 2>&1; then
  echo "__PID__=0"
  echo "__LOG__={remote_log_path}"
  exit 1
fi
echo "__PID__=$PID"
echo "__LOG__={remote_log_path}"
""".strip()

    returncode, output = _run_remote(remote_command, timeout=90)
    pid = None
    log_path = remote_log_path
    for raw_line in output.splitlines():
        line = raw_line.strip()
        if line.startswith("__PID__="):
            try:
                pid = int(line.split("=", 1)[1])
            except ValueError:
                pid = None
        elif line.startswith("__LOG__="):
            log_path = line.split("=", 1)[1].strip()

    return {
        "ok": returncode == 0 and isinstance(pid, int) and pid > 0,
        "pid": pid,
        "log_path": log_path,
        "status_path": cfg["status_path"],
        "stdout": output,
    }


def _stop_follow_process() -> dict:
    cfg = _config()
    pattern_q = shlex.quote(cfg["process_pattern"])
    status_path_literal = json.dumps(cfg["status_path"])
    cmd_vel_topic_q = shlex.quote(cfg["cmd_vel_topic"])
    zero_command_literal = json.dumps(
        _remote_ros_command(
            cfg,
            "timeout 5s ros2 topic pub --once "
            + cmd_vel_topic_q
            + " geometry_msgs/msg/Twist "
            + shlex.quote(
                "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
            )
            + " >/dev/null 2>&1 || true",
        )
    )

    remote_command = f"""
set -e
pkill -INT -f {pattern_q} >/dev/null 2>&1 || true
sleep 1
pkill -TERM -f {pattern_q} >/dev/null 2>&1 || true
sleep 1
pkill -KILL -f {pattern_q} >/dev/null 2>&1 || true
bash -lc {zero_command_literal}
python3 - <<'PY'
import json
from pathlib import Path

path = Path({status_path_literal})
path.parent.mkdir(parents=True, exist_ok=True)
path.write_text(
    json.dumps({{"active": False, "state": "stopped"}}, ensure_ascii=False, indent=2),
    encoding="utf-8",
)
print(path)
PY
""".strip()

    returncode, output = _run_remote(remote_command, timeout=45)
    return {
        "ok": returncode == 0,
        "status_path": cfg["status_path"],
        "stdout": output,
    }


def _follow_status_payload() -> dict:
    cfg = _config()
    status_path_literal = json.dumps(cfg["status_path"])
    pattern_literal = json.dumps(cfg["process_pattern"])
    remote_command = f"""
python3 - <<'PY'
import json
import shlex
import subprocess
from pathlib import Path

status_path = Path({status_path_literal})
data = {{}}
if status_path.exists():
    try:
        data = json.loads(status_path.read_text(encoding="utf-8"))
    except Exception:
        data = {{}}

proc = subprocess.run(
    ["bash", "-lc", "pgrep -af " + shlex.quote({pattern_literal})],
    check=False,
    capture_output=True,
    text=True,
)
processes = [line.strip() for line in proc.stdout.splitlines() if line.strip()]
data["active"] = bool(processes)
data["processes"] = processes
if processes:
    data.setdefault("state", "running")
else:
    state = str(data.get("state") or "").strip().lower()
    data["state"] = state if state in {"idle", "stopped"} else "idle"
print(json.dumps(data, ensure_ascii=False))
PY
""".strip()

    returncode, payload, output = _run_remote_json(remote_command, timeout=30)
    if returncode == 0 and payload is not None:
        return payload
    return {"active": False, "state": "unreachable" if returncode else "unknown", "raw_output": output}


def _start() -> int:
    cfg = _config()
    sensor = _set_sensor_mode("follow")
    if not sensor.get("ok"):
        return _print(
            {
                "ok": False,
                "action": "start",
                "host": cfg["host"],
                "error": "Failed to switch Pi5 sensors to follow mode",
                "sensor": sensor,
            }
        )

    started = _start_follow_process()
    payload = {
        "ok": bool(started.get("ok")),
        "action": "start",
        "host": cfg["host"],
        "pid": started.get("pid"),
        "log_path": started.get("log_path"),
        "status_path": started.get("status_path"),
        "sensor_mode": sensor.get("mode"),
        "sensor_service_active": bool(sensor.get("service_active")),
        "camera_active": bool(sensor.get("camera_active")),
        "sensor": sensor,
        "stdout": started.get("stdout", ""),
    }

    if not payload["ok"]:
        payload["sensor_revert"] = _set_sensor_mode("lidar_only")
    return _print(payload)


def _stop() -> int:
    cfg = _config()
    stopped = _stop_follow_process()
    sensor = _set_sensor_mode("lidar_only")
    return _print(
        {
            "ok": bool(stopped.get("ok")) and bool(sensor.get("ok")),
            "action": "stop",
            "host": cfg["host"],
            "status_path": stopped.get("status_path"),
            "sensor_mode": sensor.get("mode"),
            "sensor_service_active": bool(sensor.get("service_active")),
            "camera_active": bool(sensor.get("camera_active")),
            "sensor": sensor,
            "stdout": stopped.get("stdout", ""),
        }
    )


def _status() -> int:
    cfg = _config()
    payload = _follow_status_payload()
    sensor = _sensor_status()
    payload["ok"] = True
    payload["action"] = "status"
    payload["host"] = cfg["host"]
    payload["status_path"] = cfg["status_path"]
    payload["sensor_mode"] = sensor.get("mode")
    payload["sensor_service_active"] = bool(sensor.get("service_active"))
    payload["camera_active"] = bool(sensor.get("camera_active"))
    payload["sensor"] = sensor
    return _print(payload)


def main() -> int:
    parser = argparse.ArgumentParser(description="Manage the Pi5 person-follow process")
    parser.add_argument("action", choices=["start", "stop", "status"])
    args = parser.parse_args()

    if args.action == "start":
        return _start()
    if args.action == "stop":
        return _stop()
    return _status()


if __name__ == "__main__":
    sys.exit(main())
