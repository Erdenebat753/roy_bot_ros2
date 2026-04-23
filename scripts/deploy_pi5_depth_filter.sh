#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OVERLAY_DIR="$SCRIPT_DIR/../pi5_overlay/pi5_sensor_bringup"
REMOTE_HOST="${PI5_HOST:-pi5}"
REMOTE_USER="${PI5_USER:-pi5}"
REMOTE_WS="${PI5_WS:-/home/pi5/ros2_ws}"
REMOTE_PKG_DIR="$REMOTE_WS/src/pi5_sensor_bringup"
PASSWORD="${PI5_PASSWORD:-}"

if [[ -z "$PASSWORD" ]]; then
  echo "Set PI5_PASSWORD before running this script." >&2
  exit 1
fi

if [[ ! -d "$OVERLAY_DIR" ]]; then
  echo "Overlay directory not found: $OVERLAY_DIR" >&2
  exit 1
fi

python3 - "$OVERLAY_DIR" "$REMOTE_HOST" "$REMOTE_USER" "$REMOTE_WS" "$REMOTE_PKG_DIR" "$PASSWORD" <<'PY'
import pathlib
import sys

import pexpect

overlay_dir = pathlib.Path(sys.argv[1]).resolve()
remote_host = sys.argv[2]
remote_user = sys.argv[3]
remote_ws = sys.argv[4]
remote_pkg_dir = sys.argv[5]
password = sys.argv[6]

files = [
    (overlay_dir.parent / 'run_sensors.sh', f'{remote_user}@{remote_host}:{remote_ws}/run_sensors.sh'),
    (overlay_dir.parent / 'run_person_follow.sh', f'{remote_user}@{remote_host}:{remote_ws}/run_person_follow.sh'),
    (overlay_dir.parent / 'pi5_sensors.env', f'{remote_user}@{remote_host}:{remote_ws}/pi5_sensors.env'),
    (
        overlay_dir.parent / 'systemd' / 'pi5-sensors.service',
        f'{remote_user}@{remote_host}:{remote_ws}/pi5-sensors.service',
    ),
    (overlay_dir / 'package.xml', f'{remote_user}@{remote_host}:{remote_pkg_dir}/package.xml'),
    (overlay_dir / 'setup.py', f'{remote_user}@{remote_host}:{remote_pkg_dir}/setup.py'),
    (overlay_dir / 'resource' / 'pi5_sensor_bringup', f'{remote_user}@{remote_host}:{remote_pkg_dir}/resource/pi5_sensor_bringup'),
    (overlay_dir / 'launch' / 'sensors.launch.py', f'{remote_user}@{remote_host}:{remote_pkg_dir}/launch/sensors.launch.py'),
    (
        overlay_dir / 'pi5_sensor_bringup' / '__init__.py',
        f'{remote_user}@{remote_host}:{remote_pkg_dir}/pi5_sensor_bringup/__init__.py',
    ),
    (
        overlay_dir / 'pi5_sensor_bringup' / 'depth_obstacle_cloud.py',
        f'{remote_user}@{remote_host}:{remote_pkg_dir}/pi5_sensor_bringup/depth_obstacle_cloud.py',
    ),
    (
        overlay_dir / 'pi5_sensor_bringup' / 'person_follow_controller.py',
        f'{remote_user}@{remote_host}:{remote_pkg_dir}/pi5_sensor_bringup/person_follow_controller.py',
    ),
]


def run_interactive(command: str, timeout: int = 120) -> str:
    child = pexpect.spawn(command, encoding='utf-8', timeout=timeout)
    child.expect('password:')
    child.sendline(password)
    child.expect(pexpect.EOF)
    return child.before


run_interactive(
    f"ssh -o StrictHostKeyChecking=no {remote_user}@{remote_host} "
    f"'mkdir -p {remote_pkg_dir}/launch {remote_pkg_dir}/pi5_sensor_bringup {remote_pkg_dir}/resource {remote_ws}/systemd'",
    timeout=60,
)

for src, dst in files:
    output = run_interactive(
        f"scp -o StrictHostKeyChecking=no {src} {dst}",
        timeout=120,
    )
    if output.strip():
        print(output, end='')

run_interactive(
    f"ssh -o StrictHostKeyChecking=no {remote_user}@{remote_host} "
    f"'chmod +x {remote_ws}/run_sensors.sh {remote_ws}/run_person_follow.sh'",
    timeout=60,
)

print(run_interactive(
    f"ssh -o StrictHostKeyChecking=no {remote_user}@{remote_host} "
    f"'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1 && "
    f"source ~/ros2_cyclone_env.sh >/dev/null 2>&1 && "
    f"cd {remote_ws} && "
    f"colcon build --packages-select pi5_sensor_bringup'",
    timeout=1200,
), end='')

print(run_interactive(
    f"ssh -o StrictHostKeyChecking=no {remote_user}@{remote_host} "
    f"'echo {password} | sudo -S install -m 0644 {remote_ws}/pi5-sensors.service /etc/systemd/system/pi5-sensors.service && "
    f"echo {password} | sudo -S systemctl daemon-reload && "
    f"echo {password} | sudo -S systemctl restart pi5-sensors.service && "
    f"sleep 3 && "
    f"systemctl status pi5-sensors.service --no-pager -n 20 && "
    f"echo --- && "
    f"source /opt/ros/jazzy/setup.bash >/dev/null 2>&1 && "
    f"source ~/ros2_cyclone_env.sh >/dev/null 2>&1 && "
    f"ros2 node list && "
    f"echo --- && "
    f"ros2 topic list -t | grep -E \"^/(camera/(depth/obstacles|camera/camera/depth/color/points)|scan)\" || true'",
    timeout=300,
), end='')
PY
