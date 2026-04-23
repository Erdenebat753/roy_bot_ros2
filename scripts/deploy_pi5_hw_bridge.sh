#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
OVERLAY_DIR="$ROOT_DIR/pi5_overlay"
REMOTE_HOST="${PI5_HOST:-pi5}"
REMOTE_USER="${PI5_USER:-pi5}"
REMOTE_WS="${PI5_WS:-/home/pi5/ros2_ws}"
REMOTE_PKG_DIR="$REMOTE_WS/src/pi3_hw_bridge"
PASSWORD="${PI5_PASSWORD:-}"

if [[ -z "$PASSWORD" ]]; then
  echo "Set PI5_PASSWORD before running this script." >&2
  exit 1
fi

for required in \
  "$ROOT_DIR/pi3_hw_bridge" \
  "$OVERLAY_DIR/run_pi5_hw_bridge.sh" \
  "$OVERLAY_DIR/pi5_hw_bridge.env" \
  "$OVERLAY_DIR/systemd/pi5-hw-bridge.service" \
  "$OVERLAY_DIR/bin/pi5-safe-shutdown" \
  "$OVERLAY_DIR/sudoers/pi5-safe-shutdown"
do
  if [[ ! -e "$required" ]]; then
    echo "Missing required path: $required" >&2
    exit 1
  fi
done

python3 - "$ROOT_DIR" "$OVERLAY_DIR" "$REMOTE_HOST" "$REMOTE_USER" "$REMOTE_WS" "$REMOTE_PKG_DIR" "$PASSWORD" <<'PY'
import pathlib
import sys

import pexpect

root_dir = pathlib.Path(sys.argv[1]).resolve()
overlay_dir = pathlib.Path(sys.argv[2]).resolve()
remote_host = sys.argv[3]
remote_user = sys.argv[4]
remote_ws = sys.argv[5]
remote_pkg_dir = sys.argv[6]
password = sys.argv[7]

files = [
    (
        overlay_dir / "run_pi5_hw_bridge.sh",
        f"{remote_user}@{remote_host}:{remote_ws}/run_pi5_hw_bridge.sh",
    ),
    (
        overlay_dir / "pi5_hw_bridge.env",
        f"{remote_user}@{remote_host}:{remote_ws}/pi5_hw_bridge.env",
    ),
    (
        overlay_dir / "systemd" / "pi5-hw-bridge.service",
        f"{remote_user}@{remote_host}:{remote_ws}/pi5-hw-bridge.service",
    ),
    (
        overlay_dir / "bin" / "pi5-safe-shutdown",
        f"{remote_user}@{remote_host}:{remote_ws}/pi5-safe-shutdown",
    ),
    (
        overlay_dir / "sudoers" / "pi5-safe-shutdown",
        f"{remote_user}@{remote_host}:{remote_ws}/pi5-safe-shutdown.sudoers",
    ),
]


def run_interactive(command: str, timeout: int = 120) -> str:
    child = pexpect.spawn(command, encoding="utf-8", timeout=timeout)
    first = child.expect(
        [
            r"Are you sure you want to continue connecting \(yes/no/\[fingerprint\]\)\?",
            r"[Pp]assword:",
            pexpect.EOF,
        ]
    )
    if first == 0:
        child.sendline("yes")
        second = child.expect([r"[Pp]assword:", pexpect.EOF])
        if second == 0:
            child.sendline(password)
    elif first == 1:
        child.sendline(password)
    child.expect(pexpect.EOF)
    return child.before


def run_remote_script(script: str, timeout: int = 120) -> str:
    child = pexpect.spawn(
        "ssh",
        ["-T", "-o", "StrictHostKeyChecking=no", f"{remote_user}@{remote_host}", "bash -s"],
        encoding="utf-8",
        timeout=timeout,
    )
    first = child.expect(
        [
            r"Are you sure you want to continue connecting \(yes/no/\[fingerprint\]\)\?",
            r"[Pp]assword:",
            pexpect.EOF,
        ]
    )
    if first == 0:
        child.sendline("yes")
        second = child.expect([r"[Pp]assword:", pexpect.EOF])
        if second == 0:
            child.sendline(password)
    elif first == 1:
        child.sendline(password)
    child.send(script)
    child.sendeof()
    child.expect(pexpect.EOF)
    return child.before


run_interactive(
    f"ssh -o StrictHostKeyChecking=no {remote_user}@{remote_host} "
    f"'mkdir -p {remote_ws}/src && rm -rf {remote_pkg_dir}'",
    timeout=60,
)

output = run_interactive(
    f"scp -o StrictHostKeyChecking=no -r {root_dir / 'pi3_hw_bridge'} {remote_user}@{remote_host}:{remote_pkg_dir}",
    timeout=300,
)
if output.strip():
    print(output, end="")

for src, dst in files:
    output = run_interactive(
        f"scp -o StrictHostKeyChecking=no {src} {dst}",
        timeout=120,
    )
    if output.strip():
        print(output, end="")

remote_script = f"""set -euo pipefail
chmod +x {remote_ws}/run_pi5_hw_bridge.sh
chmod +x {remote_ws}/pi5-safe-shutdown
set +u
source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
if [[ -f "$HOME/ros2_cyclone_env.sh" ]]; then
  source "$HOME/ros2_cyclone_env.sh" >/dev/null 2>&1
fi
set -u
cd {remote_ws}
colcon build --packages-select pi3_hw_bridge
echo {password!r} | sudo -S install -m 0755 {remote_ws}/pi5-safe-shutdown /usr/local/bin/pi5-safe-shutdown
echo {password!r} | sudo -S install -m 0440 {remote_ws}/pi5-safe-shutdown.sudoers /etc/sudoers.d/pi5-safe-shutdown
echo {password!r} | sudo -S install -m 0644 {remote_ws}/pi5-hw-bridge.service /etc/systemd/system/pi5-hw-bridge.service
echo {password!r} | sudo -S systemctl daemon-reload
echo {password!r} | sudo -S systemctl enable pi5-hw-bridge.service
echo {password!r} | sudo -S systemctl restart pi5-hw-bridge.service
sleep 4
systemctl status pi5-hw-bridge.service --no-pager -n 30
echo ---
source {remote_ws}/install/setup.bash >/dev/null 2>&1
ros2 node list | sort
echo ---
ros2 service list | grep pi3_hw_bridge || true
echo ---
ros2 topic list | egrep '^/(odom|imu/data|joint_states|battery_state|bumper/left_hit|bumper/center_hit|bumper/right_hit|bumper_front/scan|ultrasonic_front/scan)$' || true
"""

print(run_remote_script(remote_script, timeout=1800), end="")
PY
