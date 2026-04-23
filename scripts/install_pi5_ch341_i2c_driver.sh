#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OVERLAY_DIR="$SCRIPT_DIR/../pi5_overlay"
REMOTE_HOST="${PI5_HOST:-pi5}"
REMOTE_USER="${PI5_USER:-pi5}"
REMOTE_WS="${PI5_WS:-/home/pi5/ros2_ws}"
REMOTE_CFG_DIR="$REMOTE_WS/ch341_config"
PASSWORD="${PI5_PASSWORD:-}"

if [[ -z "$PASSWORD" ]]; then
  echo "Set PI5_PASSWORD before running this script." >&2
  exit 1
fi

for required in \
  "$OVERLAY_DIR/modules-load.d/ch341-i2c.conf" \
  "$OVERLAY_DIR/udev/98-ch341-usb-power.rules" \
  "$OVERLAY_DIR/udev/99-ch341-i2c.rules"
do
  if [[ ! -f "$required" ]]; then
    echo "Missing required file: $required" >&2
    exit 1
  fi
done

python3 - "$OVERLAY_DIR" "$REMOTE_HOST" "$REMOTE_USER" "$REMOTE_WS" "$REMOTE_CFG_DIR" "$PASSWORD" <<'PY'
import pathlib
import sys

import pexpect

overlay_dir = pathlib.Path(sys.argv[1]).resolve()
remote_host = sys.argv[2]
remote_user = sys.argv[3]
remote_ws = sys.argv[4]
remote_cfg_dir = sys.argv[5]
password = sys.argv[6]

files = [
    (
        overlay_dir / "modules-load.d" / "ch341-i2c.conf",
        f"{remote_user}@{remote_host}:{remote_cfg_dir}/ch341-i2c.conf",
    ),
    (
        overlay_dir / "udev" / "98-ch341-usb-power.rules",
        f"{remote_user}@{remote_host}:{remote_cfg_dir}/98-ch341-usb-power.rules",
    ),
    (
        overlay_dir / "udev" / "99-ch341-i2c.rules",
        f"{remote_user}@{remote_host}:{remote_cfg_dir}/99-ch341-i2c.rules",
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
    f"'mkdir -p {remote_cfg_dir} {remote_ws}'",
    timeout=60,
)

for src, dst in files:
    output = run_interactive(
        f"scp -o StrictHostKeyChecking=no {src} {dst}",
        timeout=120,
    )
    if output.strip():
        print(output, end="")

remote_script = f"""set -euo pipefail
export DEBIAN_FRONTEND=noninteractive
DRIVER_DIR="$HOME/ch341_multi_driver"
if [[ ! -d "$DRIVER_DIR/.git" ]]; then
  rm -rf "$DRIVER_DIR"
  git clone https://github.com/frank-zago/ch341-i2c-spi-gpio.git "$DRIVER_DIR"
else
  git -C "$DRIVER_DIR" pull --ff-only
fi

python3 - <<'PY2'
from pathlib import Path

path = Path.home() / "ch341_multi_driver" / "i2c-ch341.c"
text = path.read_text(encoding="utf-8")
old = "ch341_i2c->i2c_buf[1] = CH341_CMD_I2C_STM_SET | CH341_I2C_100KHZ;"
new = "ch341_i2c->i2c_buf[1] = CH341_CMD_I2C_STM_SET | CH341_I2C_20KHZ;"
if new not in text:
    if old not in text:
        raise SystemExit("CH341 I2C speed line not found")
    text = text.replace(old, new, 1)
    path.write_text(text, encoding="utf-8")
print("Configured CH341 I2C driver for 20kHz bus speed")
PY2

echo {password!r} | sudo -S apt-get update
echo {password!r} | sudo -S apt-get install -y dkms build-essential git linux-headers-$(uname -r) i2c-tools
echo {password!r} | sudo -S bash -lc 'cd "$0" && make install' "$DRIVER_DIR"
echo {password!r} | sudo -S install -m 0644 {remote_cfg_dir}/ch341-i2c.conf /etc/modules-load.d/ch341-i2c.conf
echo {password!r} | sudo -S install -m 0644 {remote_cfg_dir}/98-ch341-usb-power.rules /etc/udev/rules.d/98-ch341-usb-power.rules
echo {password!r} | sudo -S install -m 0644 {remote_cfg_dir}/99-ch341-i2c.rules /etc/udev/rules.d/99-ch341-i2c.rules
echo {password!r} | sudo -S modprobe -r i2c_ch341 2>/dev/null || true
echo {password!r} | sudo -S modprobe -r ch341_core 2>/dev/null || true
echo {password!r} | sudo -S modprobe i2c-dev
echo {password!r} | sudo -S modprobe ch341-core
echo {password!r} | sudo -S modprobe i2c-ch341
echo {password!r} | sudo -S udevadm control --reload-rules
echo {password!r} | sudo -S udevadm trigger --subsystem-match=i2c-dev
sleep 2

BUS="$(python3 - <<'PY2'
from pathlib import Path

for name_path in sorted(Path('/sys/class/i2c-dev').glob('i2c-*/name')):
    try:
        name = name_path.read_text(encoding='utf-8').strip()
    except OSError:
        continue
    if 'CH341 I2C USB' not in name:
        continue
    print(name_path.parent.name.split('-', 1)[1])
    break
PY2
)"

printf '== i2c devices ==\\n'
ls -l /dev/i2c* 2>/dev/null || true
printf '\\n== i2cdetect -l ==\\n'
i2cdetect -l || true
if [[ -n "$BUS" ]]; then
  printf '\\n== scan bus %s ==\\n' "$BUS"
  echo {password!r} | sudo -S i2cdetect -y "$BUS" || true
  printf '\\n== permission test ==\\n'
  python3 - "$BUS" <<'PY2'
import os
import sys

bus = sys.argv[1]
path = f"/dev/i2c-{{bus}}"
fd = os.open(path, os.O_RDWR)
os.close(fd)
print(f"opened {{path}} as user")
PY2
fi
"""

print(run_remote_script(remote_script, timeout=1800), end="")
PY
