#!/usr/bin/env bash
# One-time host setup on the Pi (run with sudo):
#   * udev rules: /dev/robocar/{vesc,lidar,gps,gps_rtcm,joystick} symlinks and permissions
#     (generated from the same device table the container uses: `robocar-ports udev-rules`)
#   * /etc/robocar/{robocar.toml,fastdds.xml} (an existing robocar.toml is kept)
#   * Quadlet unit /etc/containers/systemd/robocar.container -> `systemctl start robocar`
set -euo pipefail
[ "$(id -u)" -eq 0 ] || { echo "run as root: sudo $0" >&2; exit 1; }
REPO=$(cd "$(dirname "$0")/.." && pwd)

install -D -m 0644 "$REPO/udev/99-robocar.rules" /etc/udev/rules.d/99-robocar.rules
udevadm control --reload-rules
udevadm trigger --subsystem-match=tty --subsystem-match=input --subsystem-match=usb
echo "udev rules installed:"; ls -l /dev/robocar/ 2>/dev/null || echo "  (no devices matched yet)"

install -d /etc/robocar
if [ -f /etc/robocar/robocar.toml ] && [ "${1:-}" != "--force" ]; then
    echo "/etc/robocar/robocar.toml exists; kept (use --force to overwrite)"
else
    install -m 0644 "$REPO/config/robocar.toml" /etc/robocar/robocar.toml
fi
install -m 0644 "$REPO/config/fastdds.xml" /etc/robocar/fastdds.xml

install -D -m 0644 "$REPO/deploy/robocar.container" /etc/containers/systemd/robocar.container
systemctl daemon-reload
cat <<MSG

Done. Next:
  sudo systemctl start robocar          # start now (Quadlet unit, restarts on failure)
  sudo journalctl -u robocar -f         # logs
The unit starts at boot (WantedBy=multi-user.target in the Quadlet file).

Only one process can own each serial port: stop any driver for the same devices in the
robocar_team1 container first, or this container's nodes will report the port as busy and
keep retrying.
MSG
