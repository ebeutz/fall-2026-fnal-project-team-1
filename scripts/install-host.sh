#!/usr/bin/env bash
# One-time host setup on the Pi (run with sudo):
#   * udev rules: /dev/robocar/{vesc,lidar,gps,gps_rtcm,joystick} symlinks and permissions
#     (generated from the same device table the container uses: `robocar-ports udev-rules`)
#   * /etc/robocar/{robocar.toml,fastdds.xml} (an existing robocar.toml is kept)
#   * /etc/sysctl.d/90-robocar.conf: socket buffers large enough for camera images over DDS
#   * /etc/robocar/web-token: a random password for the phone website (kept if present)
#   * /var/lib/robocar/{routes,music/<situation>,calibration,cache}: data that outlives the container
#   * Quadlet unit /etc/containers/systemd/robocar.container -> `systemctl start robocar`
#
# The unit runs $IMAGE:latest (default localhost/robocar-ros2-rust, the locally built
# image). For the prebuilt image from GitHub:
#   sudo IMAGE=ghcr.io/ebeutz/fall-2026-fnal-project-team-1 scripts/install-host.sh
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
    if [ -f /etc/robocar/robocar.toml ] && ! cmp -s "$REPO/config/robocar.toml" /etc/robocar/robocar.toml; then
        backup=/etc/robocar/robocar.toml.$(date +%Y%m%d-%H%M%S)
        cp -p /etc/robocar/robocar.toml "$backup"
        echo "previous robocar.toml saved as $backup: copy your calibration values from it"
    fi
    install -m 0644 "$REPO/config/robocar.toml" /etc/robocar/robocar.toml
fi
install -m 0644 "$REPO/config/fastdds.xml" /etc/robocar/fastdds.xml
# The profile asks for socket receive buffers that hold a camera frame (see the file); the
# kernel grants at most net.core.rmem_max. Never lower a limit that is already higher.
rmem=$(sed -n 's|.*<receiveBufferSize>\([0-9]*\)</receiveBufferSize>.*|\1|p' "$REPO/config/fastdds.xml" | head -n 1)
if [ -n "$rmem" ] && [ "$(sysctl -n net.core.rmem_max)" -lt "$rmem" ]; then
    install -d /etc/sysctl.d
    printf '%s\n' "# Written by scripts/install-host.sh: room for a camera frame in the DDS" \
        "# sockets (receiveBufferSize in /etc/robocar/fastdds.xml)." \
        "net.core.rmem_max = $rmem" > /etc/sysctl.d/90-robocar.conf
    sysctl -q -p /etc/sysctl.d/90-robocar.conf
    echo "net.core.rmem_max raised to $rmem (/etc/sysctl.d/90-robocar.conf)"
fi
if [ ! -s /etc/robocar/web-token ]; then
    head -c 18 /dev/urandom | base64 | tr -d "/+=" > /etc/robocar/web-token
    echo "Website password generated in /etc/robocar/web-token"
fi
chmod 0600 /etc/robocar/web-token

install -d /var/lib/robocar/routes /var/lib/robocar/cache /var/lib/robocar/calibration
for m in idle manual cruise caution stopped arrived; do install -d "/var/lib/robocar/music/$m"; done
echo "Data in /var/lib/robocar: put music in music/<situation>/ (idle, manual, cruise, caution, stopped, arrived)"

IMAGE=${IMAGE:-localhost/robocar-ros2-rust}
install -d /etc/containers/systemd
sed "s|^Image=.*|Image=$IMAGE:latest|" "$REPO/deploy/robocar.container" \
    > /etc/containers/systemd/robocar.container
chmod 0644 /etc/containers/systemd/robocar.container
echo "Quadlet unit installed, running $IMAGE:latest"
systemctl daemon-reload
cat <<MSG

Done. Next:
  sudo systemctl start robocar          # start now (Quadlet unit, restarts on failure)
  sudo journalctl -u robocar -f         # logs

Phone website: http://$(hostname -I 2>/dev/null | cut -d" " -f1):8000  (user: car, password: sudo cat /etc/robocar/web-token)
The unit starts at boot (WantedBy=multi-user.target in the Quadlet file).

Only one process can own each serial port: stop any driver for the same devices in the
robocar_team1 container first, or this container's nodes will report the port as busy and
keep retrying.
MSG
