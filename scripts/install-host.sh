#!/usr/bin/env bash
# One-time host setup on the Pi (run with sudo):
#   * udev rules: /dev/robocar/{vesc,lidar,gps,gps_rtcm,joystick} symlinks and permissions
#     (generated from the same device table the container uses: `robocar-ports udev-rules`)
#   * /etc/robocar/{robocar.toml,fastdds.xml} (an existing robocar.toml is kept)
#   * /etc/sysctl.d/90-robocar.conf: socket buffers large enough for camera images over DDS
#   * bluetooth.service enabled and running (controller, Bluetooth speaker); a warning if
#     the Pi runs a sound server of its own, which would take the speaker
#   * /var/lib/robocar/{routes,music/<situation>,calibration,cache}: data that outlives the container
#   * Quadlet unit /etc/containers/systemd/robocar.container -> `systemctl start robocar`
#
# The unit runs $IMAGE:latest. For the prebuilt image from GitHub:
#   sudo IMAGE=ghcr.io/ebeutz/fall-2026-fnal-project-team-1 scripts/install-host.sh
# Without IMAGE, an installed unit keeps its image; a new one runs
# localhost/robocar-ros2-rust, the locally built image.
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

# Bluetooth: the controller, and a Bluetooth speaker. The container has no Bluetooth daemon
# of its own: its PipeWire uses the Pi's bluetoothd over D-Bus (/run/dbus in the unit).
if systemctl cat bluetooth.service >/dev/null 2>&1; then
    if ! systemctl is-active --quiet bluetooth.service; then
        systemctl enable --now bluetooth.service && echo "bluetooth.service enabled and started" \
            || echo "WARNING: could not start bluetooth.service (systemctl status bluetooth)" >&2
    fi
    echo "Bluetooth: bluetooth.service is $(systemctl is-active bluetooth.service 2>/dev/null || true)"
    if command -v rfkill >/dev/null && rfkill list bluetooth 2>/dev/null | grep -q 'Soft blocked: yes'; then
        echo "WARNING: Bluetooth is switched off (rfkill): sudo rfkill unblock bluetooth" >&2
    fi
else
    echo "WARNING: no bluetooth.service: install BlueZ (sudo apt install bluez) for the controller and a Bluetooth speaker" >&2
fi
# A desktop image runs its own sound server (PipeWire and WirePlumber) in the user's
# session. Its WirePlumber registers with the same bluetoothd and takes the Bluetooth
# speaker, and its PipeWire opens the sound cards the container's needs. (Root's are the
# container's own: rootful podman's processes show on the host.)
host_sound=$(ps -eo uid=,comm= | awk '$1 != 0 && $2 ~ /^(pipewire|wireplumber|pulseaudio)$/ {print $2}' | sort -u | tr '\n' ' ' | sed 's/ *$//' || true)
host_units=$(systemctl --global is-enabled pipewire.socket wireplumber.service pulseaudio.socket 2>/dev/null | grep -c '^enabled' || true)
if [ -n "$host_sound" ] || [ "${host_units:-0}" -gt 0 ]; then
    cat >&2 <<MSG
WARNING: this Pi runs a sound server of its own (${host_sound:-enabled for user sessions}).
  It competes with the container's PipeWire for the sound cards and the Bluetooth speaker:
  the speaker may connect to it and stay silent for the car. On the car, switch it off for
  every user and reboot:
    sudo systemctl --global mask pipewire.socket pipewire.service wireplumber.service pipewire-pulse.socket pipewire-pulse.service
    sudo reboot
  To undo it: the same command with unmask in place of mask.
MSG
fi

install -d /var/lib/robocar/routes /var/lib/robocar/cache /var/lib/robocar/calibration
for m in idle manual cruise caution stopped arrived; do install -d "/var/lib/robocar/music/$m"; done
echo "Data in /var/lib/robocar: put music in music/<situation>/ (idle, manual, cruise, caution, stopped, arrived)"

UNIT=/etc/containers/systemd/robocar.container
if [ -n "${IMAGE:-}" ]; then
    image="$IMAGE:latest"
else
    # Run again without IMAGE (for a new robocar.toml, say): keep the image the unit runs.
    image=$(sed -n 's|^Image=||p' "$UNIT" 2>/dev/null | head -n 1 || true)
    image=${image:-localhost/robocar-ros2-rust:latest}
fi
install -d /etc/containers/systemd
sed "s|^Image=.*|Image=$image|" "$REPO/deploy/robocar.container" > "$UNIT"
chmod 0644 "$UNIT"
echo "Quadlet unit installed, running $image"
systemctl daemon-reload
# Quadlet turns the file into robocar.service; it reports a file it cannot use only in the journal.
systemctl cat robocar.service >/dev/null 2>&1 \
    || echo "WARNING: systemd has no robocar.service: is podman 4.4 or newer installed? Check with: /usr/lib/systemd/system-generators/podman-system-generator --dryrun" >&2
cat <<MSG

Done. Next:
  sudo systemctl start robocar          # start now (Quadlet unit, restarts on failure)
  sudo journalctl -u robocar -f         # logs

Phone website: http://$(hostname -I 2>/dev/null | cut -d" " -f1):8000  (no password: anyone on the network can use it)
The unit starts at boot (WantedBy=multi-user.target in the Quadlet file).

Stop the old robocar_team1 container first (sudo podman stop robocar_team1): its drivers
can open the same serial ports (the lock on them only keeps other robocar programs out),
and what it publishes on /cmd_vel in ROS_DOMAIN_ID=1 drives the motor around the safety
governor.
MSG
