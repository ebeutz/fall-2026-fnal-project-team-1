#!/bin/bash
# Container entrypoint. The ROS 2 environment is set statically through ENV in the
# Containerfile (colcon's setup.bash needs python3, which this image does not contain),
# so there is nothing to source here.
set -e

# PipeWire's socket directory (the image has it, unless /run is a fresh tmpfs).
[ -z "${PIPEWIRE_RUNTIME_DIR:-}" ] || mkdir -p "$PIPEWIRE_RUNTIME_DIR" 2>/dev/null || true

if [ "${1:-}" = "robocar-bringup" ]; then
    echo "ROS_DISTRO=${ROS_DISTRO} ROS_DOMAIN_ID=${ROS_DOMAIN_ID} RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}"
    echo "Config: ${ROBOCAR_CONFIG:-/etc/robocar/robocar.toml}"
    robocar-ports list || true
    # The DDS profile asks for socket receive buffers that hold a camera frame; the kernel
    # caps them at net.core.rmem_max, which scripts/install-host.sh raises on the host.
    want=$(sed -n 's|.*<receiveBufferSize>\([0-9]*\)</receiveBufferSize>.*|\1|p' \
               "${FASTRTPS_DEFAULT_PROFILES_FILE:-/dev/null}" 2>/dev/null | head -n 1)
    have=$(cat /proc/sys/net/core/rmem_max 2>/dev/null || true)
    if [ -n "$want" ] && [ -n "$have" ] && [ "$have" -lt "$want" ]; then
        echo "WARNING: net.core.rmem_max is $have on this host, the DDS profile asks for $want:" \
             "camera images will reach the detector late or not at all." \
             "Run scripts/install-host.sh on the host (it writes /etc/sysctl.d/90-robocar.conf)."
    fi
    # A Bluetooth speaker is reached through the Pi's bluetoothd, on the host's system bus.
    if [ ! -S /run/dbus/system_bus_socket ]; then
        echo "NOTE: no D-Bus system bus in the container (the host's /run/dbus is not mounted):" \
             "no Bluetooth speaker, sound goes to the wired one."
    fi
    echo
fi

exec "$@"
