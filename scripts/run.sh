#!/usr/bin/env bash
# Run the robocar container with podman.
#
#   scripts/run.sh               start all nodes (robocar-bringup) in the foreground
#   scripts/run.sh ports [args]  run robocar-ports (default: list devices)
#   scripts/run.sh probe         check every device answers with the expected protocol
#   scripts/run.sh dev           interactive Rust development shell, repo at /workspace
#   scripts/run.sh shell         interactive shell in the runtime image
#
# Hardware access: the host's /dev is bind-mounted live (-v /dev:/dev) instead of
# podman's snapshot, so devices plugged in after start (a replugged lidar, the Bluetooth
# controller reconnecting, the OAK-D re-enumerating when depthai boots it) appear in the
# container without mknod or a restart. --privileged lets the container open them.
# --network host is needed for DDS discovery on ROS_DOMAIN_ID=1.
set -euo pipefail
REPO=$(cd "$(dirname "$0")/.." && pwd)
IMAGE=${IMAGE:-localhost/robocar-ros2-rust}
CONFIG_DIR=${CONFIG_DIR:-$([ -f /etc/robocar/robocar.toml ] && echo /etc/robocar || echo "$REPO/config")}
SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO="sudo"
TTY=(); [ -t 0 ] && TTY=(-it)

COMMON=(
    --rm --privileged --network host
    -v /dev:/dev
    -v "$CONFIG_DIR":/etc/robocar:ro
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-1}"
    -e RUST_LOG="${RUST_LOG:-info}"
)

cmd=${1:-up}; shift || true
case "$cmd" in
    up)
        exec $SUDO podman run "${COMMON[@]}" "${TTY[@]}" --name robocar_rust "$IMAGE:latest" \
            robocar-bringup --config /etc/robocar/robocar.toml "$@" ;;
    ports)
        exec $SUDO podman run "${COMMON[@]}" "${TTY[@]}" "$IMAGE:latest" robocar-ports "$@" ;;
    probe)
        exec $SUDO podman run "${COMMON[@]}" "${TTY[@]}" "$IMAGE:latest" robocar-ports probe "$@" ;;
    dev)
        exec $SUDO podman run "${COMMON[@]}" -it --name robocar_rust_dev \
            -v "$REPO":/workspace -v robocar-cargo-registry:/root/.cargo/registry \
            "$IMAGE:dev" "${@:-bash}" ;;
    shell)
        exec $SUDO podman run "${COMMON[@]}" -it "$IMAGE:latest" bash ;;
    *)
        sed -n '2,15p' "$0" >&2; exit 2 ;;
esac
