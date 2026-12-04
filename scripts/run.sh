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
# --network host is needed for DDS discovery on ROS_DOMAIN_ID=1, and serves the phone
# website on port 8000.
#
# Data: $DATA_DIR (default /var/lib/robocar) holds routes/, music/<situation>/, the camera
# calibration and the GPU kernel cache, and survives the container. The website password
# is $CAR_TOKEN, else $CONFIG_DIR/web-token, else $DATA_DIR/web-token (generated here on
# first use).
set -euo pipefail
REPO=$(cd "$(dirname "$0")/.." && pwd)
# The image: $IMAGE, else the one the installed unit runs (scripts/install-host.sh), else
# the locally built one.
if [ -z "${IMAGE:-}" ]; then
    IMAGE=$(sed -n 's|^Image=\(.*\):latest$|\1|p' /etc/containers/systemd/robocar.container 2>/dev/null | head -n 1 || true)
fi
IMAGE=${IMAGE:-localhost/robocar-ros2-rust}
CONFIG_DIR=${CONFIG_DIR:-$([ -f /etc/robocar/robocar.toml ] && echo /etc/robocar || echo "$REPO/config")}
DATA_DIR=${DATA_DIR:-/var/lib/robocar}
SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO="sudo"
TTY=(); [ -t 0 ] && TTY=(-it)

if [ ! -d "$DATA_DIR/routes" ]; then
    $SUDO mkdir -p "$DATA_DIR/routes" "$DATA_DIR/cache"
    for m in idle manual cruise caution stopped arrived; do $SUDO mkdir -p "$DATA_DIR/music/$m"; done
fi
TOKEN_ENV=()
if [ -n "${CAR_TOKEN:-}" ]; then
    TOKEN_ENV=(-e "CAR_TOKEN=$CAR_TOKEN")   # explicit: sudo drops the environment
elif [ ! -f "$CONFIG_DIR/web-token" ] && ! $SUDO test -f "$DATA_DIR/web-token"; then
    head -c 18 /dev/urandom | base64 | tr -d "/+=" | $SUDO tee "$DATA_DIR/web-token" >/dev/null
    $SUDO chmod 600 "$DATA_DIR/web-token"
    echo "Website password (user 'car') generated in $DATA_DIR/web-token: $($SUDO cat "$DATA_DIR/web-token")" >&2
fi

COMMON=(
    --rm --privileged --network host
    -v /dev:/dev
    -v "$CONFIG_DIR":/etc/robocar:ro
    -v "$DATA_DIR":/var/lib/robocar
    "${TOKEN_ENV[@]}"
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
        sed -n '2,20p' "$0" >&2; exit 2 ;;
esac
