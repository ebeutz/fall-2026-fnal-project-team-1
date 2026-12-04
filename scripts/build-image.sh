#!/usr/bin/env bash
# Build the robocar images with podman.
#
#   scripts/build-image.sh            # dev + runtime images
#   scripts/build-image.sh runtime    # one target (ros-build | dev | runtime | oakd)
#   WITH_OAKD=0 scripts/build-image.sh  # without the OAK-D node (fast)
#
# On the Pi (arm64) this builds natively. On an x86_64 machine it cross-builds through
# qemu-user-static (install it first, e.g. `dnf install qemu-user-static`); that is
# several times slower than a native build.
#
# Environment: IMAGE (default localhost/robocar-ros2-rust), PLATFORM (default linux/arm64),
# BUILD_JOBS (default: number of CPUs; use 2 on a 4 GB Pi), WITH_OAKD (default 1: build
# the OAK-D node, which compiles DepthAI-Core + OpenCV from source and takes hours on a
# Pi; 0 leaves it out).
#
# Cached stages: ROS_ARTIFACTS (the ROS 2 build) and OAKD_DEPS (the OAK-D dependencies:
# DepthAI-Core, OpenCV, ...) each take
#   auto   (default) pull the copy CI published for these exact inputs,
#          $CACHE_IMAGE:cache-ros-<key> / cache-oakd-<key> (scripts/cache-key.sh), and
#          build only what is left; if there is none, build it here
#   build  always build it here (ROS: ~1 h on a Pi 5; OAK-D: hours)
#   <image reference>  use that image
set -euo pipefail
cd "$(dirname "$0")/.."

IMAGE=${IMAGE:-localhost/robocar-ros2-rust}
PLATFORM=${PLATFORM:-linux/arm64}
BUILD_JOBS=${BUILD_JOBS:-$(nproc)}
WITH_OAKD=${WITH_OAKD:-1}
OAKD_DEPS=${OAKD_DEPS:-auto}
ROS_ARTIFACTS=${ROS_ARTIFACTS:-auto}
CACHE_IMAGE=${CACHE_IMAGE:-ghcr.io/ebeutz/fall-2026-fnal-project-team-1}
# The robocar runs rootful podman (see HARDWARE.md), so build into root's image store.
SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO="sudo"

# resolve_cache <ros|oakd> <current value>: print the image to use, or nothing to build it.
resolve_cache() {
    local name=$1 value=$2 ref
    case "$value" in
        build) return ;;
        auto)
            ref="$CACHE_IMAGE:cache-$name-$(scripts/cache-key.sh "$name")"
            echo ">>> looking for the prebuilt $name stage: $ref" >&2
            if $SUDO podman pull --platform "$PLATFORM" "$ref" >&2; then
                echo "$ref"
            else
                echo ">>> none published for these inputs: building it here" >&2
            fi ;;
        *) echo "$value" ;;
    esac
}

build() {
    local target=$1 tag=$2
    echo ">>> building $target -> $IMAGE:$tag ($PLATFORM, $BUILD_JOBS jobs, WITH_OAKD=$WITH_OAKD)"
    $SUDO podman build \
        --platform "$PLATFORM" \
        --build-arg BUILD_JOBS="$BUILD_JOBS" \
        --build-arg WITH_OAKD="$WITH_OAKD" \
        ${OAKD_DEPS:+--build-arg OAKD_DEPS="$OAKD_DEPS"} \
        ${ROS_ARTIFACTS:+--build-arg ROS_ARTIFACTS="$ROS_ARTIFACTS"} \
        --target "$target" \
        --tag "$IMAGE:$tag" \
        --file Containerfile .
}

case "${1:-all}" in
    ros-build) ROS_ARTIFACTS="" ;;
    *)         ROS_ARTIFACTS=$(resolve_cache ros "$ROS_ARTIFACTS") ;;
esac
if [ "$WITH_OAKD" = 1 ] && [[ "${1:-all}" =~ ^(all|runtime|oakd)$ ]]; then
    OAKD_DEPS=$(resolve_cache oakd "$OAKD_DEPS")
else
    OAKD_DEPS=""
fi

case "${1:-all}" in
    all)       build dev dev; build runtime latest ;;
    dev)       build dev dev ;;
    runtime)   build runtime latest ;;
    ros-build) build ros-build ros-build ;;
    oakd)      build oakd-build oakd-build ;;
    *) echo "usage: $0 [all|dev|runtime|ros-build|oakd]" >&2; exit 2 ;;
esac
