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
# Cached stages (see the Containerfile): CI publishes the slow stages, each keyed on its own
# inputs (scripts/cache-key.sh), as $CACHE_IMAGE:cache-<name>-<key>. By default the build
# pulls the ones that match this checkout and compiles only what is left:
#   ROS_ARTIFACTS  the ROS 2 build with the custom interfaces (cache-ros-<key>); if there is
#                  none, ROS_CORE: ROS 2 without them (cache-roscore-<key>), so only the
#                  interfaces are built here
#   OAKD_DEPS      the OAK-D dependencies: DepthAI-Core, OpenCV, ... (cache-oakd-<key>); if
#                  there is none, OAKD_SEED: the last ones built with the same toolchain and
#                  DepthAI version (cache-oakdseed-<key>), so only what changed is recompiled
# Each takes: auto (the default, as above), build (build it here: ROS ~1 h on a Pi 5,
# OAK-D hours), or an image reference to use.
set -euo pipefail
cd "$(dirname "$0")/.."

IMAGE=${IMAGE:-localhost/robocar-ros2-rust}
PLATFORM=${PLATFORM:-linux/arm64}
BUILD_JOBS=${BUILD_JOBS:-$(nproc)}
WITH_OAKD=${WITH_OAKD:-1}
ROS_ARTIFACTS=${ROS_ARTIFACTS:-auto}
ROS_CORE=${ROS_CORE:-auto}
OAKD_DEPS=${OAKD_DEPS:-auto}
OAKD_SEED=${OAKD_SEED:-auto}
CACHE_IMAGE=${CACHE_IMAGE:-ghcr.io/ebeutz/fall-2026-fnal-project-team-1}
# The robocar runs rootful podman (see HARDWARE.md), so build into root's image store.
SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO="sudo"

# resolve_cache <roscore|ros|oakd|oakdseed> <value>: print the image to use, or nothing to
# build the stage here.
resolve_cache() {
    local name=$1 value=$2 ref
    case "$value" in
        build|none) return ;;
        auto)
            ref="$CACHE_IMAGE:cache-$name-$(scripts/cache-key.sh "$name")"
            echo ">>> looking for the prebuilt $name stage: $ref" >&2
            if $SUDO podman pull --platform "$PLATFORM" "$ref" >&2; then
                echo "$ref"
            else
                echo ">>> none published for these inputs" >&2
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
        ${ROS_CORE:+--build-arg ROS_CORE="$ROS_CORE"} \
        ${ROS_ARTIFACTS:+--build-arg ROS_ARTIFACTS="$ROS_ARTIFACTS"} \
        ${OAKD_DEPS:+--build-arg OAKD_DEPS="$OAKD_DEPS"} \
        ${OAKD_SEED:+--build-arg OAKD_SEED="$OAKD_SEED"} \
        --target "$target" \
        --tag "$IMAGE:$tag" \
        --file Containerfile .
}

target=${1:-all}
if [ "$target" = ros-build ]; then
    ROS_ARTIFACTS=""
else
    ROS_ARTIFACTS=$(resolve_cache ros "$ROS_ARTIFACTS")
fi
# ROS_CORE is only used when ROS_ARTIFACTS is built here.
if [ -z "$ROS_ARTIFACTS" ]; then ROS_CORE=$(resolve_cache roscore "$ROS_CORE"); else ROS_CORE=""; fi
if [ "$WITH_OAKD" = 1 ] && [[ "$target" =~ ^(all|runtime|oakd)$ ]]; then
    OAKD_DEPS=$(resolve_cache oakd "$OAKD_DEPS")
    if [ -z "$OAKD_DEPS" ]; then OAKD_SEED=$(resolve_cache oakdseed "$OAKD_SEED"); else OAKD_SEED=""; fi
else
    OAKD_DEPS="" OAKD_SEED=""
fi

case "${1:-all}" in
    all)       build dev dev; build runtime latest ;;
    dev)       build dev dev ;;
    runtime)   build runtime latest ;;
    ros-build) build ros-build ros-build ;;
    oakd)      build oakd-build oakd-build ;;
    *) echo "usage: $0 [all|dev|runtime|ros-build|oakd]" >&2; exit 2 ;;
esac
