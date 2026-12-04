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
# Pi; 0 leaves it out), OAKD_DEPS (default auto: pull the OAK-D dependencies CI compiled
# for this exact Containerfile/Cargo.lock, ghcr.io/...:cache-oakd-<key>, and compile only
# the robocar code; "build" compiles them here; or an image reference).
set -euo pipefail
cd "$(dirname "$0")/.."

IMAGE=${IMAGE:-localhost/robocar-ros2-rust}
PLATFORM=${PLATFORM:-linux/arm64}
BUILD_JOBS=${BUILD_JOBS:-$(nproc)}
WITH_OAKD=${WITH_OAKD:-1}
OAKD_DEPS=${OAKD_DEPS:-auto}
CACHE_IMAGE=${CACHE_IMAGE:-ghcr.io/ebeutz/fall-2026-fnal-project-team-1}
# The robocar runs rootful podman (see HARDWARE.md), so build into root's image store.
SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO="sudo"

resolve_oakd_deps() {
    [ "$WITH_OAKD" = 1 ] || { OAKD_DEPS=""; return; }
    case "$OAKD_DEPS" in
        build) OAKD_DEPS="" ;;
        auto)
            local ref
            ref="$CACHE_IMAGE:cache-oakd-$(scripts/oakd-deps-key.sh)"
            echo ">>> looking for prebuilt OAK-D dependencies: $ref"
            if $SUDO podman pull --platform "$PLATFORM" "$ref"; then
                OAKD_DEPS=$ref
            else
                echo ">>> none published for this Containerfile/Cargo.lock: compiling them here (hours)"
                OAKD_DEPS=""
            fi ;;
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
        --target "$target" \
        --tag "$IMAGE:$tag" \
        --file Containerfile .
}

case "${1:-all}" in all|runtime|oakd) resolve_oakd_deps ;; *) OAKD_DEPS="" ;; esac

case "${1:-all}" in
    all)       build dev dev; build runtime latest ;;
    dev)       build dev dev ;;
    runtime)   build runtime latest ;;
    ros-build) build ros-build ros-build ;;
    oakd)      build oakd-build oakd-build ;;
    *) echo "usage: $0 [all|dev|runtime|ros-build|oakd]" >&2; exit 2 ;;
esac
