#!/usr/bin/env bash
# Build one image target with rootful podman (used by .github/workflows/container.yml).
#   scripts/ci-build.sh <target> <image:tag> <with_oakd 0|1>
# OAKD_DEPS=<image> uses a prebuilt oakd-deps image (see scripts/ci-oakd-deps.sh).
set -euo pipefail
cd "$(dirname "$0")/.."
target=$1 tag=$2 with_oakd=$3
SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO="sudo"
repo_url="${GITHUB_SERVER_URL:-https://github.com}/${GITHUB_REPOSITORY:-ebeutz/fall-2026-fnal-project-team-1}"
start=$(date +%s)
$SUDO podman build \
    --platform linux/arm64 \
    --build-arg BUILD_JOBS="${BUILD_JOBS:-$(nproc)}" \
    --build-arg WITH_OAKD="$with_oakd" \
    ${OAKD_DEPS:+--build-arg OAKD_DEPS="$OAKD_DEPS"} \
    --target "$target" \
    --label org.opencontainers.image.source="$repo_url" \
    --label org.opencontainers.image.revision="${GITHUB_SHA:-$(git rev-parse HEAD 2>/dev/null || echo unknown)}" \
    --label org.opencontainers.image.description="Robocar ROS 2 Jazzy (Rust nodes) on Rocky Linux 10 arm64: $target, OAK-D=$with_oakd" \
    --tag "$tag" \
    --file Containerfile .
echo "built $tag in $(( ($(date +%s) - start) / 60 )) min"
$SUDO podman image ls "$tag"
