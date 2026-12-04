#!/usr/bin/env bash
# Build one image target with rootful podman (used by .github/workflows/container.yml).
#   scripts/ci-build.sh <target> <image:tag> <with_oakd 0|1>
# ROS_CORE, ROS_ARTIFACTS, OAKD_DEPS and OAKD_SEED name cached stages to build on
# (see scripts/ci-cache.sh).
set -euo pipefail
cd "$(dirname "$0")/.."
target=$1 tag=$2 with_oakd=$3
SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO="sudo"
repo_url="${GITHUB_SERVER_URL:-https://github.com}/${GITHUB_REPOSITORY:-ebeutz/fall-2026-fnal-project-team-1}"
start=$(date +%s)
log="${RUNNER_TEMP:-/tmp}/podman-build-$target-$(date +%s).log"

# On failure in GitHub Actions, report the end of the log as error annotations: they are
# shown on the run page and readable through the checks API, unlike the raw log.
annotate_failure() {
    [ -n "${GITHUB_ACTIONS:-}" ] || return 0
    esc() { cut -c1-300 | sed -e 's/%/%25/g' | awk 'BEGIN{ORS="%0A"} {gsub(/\r/, ""); print}'; }
    echo "::error title=$target build: error lines::$(grep -aE 'error|Error|ERROR|failed|FAILED|panicked|Killed|No space' "$log" | grep -av '^\s*Compiling' | tail -n 40 | esc)"
    echo "::error title=$target build: end of log::$(tail -n 60 "$log" | esc)"
}

set +e
$SUDO podman build \
    --platform linux/arm64 \
    --build-arg BUILD_JOBS="${BUILD_JOBS:-$(nproc)}" \
    --build-arg WITH_OAKD="$with_oakd" \
    ${ROS_CORE:+--build-arg ROS_CORE="$ROS_CORE"} \
    ${ROS_ARTIFACTS:+--build-arg ROS_ARTIFACTS="$ROS_ARTIFACTS"} \
    ${OAKD_DEPS:+--build-arg OAKD_DEPS="$OAKD_DEPS"} \
    ${OAKD_SEED:+--build-arg OAKD_SEED="$OAKD_SEED"} \
    --target "$target" \
    --label org.opencontainers.image.source="$repo_url" \
    --label org.opencontainers.image.revision="${GITHUB_SHA:-$(git rev-parse HEAD 2>/dev/null || echo unknown)}" \
    --label org.opencontainers.image.description="Robocar ROS 2 Jazzy (Rust nodes) on Rocky Linux 10 arm64: $target, OAK-D=$with_oakd" \
    --tag "$tag" \
    --file Containerfile . 2>&1 | tee "$log"
status=${PIPESTATUS[0]}
set -e
if [ "$status" -ne 0 ]; then
    annotate_failure
    exit "$status"
fi
echo "built $tag in $(( ($(date +%s) - start) / 60 )) min"
$SUDO podman image ls "$tag"
