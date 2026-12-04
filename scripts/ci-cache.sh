#!/usr/bin/env bash
# Provide a cached build stage for the CI workflow:
#
#   scripts/ci-cache.sh ros  <image>   ros-artifacts -> ROS_ARTIFACTS
#   scripts/ci-cache.sh oakd <image>   oakd-deps     -> OAKD_DEPS
#
# Pulls <image>:cache-<name>-<key> (scripts/cache-key.sh) if it was published before.
# Otherwise it builds the stage from what is cached below it, and with PUSH=true publishes
# it:
#   ros   needs ros-core (cache-roscore-<key>): pulled, or built and published first, so a
#         change to the interfaces does not rebuild ROS 2 itself
#   oakd  starts from the last oakd-deps image built with the same toolchain and DepthAI
#         version (cache-oakdseed-<key>, moved to every new build), so a dependency update
#         recompiles only what changed, not DepthAI-Core
# The reference is printed last and, in GitHub Actions, exported to later steps through
# $GITHUB_ENV, which scripts/ci-build.sh passes on as build arguments.
# REBUILD=true ignores published copies and builds everything from scratch.
set -euo pipefail
cd "$(dirname "$0")/.."
name=$1 image=$2
SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO="sudo"
REBUILD=${REBUILD:-false}

# export_ref VAR REF: set VAR for this script's builds and for later workflow steps.
export_ref() {
    export "$1=$2"
    [ -z "${GITHUB_ENV:-}" ] || echo "$1=$2" >> "$GITHUB_ENV"
}

pull() { [ "$REBUILD" != true ] && $SUDO podman pull -q "$1" >/dev/null; }

publish() {
    [ "${PUSH:-false}" = true ] || return 0
    local ref
    for ref in "$@"; do
        for attempt in 1 2 3; do
            $SUDO podman push "$ref" && break
            [ "$attempt" = 3 ] && { echo "could not publish $ref; continuing without it"; break; }
            sleep $((attempt * 30))
        done
    done
}

# stage NAME TARGET VAR WITH_OAKD: pull or build one cached stage, then export VAR.
stage() {
    local name=$1 target=$2 var=$3 with_oakd=$4 ref
    ref="$image:cache-$name-$(scripts/cache-key.sh "$name")"
    if pull "$ref"; then
        echo "using the cached $target stage: $ref"
    else
        echo "no cached $target stage for $ref: building it"
        case "$name" in
            ros) stage roscore ros-core ROS_CORE 0 ;;
            oakd)
                local seed
                seed="$image:cache-oakdseed-$(scripts/cache-key.sh oakdseed)"
                if pull "$seed"; then
                    echo "starting from the previous OAK-D dependencies: $seed"
                    export OAKD_SEED=$seed
                else
                    echo "no previous OAK-D dependencies for this toolchain: building from scratch"
                fi ;;
        esac
        scripts/ci-build.sh "$target" "$ref" "$with_oakd"
        if [ "$name" = oakd ]; then
            $SUDO podman tag "$ref" "$seed"
            publish "$ref" "$seed"
        else
            publish "$ref"
        fi
    fi
    export_ref "$var" "$ref"
    echo "$var=$ref"
}

case "$name" in
    ros)  stage ros  ros-artifacts ROS_ARTIFACTS 0 ;;
    oakd) stage oakd oakd-deps     OAKD_DEPS     1 ;;
    *) echo "usage: $0 ros|oakd <image>" >&2; exit 2 ;;
esac
