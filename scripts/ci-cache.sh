#!/usr/bin/env bash
# Provide a cached build stage for the CI workflow:
#
#   scripts/ci-cache.sh ros  <image>   ros-artifacts -> ROS_ARTIFACTS
#   scripts/ci-cache.sh oakd <image>   oakd-deps     -> OAKD_DEPS (needs ROS_ARTIFACTS set)
#
# Pulls <image>:cache-<name>-<key> if it was published before; otherwise builds the stage
# and, when PUSH=true, publishes it. The reference is printed last and, in GitHub Actions,
# exported to later steps as ROS_ARTIFACTS / OAKD_DEPS through $GITHUB_ENV, which
# scripts/ci-build.sh passes on as build arguments. REBUILD=true ignores a published copy.
set -euo pipefail
cd "$(dirname "$0")/.."
name=$1 image=$2
case "$name" in
    ros)  target=ros-artifacts var=ROS_ARTIFACTS with_oakd=0 what="ROS 2 build" ;;
    oakd) target=oakd-deps     var=OAKD_DEPS     with_oakd=1 what="OAK-D dependencies" ;;
    *) echo "usage: $0 ros|oakd <image>" >&2; exit 2 ;;
esac
SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO="sudo"
ref="$image:cache-$name-$(scripts/cache-key.sh "$name")"

if [ "${REBUILD:-false}" != true ] && $SUDO podman pull -q "$ref"; then
    echo "using the cached $what: $ref"
else
    echo "no cached $what for $ref: building it"
    scripts/ci-build.sh "$target" "$ref" "$with_oakd"
    if [ "${PUSH:-false}" = true ]; then
        for attempt in 1 2 3; do
            $SUDO podman push "$ref" && break
            [ "$attempt" = 3 ] && { echo "could not publish $ref; continuing without it"; break; }
            sleep $((attempt * 30))
        done
    fi
fi
echo "$ref"
[ -z "${GITHUB_ENV:-}" ] || echo "$var=$ref" >> "$GITHUB_ENV"
