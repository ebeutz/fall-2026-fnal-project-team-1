#!/usr/bin/env bash
# Provide the oakd-deps image for the OAK-D build (used by the CI workflow): pull
# <image>:cache-oakd-<key> if it was published before, else build it (hours) and publish
# it when PUSH=true. The image reference to use as --build-arg OAKD_DEPS is printed last
# and, in GitHub Actions, written to $GITHUB_OUTPUT as `ref`.
#   scripts/ci-oakd-deps.sh <image>
# REBUILD=true ignores a published copy.
set -euo pipefail
cd "$(dirname "$0")/.."
image=$1
SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO="sudo"
key=$(scripts/oakd-deps-key.sh)
ref="$image:cache-oakd-$key"
if [ "${REBUILD:-false}" != true ] && $SUDO podman pull -q "$ref"; then
    echo "using cached OAK-D dependencies $ref"
else
    echo "no cached OAK-D dependencies for key $key: building them (hours)"
    scripts/ci-build.sh oakd-deps "$ref" 1
    if [ "${PUSH:-false}" = true ]; then
        for attempt in 1 2 3; do
            $SUDO podman push "$ref" && break
            [ "$attempt" = 3 ] && { echo "could not publish $ref; continuing without it"; break; }
            sleep $((attempt * 30))
        done
    fi
fi
echo "$ref"
[ -z "${GITHUB_OUTPUT:-}" ] || echo "ref=$ref" >> "$GITHUB_OUTPUT"
