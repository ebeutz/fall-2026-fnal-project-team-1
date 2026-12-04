#!/usr/bin/env bash
# Push an image under its moving tag and a per-commit tag (used by the CI workflow).
#   scripts/ci-push.sh <image> <tag> <short-commit> [<version>]
# latest -> :latest, :latest-<commit>, :<version>; dev -> :dev, :dev-<commit>, :<version>-dev
set -euo pipefail
image=$1 tag=$2 short=$3 version=${4:-}
SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO="sudo"
tags=("$tag" "$tag-$short")
if [ -n "$version" ]; then
    if [ "$tag" = latest ]; then tags+=("$version"); else tags+=("$version-$tag"); fi
fi
for t in "${tags[@]}"; do
    [ "$t" = "$tag" ] || $SUDO podman tag "$image:$tag" "$image:$t"
    for attempt in 1 2 3; do
        $SUDO podman push "$image:$t" && break
        [ "$attempt" = 3 ] && exit 1
        echo "push failed; retrying in $((attempt * 15)) s"; sleep $((attempt * 15))
    done
    echo "pushed $image:$t"
done
