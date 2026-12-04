#!/usr/bin/env bash
# Print the cache key of the oakd-deps image (robocar-oakd's compiled dependencies:
# DepthAI-Core, OpenCV, FFmpeg, rclrs, ...). It changes only when something that goes into
# that image changes: the Containerfile up to the oakd-deps stage, the Cargo manifests and
# lockfile, the ROS 2 sources list or the custom interfaces. Code changes keep the key.
# CI publishes the image as ghcr.io/<repo>:cache-oakd-<key>.
set -euo pipefail
cd "$(dirname "$0")/.."
EPOCH=1   # bump to force a rebuild of the cached dependencies
{
    echo "epoch $EPOCH"
    sed '/^FROM \${OAKD_DEPS}/,$d' Containerfile
    find . -name Cargo.toml -not -path './target/*' | sort | xargs cat
    cat Cargo.lock
    find ros interfaces -type f | sort | xargs cat
} | sha256sum | cut -c1-16
