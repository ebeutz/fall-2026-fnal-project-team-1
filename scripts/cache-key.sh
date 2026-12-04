#!/usr/bin/env bash
# Print the cache key of one of the cached build stages:
#
#   scripts/cache-key.sh ros    ros-artifacts: the ROS 2 Jazzy build (/opt/ros, runtime tree)
#   scripts/cache-key.sh oakd   oakd-deps: robocar-oakd's compiled dependencies
#                               (DepthAI-Core, OpenCV, FFmpeg, rclrs, ...)
#
# A key is a hash of what goes into that stage, so it changes only when the stage would:
#   ros   the Containerfile up to the ros-artifacts stage, the ROS sources list
#         (ros/*.repos) and the custom interfaces
#   oakd  the Containerfile up to the oakd-deps stage, the same ROS inputs, every
#         Cargo.toml and Cargo.lock (not the .rs sources)
# CI publishes the stages as ghcr.io/<repo>:cache-<name>-<key> and reuses them.
set -euo pipefail
cd "$(dirname "$0")/.."
# Bump to force a rebuild of that cache (e.g. after a Rocky/EPEL library soname change,
# which the image's ldd checks report as "not found").
EPOCH_ROS=1
EPOCH_OAKD=1

ros_inputs() { find ros interfaces -type f | sort | xargs cat; }

case "${1:-}" in
    ros)
        { echo "epoch $EPOCH_ROS"
          sed '/^FROM \${ROS_ARTIFACTS}/,$d' Containerfile
          ros_inputs; } ;;
    oakd)
        { echo "epoch $EPOCH_OAKD"
          sed '/^FROM \${OAKD_DEPS}/,$d' Containerfile
          ros_inputs
          find . -name Cargo.toml -not -path './target/*' | sort | xargs cat
          cat Cargo.lock; } ;;
    *) echo "usage: $0 ros|oakd" >&2; exit 2 ;;
esac | sha256sum | cut -c1-16
