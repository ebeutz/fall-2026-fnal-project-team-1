#!/usr/bin/env bash
# Run the workspace's tests in the dev image (used by .github/workflows/container.yml).
#   scripts/ci-test.sh <dev image:tag>
# The image build only compiles the nodes (`cargo build --release`); this runs their unit
# tests, robocar-bringup's process tests and the simulator's tests (robocar_sim is not a
# default member, so it is named), none of which needs hardware. The checkout is
# mounted at /workspace; the build goes to a directory inside the container, so nothing
# is left in the checkout (it is the build context of the next image).
set -euo pipefail
img=$1
REPO=$(cd "$(dirname "$0")/.." && pwd)
SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO="sudo"
$SUDO podman run --rm --network host -e ROS_DOMAIN_ID=93 \
    -v "$REPO":/workspace -e CARGO_TARGET_DIR=/tmp/target \
    "$img" sh -c 'cargo test --locked && cargo test --locked -p robocar_sim'
echo "tests passed: $img"
