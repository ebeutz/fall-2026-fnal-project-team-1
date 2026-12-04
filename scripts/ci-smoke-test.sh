#!/usr/bin/env bash
# Smoke-test a runtime image without hardware (used by .github/workflows/container.yml).
#   scripts/ci-smoke-test.sh <image:tag> <with_oakd 0|1>
# Checks: no Python, the tools run, bringup starts every node (each waits for its device),
# and robocar-oakd is present (and starts) exactly when expected.
set -euo pipefail
img=$1 with_oakd=$2
SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO="sudo"
run() { $SUDO podman run --rm --network host -e ROS_DOMAIN_ID=93 --entrypoint bash "$img" -c "$1"; }
fail() { echo "FAIL: $*" >&2; exit 1; }

echo "--- no Python in the image"
run '! rpm -q python3 python3-libs' || fail "python3 is installed"

echo "--- robocar-ports"
run 'robocar-ports --no-config list'
run 'robocar-ports udev-rules' | grep -q 'robocar/vesc' || fail "udev rules"

echo "--- robocar-bringup (10 s, no devices)"
out=$(run 'timeout -s INT 10 robocar-bringup --config /etc/robocar/robocar.toml 2>&1; true')
echo "$out"
for n in vesc lidar gps joy teleop; do
    grep -q "started $n " <<<"$out" || fail "bringup did not start $n"
done
grep -q "panicked" <<<"$out" && fail "a node panicked"

echo "--- robocar-oakd"
if [ "$with_oakd" = 1 ]; then
    grep -q "started oakd " <<<"$out" || fail "bringup did not start oakd"
    run 'ldd /opt/robocar/oakd/robocar-oakd' | grep -q 'not found' && fail "robocar-oakd has missing libraries"
    oak=$(run 'timeout -s INT 6 robocar-oakd 2>&1; true')
    echo "$oak"
    grep -q "no OAK-D on USB" <<<"$oak" || fail "robocar-oakd did not start and wait for the camera"
else
    grep -q "oakd: 'robocar-oakd' is not installed" <<<"$out" || fail "bringup should skip oakd"
fi
echo "smoke test passed: $img"
