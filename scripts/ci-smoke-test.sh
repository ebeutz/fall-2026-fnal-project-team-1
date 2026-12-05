#!/usr/bin/env bash
# Smoke-test a runtime image without hardware (used by .github/workflows/container.yml).
#   [SMOKE_DOMAIN=<ROS domain, default 93>] scripts/ci-smoke-test.sh <image:tag> <with_oakd 0|1>
# Checks: no Python, the tools run, bringup starts every node (each waits for its device;
# the detector and audio nodes carry on without a GPU or sound card), the phone website
# answers (and refuses a post from another site's page), PipeWire and WirePlumber run and
# the audio node speaks through them (to a null sink: CI has no sound card), and robocar-oakd
# is present (and starts) exactly when expected.
set -euo pipefail
img=$1 with_oakd=$2
SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO="sudo"
run() { $SUDO podman run --rm --network host -e ROS_DOMAIN_ID="${SMOKE_DOMAIN:-93}" --entrypoint bash "$img" -c "$1"; }
fail() { echo "FAIL: $*" >&2; exit 1; }

echo "--- no Python in the image"
run '! rpm -q python3 python3-libs' || fail "python3 is installed"

echo "--- robocar-ports"
run 'robocar-ports --no-config list'
run 'robocar-ports udev-rules' | grep -q 'robocar/vesc' || fail "udev rules"

echo "--- the YOLO model, espeak-ng and the Vulkan driver for the Pi 5 GPU"
run 'test -s /opt/robocar/models/yolo26n_384x640.onnx' || fail "model missing"
run 'espeak-ng --version' || fail "espeak-ng"
run 'ls /usr/share/vulkan/icd.d/; test -e /usr/lib64/libvulkan.so.1' || fail "Vulkan loader"
if [ "$(uname -m)" = aarch64 ]; then
    run 'test -e /usr/share/vulkan/icd.d/broadcom_icd.aarch64.json' || fail "no v3dv (Broadcom) Vulkan driver"
fi

echo "--- PipeWire, WirePlumber and the BlueZ client"
run 'command -v pipewire wireplumber pw-dump pw-metadata pw-cli bluetoothctl && test -f /etc/alsa/conf.d/99-pipewire-default.conf' \
    || fail "the sound server or bluetoothctl is missing"

echo "--- robocar-bringup (20 s, no devices), sound through PipeWire, and the website"
# No sound card here: a null sink stands in for the speaker, WirePlumber makes it the
# default, and the audio node's speech must reach it through ALSA default -> PipeWire.
out=$(run 'timeout -s INT 20 robocar-bringup --config /etc/robocar/robocar.toml > /tmp/bringup.log 2>&1 &
           sleep 4
           pw-cli create-node adapter "{ factory.name=support.null-audio-sink node.name=smoke_sink node.description=\"Smoke test sink\" media.class=Audio/Sink object.linger=true audio.position=[FL FR] }" > /dev/null && echo "NULL SINK OK"
           sleep 8
           curl -fsS http://127.0.0.1:8000/api/status > /tmp/status.json && echo "WEBSITE OK"
           curl -s -o /dev/null -w "foreign post: %{http_code}\n" -H "Origin: http://elsewhere.example" -d action=estop http://127.0.0.1:8000/drive
           curl -fsS http://127.0.0.1:8000/ | grep -q "EMERGENCY STOP" && echo "PAGE OK"
           curl -fsS -o /dev/null -H "Origin: http://127.0.0.1:8000" -H "Content-Type: application/json" \
                -d "{\"text\":\"Smoke test: the car speaks through PipeWire.\"}" http://127.0.0.1:8000/api/speak && echo "SPEAK OK"
           sleep 1.5
           timeout 5 pw-link -l | grep -A1 "^alsa_playback.robocar-audio:output_FL" | grep -q "smoke_sink:playback_FL" && echo "LINKED TO PIPEWIRE"
           cat /tmp/status.json; echo
           wait; cat /tmp/bringup.log; true')
echo "$out"
for n in vesc lidar gps joy teleop safety navigator detector audio pipewire wireplumber; do
    grep -q "started $n " <<<"$out" || fail "bringup did not start $n"
done
grep -q "WEBSITE OK" <<<"$out" || fail "the website did not answer /api/status"
grep -q "PAGE OK" <<<"$out" || fail "the website page is broken"
grep -q "foreign post: 403" <<<"$out" || fail "the website takes commands from another site's page"
grep -q "NULL SINK OK" <<<"$out" || fail "could not reach PipeWire (pw-cli)"
grep -q "sound output: PipeWire" <<<"$out" || fail "the audio node did not open PipeWire"
grep -q '"speaker":{[^}]*Smoke test sink' <<<"$out" || fail "/api/status does not name the speaker"
grep -q "SPEAK OK" <<<"$out" || fail "the website did not take speech"
grep -q "LINKED TO PIPEWIRE" <<<"$out" || fail "the audio node's speech did not reach the PipeWire sink"
grep -q "said (" <<<"$out" || fail "the audio node did not finish speaking"
grep -q "panicked" <<<"$out" && fail "a node panicked"
# Without its device a node waits; one that exits is restarted for ever on the car.
grep " exited: " <<<"$out" && fail "a node exited instead of running"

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
