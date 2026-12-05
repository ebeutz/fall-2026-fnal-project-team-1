#!/usr/bin/env bash
# Drive the real nodes through every scenario of the simulator (crates/robocar_sim).
#   scripts/sim-matrix.sh <dev image:tag> [<out dir>] [robocar-sim matrix options...]
#
# Builds the checkout's nodes and robocar-sim in the dev image (into target/ of the
# checkout), then runs `robocar-sim matrix` over crates/robocar_sim/scenarios/*.toml in one
# container: robocar-bringup with the shipped config/robocar.toml, the VESC, the lidar
# and the camera simulated (the track's yellow line painted on the floor for the real
# line finder in robocar-detector; `--line oracle` publishes the ideal line instead), the
# website and the controller operated as each scenario says. One line per run on stdout
# and in <out dir>/matrix.tsv (default target/sim-runs/matrix), each run's logs in a
# directory beside it. The scenarios run in real time: the matrix takes about two and a
# half hours with the seeds the scenario files name (80 runs), a quarter of an hour more
# with the model runs, about five hours with `--seeds 1,2,3` (every scenario three
# times). `--only <text>` runs the scenarios with <text> in their names, `--seeds 1` each
# scenario once.
#
# The dev image has no Vulkan driver, so the detector's GPU model is replaced by a
# stand-in there and the runs that need the real model are skipped. To include them, name
# an image that has a driver (the runtime image has Mesa's software one) and a photograph
# of a person to draw people with (a JPEG or PNG, head to feet; the rectangle to use can
# follow the file name):
#   RUN_IMAGE=<runtime image:tag> PERSON_PHOTO='person.jpg#190,98,275,375' \
#       scripts/sim-matrix.sh <dev image:tag>
# The scenarios then run in that image, with the binaries just built in front of its own.
#
# ENGINE=docker uses docker instead of podman; ROS_DOMAIN_ID (default 93, as the other
# test scripts) keeps the run apart from other ROS 2 systems on the machine.
set -euo pipefail
dev=${1:?usage: scripts/sim-matrix.sh <dev image:tag> [<out dir>] [robocar-sim matrix options...]}
shift
out=target/sim-runs/matrix
if [ $# -gt 0 ] && [ "${1#--}" = "$1" ]; then out=$1; shift; fi
REPO=$(cd "$(dirname "$0")/.." && pwd)
SUDO=""; [ "$(id -u)" -eq 0 ] || SUDO="sudo"
ENGINE=${ENGINE:-podman}
common=(--rm --network host --init -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-93}" -v "$REPO":/workspace -w /workspace)

$SUDO "$ENGINE" run "${common[@]}" "$dev" \
    sh -c 'cargo build --release --locked && cargo build --release --locked -p robocar_sim'

photo=()
if [ -n "${PERSON_PHOTO:-}" ]; then
    file=${PERSON_PHOTO%%#*}
    [ -f "$file" ] || { echo "PERSON_PHOTO: no such file: $file" >&2; exit 2; }
    common+=(-v "$(realpath "$file")":/person-photo:ro)
    photo=(--person-photo "/person-photo${PERSON_PHOTO#"$file"}")
fi
cd "$REPO"
# shellcheck disable=SC2016  # $PATH is the container's
$SUDO "$ENGINE" run "${common[@]}" --entrypoint sh "${RUN_IMAGE:-$dev}" \
    -c 'PATH=/workspace/target/release:$PATH exec robocar-sim matrix "$@"' robocar-sim \
    --out "$out" "${photo[@]}" "$@" crates/robocar_sim/scenarios/*.toml
