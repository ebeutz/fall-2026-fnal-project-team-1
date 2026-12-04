#!/usr/bin/env bash
# Print the cache key of one of the cached build stages (see the Containerfile):
#
#   scripts/cache-key.sh roscore   ros-core: ROS 2 Jazzy core, from ros/*.repos
#   scripts/cache-key.sh ros       ros-artifacts: ros-core plus the custom interfaces
#   scripts/cache-key.sh oakd      oakd-deps: the depthai crate compiled (DepthAI-Core,
#                                  OpenCV, FFmpeg, ...)
#   scripts/cache-key.sh oakdseed  what an earlier oakd-deps image must share to be reused
#                                  as a starting point: the toolchain and DepthAI version
#
# A key hashes only what goes into that stage: the stage's own Containerfile lines (without
# comments or blank lines) and its input files. So editing another stage, a comment or the
# Rust sources changes no key; editing the interfaces changes only `ros`; adding a crate
# that depthai does not use changes no key at all, since `oakd` takes only depthai's part
# of Cargo.lock.
# CI publishes the stages as ghcr.io/<repo>:cache-<name>-<key> and reuses them.
set -euo pipefail
cd "$(dirname "$0")/.."
# Bump to force a rebuild (e.g. after a Rocky/EPEL library soname change, which the
# image's ldd checks report as "not found"). EPOCH_ROS covers roscore and ros.
EPOCH_ROS=1
EPOCH_OAKD=1

# The lines of one Containerfile stage, from its FROM to the next FROM.
stage() {
    awk -v name="$1" '
        /^FROM / { on = ($NF == name) }
        on && !/^[[:space:]]*#/ && !/^[[:space:]]*$/ { print }' Containerfile
}
global_arg() { grep "^ARG $1=" Containerfile; }
files() { find "$@" -type f ! -name "*.md" | LC_ALL=C sort | xargs sha256sum; }

# The [[package]] entries of Cargo.lock that the depthai crate depends on, directly or not.
depthai_lock() {
    awk '
        function flush() { if (name != "") { k = name " " ver; block[k] = text; deps[k] = dl
                                             if (name in keys) v = keys[name] SUBSEP k; else v = k; keys[name] = v } }
        /^\[\[package\]\]/ { flush(); name = ""; ver = ""; text = ""; dl = ""; indeps = 0 }
        { text = text $0 "\n" }
        /^name = /    { name = $3; gsub(/"/, "", name) }
        /^version = / { ver = $3; gsub(/"/, "", ver) }
        /^dependencies = \[/ { indeps = 1; next }
        indeps && /^\]/ { indeps = 0 }
        indeps { d = $0; gsub(/[",]/, "", d); sub(/^ +/, "", d); split(d, f, " ")
                 dl = dl (dl == "" ? "" : SUBSEP) f[1] (f[2] == "" ? "" : " " f[2]) }
        END {
            flush()
            n = 0; if ("depthai" in keys) queue[n++] = keys["depthai"]
            for (i = 0; i < n; i++) {
                k = queue[i]; if (k in seen) continue; seen[k] = 1
                c = split(deps[k], ds, SUBSEP)
                for (j = 1; j <= c; j++) { d = ds[j]
                    if (d !~ / /) { m = split(keys[d], ks, SUBSEP); if (m == 1) d = ks[1] }
                    queue[n++] = d }
            }
            for (k in seen) print block[k]
        }' Cargo.lock | awk 'BEGIN { RS = ""; ORS = "\n\n" } { print }' | LC_ALL=C sort
}

key() {
    case "$1" in
        roscore)
            echo "epoch $EPOCH_ROS"
            global_arg ROCKY_IMAGE
            stage ros-tools; stage ros-core-build; stage ros-core
            files ros ;;
        ros)
            echo "roscore $(key roscore | sha256sum)"
            stage ros-build; stage ros-artifacts
            files interfaces ;;
        oakdseed)
            echo "epoch $EPOCH_OAKD"
            global_arg ROCKY_MINIMAL_IMAGE
            stage oakd-toolchain
            grep -A1 '^name = "depthai-sys"' Cargo.lock ;;
        oakd)
            echo "oakdseed $(key oakdseed | sha256sum)"
            stage oakd-skeleton; stage oakd-noseed; stage oakd-deps
            grep '^depthai' crates/robocar_oakd/Cargo.toml
            awk '/^\[/ { on = /^\[profile/ } on' Cargo.toml
            depthai_lock ;;
        *) echo "usage: $0 roscore|ros|oakd|oakdseed" >&2; exit 2 ;;
    esac
}

# --show <name>: print what the key hashes, to see why it changed.
if [ "${1:-}" = --show ]; then key "${2:-}"; exit; fi
key "${1:-}" | sha256sum | cut -c1-16
