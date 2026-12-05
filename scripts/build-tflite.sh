#!/usr/bin/env bash
# Provides the TensorFlow Lite C library (libtensorflowlite_c.so) that the app loads at run
# time with dlopen, plus its C headers.
#
#   scripts/build-tflite.sh <android-arm64|linux-x86_64> <outdir>
#
# Output:
#   <outdir>/lib/libtensorflowlite_c.so   the C API (c_api.h, c_api_experimental.h,
#                                         c_api_opaque.h) and the XNNPACK delegate
#                                         (TfLiteXNNPackDelegate*); on Android also the NNAPI
#                                         delegate (TfLiteNnapiDelegate*), the route to vendor
#                                         NPUs such as the Pixel Tensor TPU.
#   <outdir>/lib/libtensorflowlite_gpu_delegate.so
#                                         Android only: the GPU delegate (TfLiteGpuDelegateV2*,
#                                         OpenCL with an OpenGL ES fallback).
#   <outdir>/include/tensorflow/...       the headers for all of that, at their usual paths.
#   <outdir>/VERSION                      what was built.
#
# android-arm64 uses Google's prebuilt libraries (LiteRT 1.4.2 AARs from Google's Maven
# repository, SHA-256 checked); they have every entry point the app needs, are aligned for
# 16 KiB pages and need no libc++_shared.so. linux-x86_64 (for host tests) is built from the
# TensorFlow release pinned in third_party/tflite/version.env with TensorFlow's own CMake
# project, wrapped by third_party/tflite/CMakeLists.txt; no Bazel. That build needs cmake,
# ninja (or make), git, a C++20 compiler and python3: XNNPACK's CMake runs two small Python
# scripts (standard library only) to list its kernels. The headers come from that TensorFlow
# release for both targets; the prebuilt is TensorFlow Lite 2.22.0-dev and its C API, delegate
# option structs included, is the same as v2.22.0's.
#
# Sources are checked before use: every git checkout must be at the commit given in
# version.env or third_party/tflite/deps.lock, and the archives CMake downloads are SHA-256
# checked by CMake itself (URL_HASH in TensorFlow's CMake files).
#
# Downloads and build trees are kept in $TFLITE_CACHE_DIR (default ~/.cache/robocar-tflite),
# so a second run only redoes what changed; if <outdir> already holds the output of the same
# inputs, nothing is done at all.
#
# Environment:
#   TFLITE_CACHE_DIR   cache for downloads and build trees (default ~/.cache/robocar-tflite)
#   ANDROID_NDK_HOME   the NDK, for its llvm tools (default ANDROID_NDK_ROOT, then
#                      /opt/android/android-ndk-r29)
#   JOBS               parallel compile jobs (default: number of CPUs)
#   CC, CXX            compiler for linux-x86_64 (default: CMake's choice)
set -euo pipefail

usage() {
    echo "usage: $0 <android-arm64|linux-x86_64> <outdir>" >&2
    exit 2
}
[[ $# -eq 2 ]] || usage
TARGET=$1
OUTDIR=$2
case "$TARGET" in android-arm64|linux-x86_64) ;; *) usage ;; esac

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
PIN_DIR="$ROOT/third_party/tflite"
# shellcheck source=../third_party/tflite/version.env
source "$PIN_DIR/version.env"

CACHE=${TFLITE_CACHE_DIR:-${XDG_CACHE_HOME:-$HOME/.cache}/robocar-tflite}
JOBS=${JOBS:-$(nproc 2>/dev/null || echo 4)}
NDK=${ANDROID_NDK_HOME:-${ANDROID_NDK_ROOT:-/opt/android/android-ndk-r29}}

log() { echo "build-tflite: $*" >&2; }
die() { echo "build-tflite: error: $*" >&2; exit 1; }
need() { for t in "$@"; do command -v "$t" >/dev/null || die "$t is not installed"; done; }

need git sha256sum
if [[ $TARGET == android-arm64 ]]; then
    need curl unzip
    LLVM_BIN="$NDK/toolchains/llvm/prebuilt/linux-x86_64/bin"
    [[ -x $LLVM_BIN/llvm-nm ]] || die "no NDK at $NDK (set ANDROID_NDK_HOME)"
    NM="$LLVM_BIN/llvm-nm"
    READELF="$LLVM_BIN/llvm-readelf"
    HDR_CXX=("$LLVM_BIN/clang++" --target=aarch64-linux-android28)
    BUILD_NAME="$TARGET-litert$LITERT_VERSION"
else
    need cmake python3
    pick() { for t in "$@"; do command -v "$t" >/dev/null && { command -v "$t"; return; }; done; die "none of $* found"; }
    STRIP=$(pick llvm-strip strip)
    NM=$(pick llvm-nm nm)
    READELF=$(pick llvm-readelf readelf)
    HDR_CXX=("${CXX:-c++}")
    BUILD_NAME="$TARGET-$TF_TAG"
fi

# Everything that decides the output; the stamp in <outdir> records it.
STAMP_KEY=$(cat "$0" "$PIN_DIR/version.env" "$PIN_DIR/deps.lock" "$PIN_DIR/CMakeLists.txt" |
    sha256sum | cut -c1-16)
STAMP_KEY="$STAMP_KEY $BUILD_NAME"
if [[ -f $OUTDIR/.build-tflite.stamp && -f $OUTDIR/lib/libtensorflowlite_c.so ]] &&
    [[ $(cat "$OUTDIR/.build-tflite.stamp") == "$STAMP_KEY" ]]; then
    log "$OUTDIR is up to date ($BUILD_NAME)"
    exit 0
fi

# git_at <dir> <repo> <commit> [<tag>]: a shallow checkout of exactly that commit, cached.
git_at() {
    local dir=$1 repo=$2 commit=$3 ref=${4:-$3}
    if [[ -d $dir/.git && $(git -C "$dir" rev-parse HEAD 2>/dev/null) == "$commit" ]]; then
        # A cached checkout someone edited by hand would silently change the library.
        git -C "$dir" diff --quiet HEAD || die "$dir has local changes; delete it to refetch"
        return
    fi
    log "fetching $repo at $ref"
    rm -rf "$dir" "$dir.tmp"
    mkdir -p "$(dirname "$dir")"
    git init --quiet "$dir.tmp"
    git -C "$dir.tmp" fetch --quiet --depth 1 "$repo" "$ref"
    git -C "$dir.tmp" -c advice.detachedHead=false checkout --quiet FETCH_HEAD
    local got
    got=$(git -C "$dir.tmp" rev-parse HEAD)
    [[ $got == "$commit" ]] || die "$repo $ref is commit $got, expected $commit"
    mv "$dir.tmp" "$dir"
}

# The TensorFlow source: built on Linux, the headers on both.
SRC="$CACHE/src/tensorflow-$TF_TAG"
git_at "$SRC" "$TF_REPO" "$TF_COMMIT" "refs/tags/$TF_TAG"

rm -rf "$OUTDIR/lib" "$OUTDIR/include" "$OUTDIR/.build-tflite.stamp"
mkdir -p "$OUTDIR/lib" "$OUTDIR/include"
LIB="$OUTDIR/lib/libtensorflowlite_c.so"
GPU_LIB="$OUTDIR/lib/libtensorflowlite_gpu_delegate.so"

if [[ $TARGET == android-arm64 ]]; then
    # --- Android: Google's prebuilt libraries ----------------------------------------------
    # fetch_aar <artifact> <sha256>: prints the path of the verified, cached AAR.
    fetch_aar() {
        local name=$1 sum=$2
        local file="$CACHE/dl/$name-$LITERT_VERSION.aar"
        if [[ ! -f $file ]] || ! echo "$sum  $file" | sha256sum --check --status; then
            log "downloading $name $LITERT_VERSION"
            mkdir -p "$CACHE/dl"
            curl -fsSL --retry 3 -o "$file.tmp" "$LITERT_MAVEN/$name/$LITERT_VERSION/$name-$LITERT_VERSION.aar"
            echo "$sum  $file.tmp" | sha256sum --check --status ||
                die "$name-$LITERT_VERSION.aar: SHA-256 mismatch"
            mv "$file.tmp" "$file"
        fi
        echo "$file"
    }
    aar=$(fetch_aar litert "$LITERT_AAR_SHA256")
    gpu_aar=$(fetch_aar litert-gpu "$LITERT_GPU_AAR_SHA256")
    # Installed under the names the app loads. Their SONAMEs stay libtensorflowlite_jni.so and
    # libtensorflowlite_gpu_jni.so, which only matters to a library linked against them (none
    # is: the app uses dlopen). They are used as published, already stripped.
    unzip -p "$aar" jni/arm64-v8a/libtensorflowlite_jni.so >"$LIB"
    unzip -p "$gpu_aar" jni/arm64-v8a/libtensorflowlite_gpu_jni.so >"$GPU_LIB"
else
    # --- Linux: build from source ----------------------------------------------------------
    PREFETCH_ARGS=()
    for entry in "${PREFETCH[@]}"; do
        read -r var repo commit <<<"$entry"
        dir="$CACHE/src/$(basename "$repo" .git)-$commit"
        git_at "$dir" "$repo" "$commit"
        PREFETCH_ARGS+=("-D$var=$dir")
    done

    BUILD="$CACHE/build/$BUILD_NAME"
    mkdir -p "$BUILD"
    if command -v ninja >/dev/null; then GENERATOR=Ninja; else GENERATOR="Unix Makefiles"; fi
    log "configuring $BUILD_NAME (the first run downloads the dependencies)"
    cmake -G "$GENERATOR" -S "$PIN_DIR" -B "$BUILD" \
        -DCMAKE_BUILD_TYPE=Release \
        -DTENSORFLOW_SOURCE_DIR="$SRC" \
        -DTF_RELEASE="${TF_TAG#v}" \
        -DTFLITE_ENABLE_XNNPACK=ON \
        -DTFLITE_ENABLE_INSTALL=OFF \
        -DFETCHCONTENT_QUIET=ON \
        -DFETCHCONTENT_UPDATES_DISCONNECTED=ON \
        -DCMAKE_C_FLAGS="-ffunction-sections -fdata-sections" \
        -DCMAKE_CXX_FLAGS="-ffunction-sections -fdata-sections" \
        -DCMAKE_SHARED_LINKER_FLAGS="-Wl,--gc-sections" \
        "${PREFETCH_ARGS[@]}" >"$BUILD/configure.log" 2>&1 || {
        tail -n 40 "$BUILD/configure.log" >&2
        die "cmake configure failed, see $BUILD/configure.log"
    }

    # The git checkouts CMake made must be at the commits in deps.lock
    # ("<dir relative to the build dir> <commit>" per line).
    actual=$(cd "$BUILD" && find . -name .git -prune -printf '%h\n' | sed 's|^\./||' | sort |
        while read -r dir; do echo "$dir $(git -C "$dir" rev-parse HEAD)"; done)
    expected=$(awk '!/^#/ && NF >= 2 { print $1, $2 }' "$PIN_DIR/deps.lock" | sort)
    if [[ $actual != "$expected" ]]; then
        diff <(echo "$expected") <(echo "$actual") >&2 || true
        die "fetched dependencies differ from third_party/tflite/deps.lock (< expected, > fetched)"
    fi

    log "building with $JOBS jobs (log: $BUILD/build.log)"
    start=$SECONDS
    cmake --build "$BUILD" --target tensorflowlite_c -j "$JOBS" >"$BUILD/build.log" 2>&1 || {
        grep -m 20 -E 'error|Error' "$BUILD/build.log" >&2 || tail -n 40 "$BUILD/build.log" >&2
        die "build failed, see $BUILD/build.log"
    }
    log "built in $((SECONDS - start)) s"
    cp "$BUILD/libtensorflowlite_c.so" "$LIB"
    "$STRIP" --strip-unneeded "$LIB"
fi

# --- headers -----------------------------------------------------------------------------
# The public ones and everything they include from the TensorFlow tree, found by asking the
# compiler rather than by keeping a list.
HEADERS=(
    tensorflow/lite/c/c_api.h
    tensorflow/lite/c/c_api_experimental.h
    tensorflow/lite/c/c_api_opaque.h
    tensorflow/lite/c/c_api_types.h
    tensorflow/lite/c/common.h
    tensorflow/lite/c/builtin_op_data.h
    tensorflow/lite/delegates/xnnpack/xnnpack_delegate.h
)
[[ $TARGET == android-arm64 ]] && HEADERS+=(
    tensorflow/lite/delegates/gpu/delegate.h
    tensorflow/lite/delegates/gpu/delegate_options.h
    tensorflow/lite/delegates/nnapi/nnapi_delegate_c_api.h
)
deps=$(printf '#include "%s"\n' "${HEADERS[@]}" |
    "${HDR_CXX[@]}" -std=c++17 -x c++ -I"$SRC" -M -MT x - |
    tr ' \\' '\n\n' | sed -n "s|^$SRC/||p" | sort -u)
for h in $deps; do
    mkdir -p "$OUTDIR/include/$(dirname "$h")"
    cp "$SRC/$h" "$OUTDIR/include/$h"
done
cp "$SRC/LICENSE" "$OUTDIR/include/tensorflow/LICENSE"

# --- check what we ship ------------------------------------------------------------------
exports() { "$NM" -D --defined-only "$1" | awk '{ sub(/@.*/, "", $3); print $3 }' | sort -u; }
needed() { "$READELF" -d "$1" | sed -n 's/.*(NEEDED).*\[\(.*\)\]/\1/p' | tr '\n' ' '; }
# check_lib <lib> <symbol>...: the library exports every symbol named.
check_lib() {
    local lib=$1 have missing=()
    shift
    have=$(exports "$lib")
    for sym in "$@"; do grep -qx "$sym" <<<"$have" || missing+=("$sym"); done
    [[ ${#missing[@]} -eq 0 ]] || die "$lib does not export: ${missing[*]}"
    if [[ $TARGET == android-arm64 ]]; then
        [[ $(needed "$lib") != *c++_shared* ]] || die "$lib needs libc++_shared.so"
        "$READELF" -lW "$lib" | awk '$1 == "LOAD" && $NF != "0x4000" { bad = 1 } END { exit bad }' ||
            die "$lib has LOAD segments not aligned to 16 KiB"
    fi
}
C_API=(
    TfLiteVersion TfLiteSchemaVersion
    TfLiteModelCreate TfLiteModelCreateFromFile TfLiteModelDelete
    TfLiteInterpreterOptionsCreate TfLiteInterpreterOptionsDelete
    TfLiteInterpreterOptionsSetNumThreads TfLiteInterpreterOptionsAddDelegate
    TfLiteInterpreterOptionsSetErrorReporter TfLiteInterpreterOptionsSetEnableDelegateFallback
    TfLiteInterpreterOptionsAddBuiltinOp
    TfLiteInterpreterCreate TfLiteInterpreterDelete TfLiteInterpreterAllocateTensors
    TfLiteInterpreterInvoke TfLiteInterpreterResizeInputTensor
    TfLiteInterpreterGetInputTensorCount TfLiteInterpreterGetInputTensor
    TfLiteInterpreterGetOutputTensorCount TfLiteInterpreterGetOutputTensor
    TfLiteInterpreterResetVariableTensors TfLiteInterpreterGetSignatureCount
    TfLiteTensorType TfLiteTensorNumDims TfLiteTensorDim TfLiteTensorByteSize TfLiteTensorData
    TfLiteTensorName TfLiteTensorQuantizationParams
    TfLiteTensorCopyFromBuffer TfLiteTensorCopyToBuffer
    TfLiteXNNPackDelegateOptionsDefault TfLiteXNNPackDelegateCreate TfLiteXNNPackDelegateDelete
)
if [[ $TARGET == android-arm64 ]]; then
    check_lib "$LIB" "${C_API[@]}" \
        TfLiteNnapiDelegateOptionsDefault TfLiteNnapiDelegateCreate TfLiteNnapiDelegateDelete
    check_lib "$GPU_LIB" \
        TfLiteGpuDelegateOptionsV2Default TfLiteGpuDelegateV2Create TfLiteGpuDelegateV2Delete
else
    check_lib "$LIB" "${C_API[@]}"
fi

{
    if [[ $TARGET == android-arm64 ]]; then
        echo "LiteRT $LITERT_VERSION prebuilt (Google Maven com.google.ai.edge.litert), $TARGET"
        echo "headers: TensorFlow $TF_TAG ($TF_COMMIT)"
    else
        echo "TensorFlow Lite $TF_TAG ($TF_COMMIT) built from source, $TARGET"
    fi
    for lib in "$OUTDIR"/lib/*.so; do
        echo "$(basename "$lib"): $(exports "$lib" | grep -c '^TfLite') TfLite* exports, needs $(needed "$lib")"
    done
} >"$OUTDIR/VERSION"
echo "$STAMP_KEY" >"$OUTDIR/.build-tflite.stamp"
log "done:"
sed 's/^/    /' "$OUTDIR/VERSION" >&2
