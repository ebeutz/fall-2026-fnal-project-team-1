#!/usr/bin/env bash
# Builds the TensorFlow Lite C library (libtensorflowlite_c.so) that the app loads at run time
# with dlopen, plus its C headers.
#
#   scripts/build-tflite.sh <android-arm64|linux-x86_64> <outdir>
#
# Output:
#   <outdir>/lib/libtensorflowlite_c.so   C API (c_api.h, c_api_experimental.h, c_api_opaque.h),
#                                         the XNNPACK delegate (TfLiteXNNPackDelegate*) and, for
#                                         android-arm64, the GPU delegate (TfLiteGpuDelegateV2*,
#                                         OpenCL backend) built into the same library.
#   <outdir>/include/tensorflow/...       the headers those need, at their usual include paths.
#   <outdir>/VERSION                      what was built.
#
# It builds TensorFlow's own CMake project (tensorflow/lite/c) from the release pinned in
# third_party/tflite/version.env. That build needs cmake, ninja (or make), git and a C++20
# compiler; it does not need Bazel or Python. Google's Maven AARs were checked first and are
# not used: the LiteRT 2.x AAR's libLiteRt.so has the C API and XNNPACK but no
# TfLiteGpuDelegateV2 entry points (its GPU support only works through the LiteRT
# CompiledModel API), and the older AARs with a GPU delegate don't export the XNNPACK entry
# points and are a year older.
#
# Sources are checked before use: the TensorFlow checkout must be the pinned commit, every
# git dependency TensorFlow's CMake fetches must be at the commit listed in
# third_party/tflite/deps.lock, and the archive dependencies are SHA-256 checked by CMake
# itself (URL_HASH in TensorFlow's and XNNPACK's CMake files).
#
# Everything downloaded and built is kept in $TFLITE_CACHE_DIR (default
# ~/.cache/robocar-tflite), so a second run only relinks what changed; if <outdir> already
# holds the output of the same inputs, nothing is done at all.
#
# Environment:
#   TFLITE_CACHE_DIR   cache for sources and build trees (default ~/.cache/robocar-tflite)
#   ANDROID_NDK_HOME   the NDK (default ANDROID_NDK_ROOT, then /opt/android/android-ndk-r29)
#   ANDROID_PLATFORM   minimum Android API level (default 28, the app's minSdk)
#   JOBS               parallel compile jobs (default: number of CPUs)
#   CC, CXX            host compiler for linux-x86_64 (default: CMake's choice)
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
API=${ANDROID_PLATFORM:-28}
API=${API#android-}
NDK=${ANDROID_NDK_HOME:-${ANDROID_NDK_ROOT:-/opt/android/android-ndk-r29}}

log() { echo "build-tflite: $*" >&2; }
die() { echo "build-tflite: error: $*" >&2; exit 1; }

for tool in cmake git; do
    command -v "$tool" >/dev/null || die "$tool is not installed"
done
if command -v ninja >/dev/null; then GENERATOR=Ninja; else GENERATOR="Unix Makefiles"; fi

if [[ $TARGET == android-arm64 ]]; then
    [[ -f $NDK/build/cmake/android.toolchain.cmake ]] || die "no NDK at $NDK (set ANDROID_NDK_HOME)"
    NDK_REV=$(sed -n 's/^Pkg.Revision *= *//p' "$NDK/source.properties")
    LLVM_BIN="$NDK/toolchains/llvm/prebuilt/linux-x86_64/bin"
    STRIP="$LLVM_BIN/llvm-strip"
    NM="$LLVM_BIN/llvm-nm"
    READELF="$LLVM_BIN/llvm-readelf"
    HDR_CXX=("$LLVM_BIN/clang++" "--target=aarch64-linux-android$API")
    BUILD_NAME="$TARGET-$TF_TAG-api$API-ndk$NDK_REV"
else
    NDK_REV=none
    pick() { for t in "$@"; do command -v "$t" >/dev/null && { command -v "$t"; return; }; done; die "none of $* found"; }
    STRIP=$(pick llvm-strip strip)
    NM=$(pick llvm-nm nm)
    READELF=$(pick llvm-readelf readelf)
    HDR_CXX=("${CXX:-c++}")
    BUILD_NAME="$TARGET-$TF_TAG"
fi

# Everything that decides what gets built; the stamp in <outdir> records it.
STAMP_KEY=$(cat "$0" "$PIN_DIR/version.env" "$PIN_DIR/deps.lock" | sha256sum | cut -c1-16)
STAMP_KEY="$STAMP_KEY $BUILD_NAME"
if [[ -f $OUTDIR/.build-tflite.stamp && -f $OUTDIR/lib/libtensorflowlite_c.so ]] &&
    [[ $(cat "$OUTDIR/.build-tflite.stamp") == "$STAMP_KEY" ]]; then
    log "$OUTDIR is up to date ($BUILD_NAME)"
    exit 0
fi

# --- TensorFlow source, verified by commit ---------------------------------------------
SRC="$CACHE/src/tensorflow-$TF_TAG"
if [[ ! -d $SRC/.git || $(git -C "$SRC" rev-parse HEAD 2>/dev/null) != "$TF_COMMIT" ]]; then
    log "fetching TensorFlow $TF_TAG"
    rm -rf "$SRC" "$SRC.tmp"
    mkdir -p "$CACHE/src"
    git -c advice.detachedHead=false clone --quiet --depth 1 --branch "$TF_TAG" "$TF_REPO" "$SRC.tmp"
    got=$(git -C "$SRC.tmp" rev-parse HEAD)
    [[ $got == "$TF_COMMIT" ]] || die "TensorFlow $TF_TAG is commit $got, expected $TF_COMMIT"
    mv "$SRC.tmp" "$SRC"
fi
# A cached checkout someone edited by hand would silently change the library.
git -C "$SRC" diff --quiet HEAD || die "$SRC has local changes; delete it to refetch"

# --- configure ---------------------------------------------------------------------------
BUILD="$CACHE/build/$BUILD_NAME"
mkdir -p "$BUILD"

# The C library only pulls the objects c_api.cc needs out of the static tensorflow-lite
# library, so the delegate entry points are named here to be linked in (and the version
# script exports everything called TfLite*).
KEEP=(TfLiteXNNPackDelegateCreate TfLiteXNNPackDelegateDelete TfLiteXNNPackDelegateOptionsDefault)
CMAKE_ARGS=(
    -G "$GENERATOR"
    -S "$SRC/tensorflow/lite/c"
    -B "$BUILD"
    -DCMAKE_BUILD_TYPE=Release
    -DTENSORFLOW_SOURCE_DIR="$SRC"
    -DTFLITE_ENABLE_XNNPACK=ON
    -DTFLITE_ENABLE_INSTALL=OFF
    -DFETCHCONTENT_QUIET=ON
    -DFETCHCONTENT_UPDATES_DISCONNECTED=ON
    -DCMAKE_C_FLAGS="-ffunction-sections -fdata-sections"
    -DCMAKE_CXX_FLAGS="-ffunction-sections -fdata-sections"
)
LDFLAGS="-Wl,--gc-sections"
if [[ $TARGET == android-arm64 ]]; then
    KEEP+=(TfLiteGpuDelegateV2Create TfLiteGpuDelegateV2Delete TfLiteGpuDelegateOptionsV2Default)
    # c++_static: the APK then needs no libc++_shared.so. 16 KiB pages: Android 15+ devices
    # may use them, and a library aligned to 4 KiB does not load there.
    LDFLAGS+=" -Wl,-z,max-page-size=16384"
    CMAKE_ARGS+=(
        -DCMAKE_TOOLCHAIN_FILE="$NDK/build/cmake/android.toolchain.cmake"
        -DANDROID_ABI=arm64-v8a
        -DANDROID_PLATFORM="android-$API"
        -DANDROID_STL=c++_static
        -DTFLITE_ENABLE_GPU=ON
    )
fi
for sym in "${KEEP[@]}"; do LDFLAGS+=" -Wl,--undefined=$sym"; done
CMAKE_ARGS+=(-DCMAKE_SHARED_LINKER_FLAGS="$LDFLAGS")

log "configuring $BUILD_NAME (first run downloads the dependencies)"
cmake "${CMAKE_ARGS[@]}" >"$BUILD/configure.log" 2>&1 || {
    tail -n 40 "$BUILD/configure.log" >&2
    die "cmake configure failed, see $BUILD/configure.log"
}

# --- check the fetched dependencies against deps.lock -----------------------------------
# Each line of deps.lock is "<checkout dir relative to the build dir> <commit>".
actual=$(cd "$BUILD" && find . -name .git -prune -printf '%h\n' | sed 's|^\./||' | sort |
    while read -r dir; do echo "$dir $(git -C "$dir" rev-parse HEAD)"; done)
expected=$(grep -v '^#' "$PIN_DIR/deps.lock" | sed '/^$/d' | sort)
if [[ $TARGET != android-arm64 ]]; then
    # The GPU-only dependencies are fetched for Android only.
    expected=$(echo "$expected" | grep -v ' gpu$' || true)
fi
expected=$(echo "$expected" | awk '{print $1, $2}')
if [[ $actual != "$expected" ]]; then
    diff <(echo "$expected") <(echo "$actual") >&2 || true
    die "fetched dependencies differ from third_party/tflite/deps.lock (< expected, > fetched)"
fi

# --- build -------------------------------------------------------------------------------
log "building with $JOBS jobs (log: $BUILD/build.log)"
start=$SECONDS
cmake --build "$BUILD" --target tensorflowlite_c -j "$JOBS" >"$BUILD/build.log" 2>&1 || {
    grep -m 20 -E 'error|Error' "$BUILD/build.log" >&2 || tail -n 40 "$BUILD/build.log" >&2
    die "build failed, see $BUILD/build.log"
}
log "built in $((SECONDS - start)) s"

# --- install into <outdir> ---------------------------------------------------------------
rm -rf "$OUTDIR/lib" "$OUTDIR/include" "$OUTDIR/.build-tflite.stamp"
mkdir -p "$OUTDIR/lib" "$OUTDIR/include"
LIB="$OUTDIR/lib/libtensorflowlite_c.so"
cp "$BUILD/libtensorflowlite_c.so" "$LIB"
"$STRIP" --strip-unneeded "$LIB"

# Headers: the public ones and everything they include from the TensorFlow tree, found by
# asking the compiler rather than by keeping a list.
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
)
deps=$(printf '#include "%s"\n' "${HEADERS[@]}" |
    "${HDR_CXX[@]}" -std=c++17 -x c++ -I"$SRC" -M -MT x - | tr ' \\' '\n\n' | sed -n "s|^$SRC/||p" | sort -u)
for h in $deps; do
    mkdir -p "$OUTDIR/include/$(dirname "$h")"
    cp "$SRC/$h" "$OUTDIR/include/$h"
done
cp "$SRC/LICENSE" "$OUTDIR/include/tensorflow/LICENSE"

# --- check what we ship ------------------------------------------------------------------
REQUIRED=(
    TfLiteVersion TfLiteSchemaVersion
    TfLiteModelCreate TfLiteModelCreateFromFile TfLiteModelDelete
    TfLiteInterpreterOptionsCreate TfLiteInterpreterOptionsDelete
    TfLiteInterpreterOptionsSetNumThreads TfLiteInterpreterOptionsAddDelegate
    TfLiteInterpreterOptionsSetErrorReporter
    TfLiteInterpreterCreate TfLiteInterpreterDelete TfLiteInterpreterAllocateTensors
    TfLiteInterpreterInvoke TfLiteInterpreterResizeInputTensor
    TfLiteInterpreterGetInputTensorCount TfLiteInterpreterGetInputTensor
    TfLiteInterpreterGetOutputTensorCount TfLiteInterpreterGetOutputTensor
    TfLiteTensorType TfLiteTensorNumDims TfLiteTensorDim TfLiteTensorByteSize TfLiteTensorData
    TfLiteTensorName TfLiteTensorQuantizationParams
    TfLiteTensorCopyFromBuffer TfLiteTensorCopyToBuffer
    TfLiteInterpreterOptionsSetEnableDelegateFallback TfLiteInterpreterOptionsAddBuiltinOp
    TfLiteInterpreterResetVariableTensors TfLiteInterpreterGetSignatureCount
    "${KEEP[@]}"
)
exported=$("$NM" -D --defined-only "$LIB" | awk '{sub(/@.*/, "", $3); print $3}' | sort -u)
missing=()
for sym in "${REQUIRED[@]}"; do grep -qx "$sym" <<<"$exported" || missing+=("$sym"); done
[[ ${#missing[@]} -eq 0 ]] || die "$LIB does not export: ${missing[*]}"
needed=$("$READELF" -d "$LIB" | sed -n 's/.*(NEEDED).*\[\(.*\)\]/\1/p' | tr '\n' ' ')
if [[ $TARGET == android-arm64 ]]; then
    [[ $needed != *c++_shared* ]] || die "$LIB needs libc++_shared.so"
    "$READELF" -lW "$LIB" | awk '$1 == "LOAD" && $NF != "0x4000" { bad = 1 } END { exit bad }' ||
        die "$LIB has LOAD segments not aligned to 16 KiB"
fi

cat >"$OUTDIR/VERSION" <<EOF
TensorFlow Lite $TF_TAG ($TF_COMMIT), $TARGET$([[ $TARGET == android-arm64 ]] && echo ", android-$API, NDK $NDK_REV")
exported TfLite symbols: $(grep -c '^TfLite' <<<"$exported")
needed: $needed
EOF
echo "$STAMP_KEY" >"$OUTDIR/.build-tflite.stamp"
log "done: $LIB ($(du -h "$LIB" | cut -f1)), needs: $needed"
