#!/usr/bin/env bash
# Builds the robocar Android app into target/robocar.apk (arm64-v8a).
#
#   scripts/build-apk.sh [options]
#
#   --out PATH       write the APK here (default: target/robocar.apk)
#   --so PATH        package this librobocar_android.so instead of building the app crate
#                    (to test the packaging with another NativeActivity library)
#   --no-config      leave assets/robocar.toml out (the app then uses its built-in defaults)
#   --no-tflite      leave the TensorFlow Lite libraries out
#   --model KIND     tflite (default: LibreYOLO9t converted to TensorFlow Lite) or none (the cone detector only)
#
# Needs: Rust (rustup; the aarch64-linux-android target is added if missing), the Android
# NDK (r26 or newer) and a platform android.jar (API 28 or newer, for the manifest's
# attribute IDs), curl or wget, sha256sum or shasum; for TensorFlow Lite (scripts/build-tflite.sh,
# unless --no-tflite or ROBOCAR_TFLITE_DIR) also curl, sha256sum, git and unzip. No Java, no
# Gradle, no SDK build-tools: tools/apkpack compiles the manifest, aligns the zip and signs it
# (APK Signature Scheme v2+v3).
#
# Environment:
#   ANDROID_NDK_HOME (or ANDROID_NDK_ROOT, ANDROID_NDK_LATEST_HOME, ANDROID_NDK)
#                    the NDK; otherwise the newest under $ANDROID_HOME/ndk or /opt/android
#   ANDROID_PLATFORM_JAR  android.jar; otherwise the newest $ANDROID_HOME/platforms/android-*
#                    (ANDROID_SDK_ROOT too) or /opt/android/android-*
#   ROBOCAR_KEY, ROBOCAR_CERT  signing key (PKCS#8 PEM, ECDSA P-256 or RSA) and its
#                    certificate (PEM or DER). From a keystore:
#                      keytool -importkeystore -srckeystore my.jks -destkeystore my.p12 -deststoretype PKCS12
#                      openssl pkcs12 -in my.p12 -nodes -nocerts | openssl pkcs8 -topk8 -nocrypt -out key.pem
#                      openssl pkcs12 -in my.p12 -nokeys -clcerts | openssl x509 -out cert.pem
#                    Without them: the key in ROBOCAR_DEBUG_KEY_DIR if set (made there once
#                    and reused), else the public test key in keys/test/, which CI uses too.
#                    Android installs an update only if it is signed with the same key as
#                    the installed app (else uninstall it first, which deletes its files).
#   ROBOCAR_CONFIG   the robocar.toml to ship (default config/robocar.toml)
#   ROBOCAR_MIN_SDK  overrides MIN_SDK below
#   ROBOCAR_VERSION_CODE  overrides the versionCode derived from the workspace version
#   ROBOCAR_TFLITE_DIR    a TensorFlow Lite build (with lib/libtensorflowlite_c.so) to use
#                    instead of running scripts/build-tflite.sh (which keeps its output in
#                    target/apk-cache/tflite-android-arm64, its sources in TFLITE_CACHE_DIR)
#   ROBOCAR_CARGO_FLAGS   extra cargo flags (CI passes --locked)
#   CARGO_TARGET_DIR as for cargo
set -euo pipefail

# The lowest Android version the app runs on (API level). It is the manifest's minSdkVersion
# and the API level the NDK links against: change it here only.
MIN_SDK=${ROBOCAR_MIN_SDK:-28}

TARGET=aarch64-linux-android
ABI=arm64-v8a
# LibreYOLO9t: LibreYOLO's tiny detector (YOLOv9-T, COCO classes, MIT), in the ONNX export
# LibreYOLO publishes on Hugging Face (pinned to a revision); converted to TensorFlow Lite for
# the phone below.
MODEL_URL=https://huggingface.co/LibreYOLO/LibreYOLO9t/resolve/d02ae13f7cbad3586413eac6ce158a7b24c6584d/LibreYOLO9t.onnx
MODEL_SHA256=6956ca35e4429f92609b68e2599df2ebb2dd0ccecb526341b1268f84d96eb527
MODEL_NAME=LibreYOLO9t
# Its MIT licence, shipped next to it in the APK's assets.
MODEL_LICENSE_URL=https://huggingface.co/LibreYOLO/LibreYOLO9t/resolve/d02ae13f7cbad3586413eac6ce158a7b24c6584d/LICENSE
MODEL_LICENSE_SHA256=893e637f60c888d12804017b730ff3601a7ce777bd41cd41ad05f92f09abb637
# Converts the ONNX model ($1) to TensorFlow Lite ($2).
onnx2tflite() {
  cargo run $CARGO_FLAGS --release -q -p robocar_tflite --bin onnx2tflite -- "$1" "$2"
}

repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$repo"

die() { echo "build-apk: error: $*" >&2; exit 1; }
say() { echo "build-apk: $*" >&2; }

out=$repo/target/robocar.apk
so_override=${ROBOCAR_SO:-}
with_config=1
with_tflite=1
model=tflite
while [ $# -gt 0 ]; do
  case $1 in
    --out) out=$2; shift 2 ;;
    --so) so_override=$2; shift 2 ;;
    --no-config) with_config=0; shift ;;
    --no-tflite) with_tflite=0; shift ;;
    --model) model=$2; shift 2 ;;
    -h|--help) sed -n '2,/^set -euo/p' "$0" | sed '$d; s/^# \{0,1\}//'; exit 0 ;;
    *) die "unknown option $1 (see --help)" ;;
  esac
done
case $model in tflite|none) ;; *) die "--model takes tflite or none" ;; esac
CARGO_FLAGS=${ROBOCAR_CARGO_FLAGS:-}

# --- Tools -----------------------------------------------------------------------------
command -v cargo >/dev/null || die "cargo not found: install Rust from https://rustup.rs"
if command -v sha256sum >/dev/null; then sha256() { sha256sum "$1" | cut -d' ' -f1; }
elif command -v shasum >/dev/null; then sha256() { shasum -a 256 "$1" | cut -d' ' -f1; }
else die "sha256sum or shasum is needed"; fi

case "$(uname -s)" in
  Linux) host_tag=linux-x86_64 ;;
  Darwin) host_tag=darwin-x86_64 ;;
  *) die "unsupported build machine $(uname -s): use Linux or macOS" ;;
esac

# The newest of the given directories (version sort on the path).
newest() { { ls -d "$@" 2>/dev/null || true; } | sort -V | tail -n 1; }

ndk_ok() { [ -n "$1" ] && [ -x "$1/toolchains/llvm/prebuilt/$host_tag/bin/clang" ]; }
if [ -n "${ANDROID_NDK_HOME:-}" ] && ! ndk_ok "$ANDROID_NDK_HOME"; then
  say "warning: ANDROID_NDK_HOME=$ANDROID_NDK_HOME is not an NDK for $host_tag; looking elsewhere"
fi
ndk=
for candidate in "${ANDROID_NDK_HOME:-}" "${ANDROID_NDK_ROOT:-}" "${ANDROID_NDK_LATEST_HOME:-}" \
    "${ANDROID_NDK:-}" \
    "$(newest "${ANDROID_HOME:-/nonexistent}"/ndk/* "${ANDROID_SDK_ROOT:-/nonexistent}"/ndk/*)" \
    "$(newest /opt/android/android-ndk-* "$HOME"/Android/Sdk/ndk/*)"; do
  if ndk_ok "$candidate"; then ndk=$candidate; break; fi
done
[ -n "$ndk" ] || die "no Android NDK found. Set ANDROID_NDK_HOME to an unpacked NDK (r26 or newer, https://developer.android.com/ndk/downloads)."
llvm=$ndk/toolchains/llvm/prebuilt/$host_tag/bin
sysroot_lib=$ndk/toolchains/llvm/prebuilt/$host_tag/sysroot/usr/lib/$TARGET
clang=$llvm/$TARGET$MIN_SDK-clang
[ -x "$clang" ] || die "$ndk has no $TARGET$MIN_SDK-clang: MIN_SDK=$MIN_SDK is not supported by this NDK"

jar=${ANDROID_PLATFORM_JAR:-}
[ -z "$jar" ] || [ -f "$jar" ] || die "ANDROID_PLATFORM_JAR=$jar does not exist"
if [ -z "$jar" ]; then
  jar=$(newest "${ANDROID_HOME:-/nonexistent}"/platforms/android-*/android.jar \
    "${ANDROID_SDK_ROOT:-/nonexistent}"/platforms/android-*/android.jar \
    /opt/android/android-*/android.jar "$HOME"/Android/Sdk/platforms/android-*/android.jar)
fi
[ -n "$jar" ] && [ -f "$jar" ] || die "no android.jar found. Set ANDROID_PLATFORM_JAR, or install a platform (sdkmanager \"platforms;android-36\") under ANDROID_HOME."
say "NDK $ndk, platform $jar, minSdk $MIN_SDK"

target_dir=${CARGO_TARGET_DIR:-$(cargo metadata --format-version 1 --no-deps \
  | sed -n 's/.*"target_directory":"\([^"]*\)".*/\1/p')}
[ -n "$target_dir" ] || die "cannot find cargo's target directory"
cache=$repo/target/apk-cache
stage=$repo/target/apk-stage
rm -rf "$stage"
mkdir -p "$cache" "$stage/lib" "$stage/assets" "$(dirname "$out")"

# --- The app library ---------------------------------------------------------------------
export ANDROID_NDK_HOME=$ndk ANDROID_NDK_ROOT=$ndk
export CC_aarch64_linux_android=$clang
export CXX_aarch64_linux_android=$clang++
export AR_aarch64_linux_android=$llvm/llvm-ar
export CARGO_TARGET_AARCH64_LINUX_ANDROID_LINKER=$clang
# 16 KiB pages: Android 15+ devices may use them, and Google Play requires it. NDK r28+
# does this by default; older ones need the flag.
export CARGO_TARGET_AARCH64_LINUX_ANDROID_RUSTFLAGS="${CARGO_TARGET_AARCH64_LINUX_ANDROID_RUSTFLAGS:-} -C link-arg=-Wl,-z,max-page-size=16384"

if [ -n "$so_override" ]; then
  so=$so_override
  [ -f "$so" ] || die "$so not found"
  say "packaging $so instead of building robocar_android"
else
  if command -v rustup >/dev/null; then
    rustup target list --installed | grep -qx "$TARGET" || rustup target add "$TARGET"
  fi
  say "building robocar_android for $TARGET"
  # shellcheck disable=SC2086
  cargo build $CARGO_FLAGS --release --target "$TARGET" -p robocar_android
  so=$target_dir/$TARGET/release/librobocar_android.so
fi
"$llvm/llvm-strip" --strip-unneeded -o "$stage/lib/librobocar_android.so" "$so"

# NativeActivity calls ANativeActivity_onCreate; without it the app dies on start.
"$llvm/llvm-nm" -D --defined-only "$stage/lib/librobocar_android.so" \
  | grep -qw ANativeActivity_onCreate \
  || die "$so does not export ANativeActivity_onCreate (android-activity's native-activity feature provides it)"

# --- TensorFlow Lite (dlopened by the app) -----------------------------------------------
if [ "$with_tflite" = 1 ]; then
  tflite=${ROBOCAR_TFLITE_DIR:-}
  if [ -z "$tflite" ]; then
    [ -f scripts/build-tflite.sh ] || die "scripts/build-tflite.sh is missing (or pass --no-tflite)"
    # Google's prebuilt LiteRT libraries for android-arm64 (downloaded and SHA-256 checked,
    # nothing compiled); it does nothing when the directory already holds the same inputs.
    tflite=$cache/tflite-android-arm64
    ANDROID_PLATFORM=$MIN_SDK bash scripts/build-tflite.sh android-arm64 "$tflite"
  fi
  [ -f "$tflite/lib/libtensorflowlite_c.so" ] || die "$tflite/lib/libtensorflowlite_c.so not found"
  for lib in "$tflite"/lib/*.so; do
    "$llvm/llvm-strip" --strip-unneeded -o "$stage/lib/$(basename "$lib")" "$lib"
  done
fi

# Every library a bundled library needs must be an Android system library (an NDK stub for
# MIN_SDK) or bundled itself; the C++ runtime is copied from the NDK if needed.
for _ in 1 2; do # twice: a copied library may need another
  for lib in "$stage"/lib/*.so; do
    for need in $("$llvm/llvm-readelf" -d "$lib" | sed -n 's/.*(NEEDED).*\[\(.*\)\]/\1/p'); do
      if [ -f "$stage/lib/$need" ] || [ -f "$sysroot_lib/$MIN_SDK/$need" ]; then continue; fi
      if [ "$need" = libc++_shared.so ]; then
        "$llvm/llvm-strip" --strip-unneeded -o "$stage/lib/$need" "$sysroot_lib/$need"
      else
        die "$(basename "$lib") needs $need, which is neither an Android system library at API $MIN_SDK nor bundled"
      fi
    done
  done
done

# Android 15+ on 16 KiB-page devices refuses libraries whose segments are aligned for 4 KiB.
for lib in "$stage"/lib/*.so; do
  for align in $("$llvm/llvm-readelf" -lW "$lib" | awk '$1 == "LOAD" { print $NF }'); do
    if [ $((align)) -lt 16384 ]; then
      say "warning: $(basename "$lib") is aligned for 4 KiB pages: it will not load on 16 KiB-page devices"
      break
    fi
  done
done

# --- Assets ------------------------------------------------------------------------------
assets=()
# Downloads $1 to $3 unless $3 is already there with SHA-256 $2.
fetch() {
  local url=$1 want=$2 dest=$3 got
  [ -f "$dest" ] && [ "$(sha256 "$dest")" = "$want" ] && return 0
  say "downloading $url"
  if command -v curl >/dev/null; then
    curl -fL --retry 3 -o "$dest.part" "$url"
  elif command -v wget >/dev/null; then
    wget -O "$dest.part" "$url"
  else
    die "curl or wget is needed to download the model"
  fi
  got=$(sha256 "$dest.part")
  [ "$got" = "$want" ] || { rm -f "$dest.part"; die "checksum mismatch for $url: got $got, want $want"; }
  mv "$dest.part" "$dest"
}
if [ "$model" != none ]; then
  onnx=$cache/$MODEL_NAME.onnx
  fetch "$MODEL_URL" "$MODEL_SHA256" "$onnx"
  fetch "$MODEL_LICENSE_URL" "$MODEL_LICENSE_SHA256" "$cache/$MODEL_NAME.LICENSE"
  # The phone runs only TensorFlow Lite (tract, which reads ONNX, is never in the APK). The
  # defaults suit the phone: 480x640 (the camera's landscape frame, so no padding) and
  # float16 weights.
  say "converting the model to TensorFlow Lite"
  onnx2tflite "$onnx" "$stage/assets/$MODEL_NAME.tflite" \
    || die "converting $onnx failed (or pass --model none)"
  [ -s "$stage/assets/$MODEL_NAME.tflite" ] || die "onnx2tflite wrote no $MODEL_NAME.tflite"
  assets+=(--asset "$MODEL_NAME.tflite=$stage/assets/$MODEL_NAME.tflite")
  assets+=(--asset "$MODEL_NAME.LICENSE=$cache/$MODEL_NAME.LICENSE")
fi
if [ "$with_config" = 1 ]; then
  config=${ROBOCAR_CONFIG:-$repo/config/robocar.toml}
  [ -f "$config" ] || die "$config not found (set ROBOCAR_CONFIG, or pass --no-config to ship none)"
  assets+=(--asset "robocar.toml=$config")
fi

# --- Package -----------------------------------------------------------------------------
pkgid=$(cargo pkgid -p robocar_android)
version=${pkgid##*[@#]}
IFS=. read -r major minor patch <<<"${version%%[-+]*}"
version_code=${ROBOCAR_VERSION_CODE:-$((major * 1000000 + minor * 1000 + patch))}

if [ -n "${ROBOCAR_KEY:-}" ] || [ -n "${ROBOCAR_CERT:-}" ]; then
  [ -n "${ROBOCAR_KEY:-}" ] && [ -n "${ROBOCAR_CERT:-}" ] || die "set both ROBOCAR_KEY and ROBOCAR_CERT"
  signing=(--key "$ROBOCAR_KEY" --cert "$ROBOCAR_CERT")
elif [ -n "${ROBOCAR_DEBUG_KEY_DIR:-}" ]; then
  signing=(--debug-key-dir "$ROBOCAR_DEBUG_KEY_DIR")
else
  # The public test key in the repository (keys/test/README.md): every build, local or
  # from CI, can then update any other on the phone.
  signing=(--key keys/test/robocar-test-key.pem --cert keys/test/robocar-test-cert.pem)
fi

libs=()
for lib in "$stage"/lib/*.so; do libs+=(--lib "$lib"); done

# shellcheck disable=SC2086
cargo build $CARGO_FLAGS --release -q -p apkpack
"$target_dir/release/apkpack" build \
  --manifest crates/robocar_android/AndroidManifest.xml \
  --android-jar "$jar" \
  --var "versionCode=$version_code" --var "versionName=$version" --var "minSdk=$MIN_SDK" \
  --abi "$ABI" "${libs[@]}" ${assets[@]+"${assets[@]}"} "${signing[@]}" \
  --out "$out"
say "done: $out (version $version, code $version_code)"
