# Robocar ROS 2 (Jazzy) image for Rust nodes, on Rocky Linux 10.
#
# Build on the Pi (native arm64), or cross-build elsewhere with qemu-user-static:
#   podman build --platform linux/arm64 -t localhost/robocar-ros2-rust:dev --target dev .
#   podman build --platform linux/arm64 -t localhost/robocar-ros2-rust:latest .
# (scripts/build-image.sh wraps this.)
#
# Stages:
#   ros-tools      Compilers and the Python build tooling (colcon, rosidl generators) in a
#                  venv. The ros-* stages are the ONLY ones that contain Python.
#   ros-core-build ROS 2 Jazzy core compiled from source (rcl, Fast DDS, messages), with the
#   ros-core       Rust message crates generated; ros-core is its install tree alone.
#   ros-build      The custom interfaces (interfaces/) built on top of ros-core, then the
#   ros-artifacts  Python build tooling removed; ros-artifacts is the result alone.
#   dev            Python-free: Rocky 10 minimal + ROS libraries + Rust toolchain (rustc,
#                  cargo, rustfmt, clippy). Use it to develop and build rclrs nodes with plain
#                  `cargo build`.
#   nodes-build    Builds this repository's Rust workspace: drivers, safety governor,
#                  navigator, camera detector (yolo_vk on the GPU), audio and phone website.
#   models         Downloads the YOLO model the detector runs (checked by SHA-256).
#   oakd-*         Build robocar-oakd on the experimental `depthai` crate, which compiles
#                  DepthAI-Core v3 and its C++ dependencies (OpenCV, FFmpeg, libusb, ...)
#                  from source through vcpkg. Slow (hours on a Pi 5) and needs network
#                  access to GitHub. Build-time only; skip it with --build-arg WITH_OAKD=0.
#   runtime        Python-free, no compiler: ROS libraries + the robocar binaries, the model,
#                  ALSA + PipeWire + espeak-ng (sound, Bluetooth speaker) and Vulkan + Mesa
#                  (GPU). Default target.
#
# Cached stages: ros-core, ros-artifacts and oakd-deps take hours to build and rarely change.
# CI publishes each as ghcr.io/<repo>:cache-<name>-<key> (scripts/cache-key.sh computes the
# keys) and passes it back in through the build arguments below; scripts/build-image.sh
# pulls them too. Each cache is keyed only on its own inputs: a change to the interfaces
# rebuilds ros-build alone, and the OAK-D dependencies do not depend on ROS at all.

ARG ROCKY_IMAGE=docker.io/rockylinux/rockylinux:10
ARG ROCKY_MINIMAL_IMAGE=docker.io/rockylinux/rockylinux:10-minimal
# 1: build robocar-oakd (OAK-D Lite camera node); 0: leave it out of the image.
ARG WITH_OAKD=1
# Each of these names the stage of the same name by default, or a published copy of it.
ARG ROS_CORE=ros-core
ARG ROS_ARTIFACTS=ros-artifacts
ARG OAKD_DEPS=oakd-deps
# An earlier oakd-deps image to start from: its target dir already holds DepthAI-Core, so
# after a dependency change only what changed is recompiled. Default: start empty.
ARG OAKD_SEED=oakd-noseed

###############################################################################
FROM ${ROCKY_IMAGE} AS ros-tools

# Only C/C++ build dependencies come from dnf. The Python build tooling lives in a throwaway
# venv so its versions match what Jazzy is released against (EPEL's empy 4 breaks Jazzy's
# rosidl templates, which need empy 3).
RUN dnf -y install epel-release dnf-plugins-core \
 && dnf config-manager --set-enabled crb \
 && dnf -y install \
      gcc gcc-c++ make cmake git-core patch \
      python3 \
      openssl-devel libacl-devel libatomic \
      tinyxml2-devel libyaml-devel spdlog-devel fmt-devel asio-devel \
 && dnf clean all

ENV VIRTUAL_ENV=/opt/rosbuild-venv
ENV PATH=${VIRTUAL_ENV}/bin:${PATH}
RUN python3 -m venv ${VIRTUAL_ENV} \
 && pip install --no-cache-dir \
      "setuptools==68.1.2" "empy==3.3.4" "lark==1.1.9" \
      "catkin_pkg==1.0.0" "pyyaml==6.0.2" "packaging" \
      "colcon-common-extensions==0.3.0" "vcstool==0.3.0"
WORKDIR /ros_ws

###############################################################################
FROM ros-tools AS ros-core-build

ARG BUILD_JOBS=4
ARG ROS_DISTRO=jazzy
COPY ros/jazzy-rust-core.repos /ros_ws/
RUN mkdir -p src \
 && vcs import --shallow --retry 3 --input jazzy-rust-core.repos src \
 && rm -rf src/*/.git src/*/*/.git

RUN export MAKEFLAGS="-j${BUILD_JOBS}" \
 && colcon build \
      --merge-install --install-base /opt/ros/${ROS_DISTRO} \
      --parallel-workers ${BUILD_JOBS} \
      --event-handlers console_direct- console_stderr- status- desktop_notification- \
      --cmake-args \
        -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_TESTING=OFF \
        -DCMAKE_INSTALL_LIBDIR=lib \
        -DPython3_EXECUTABLE=${VIRTUAL_ENV}/bin/python3 \
        -DSECURITY=OFF \
        -DTRACETOOLS_DISABLED=ON \
        -DRMW_IMPLEMENTATION_DISABLE_RUNTIME_SELECTION=OFF \
        --no-warn-unused-cli \
    || { for f in log/latest_build/*/stderr.log; do [ -s "$f" ] && { echo "=== $f"; tail -n 60 "$f"; }; done; exit 1; }

# The ROS 2 install tree alone, with the rosidl generators (Python) still in it: ros-build
# needs them to generate the custom interfaces.
FROM scratch AS ros-core
COPY --from=ros-core-build /opt/ros/ /opt/ros/

FROM ${ROS_CORE} AS ros-core-image

###############################################################################
FROM ros-tools AS ros-build

ARG BUILD_JOBS=4
ARG ROS_DISTRO=jazzy
COPY --from=ros-core-image /opt/ros/ /opt/ros/

# Robocar's own message packages (Rust crates are generated for these too), built with
# ros-core as the underlay and installed into the same prefix.
COPY interfaces/ /ros_ws/src/robocar_interfaces_src/
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
 && export MAKEFLAGS="-j${BUILD_JOBS}" \
 && colcon build \
      --merge-install --install-base /opt/ros/${ROS_DISTRO} \
      --parallel-workers ${BUILD_JOBS} \
      --event-handlers console_direct- console_stderr- status- desktop_notification- \
      --cmake-args \
        -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_TESTING=OFF \
        -DCMAKE_INSTALL_LIBDIR=lib \
        -DPython3_EXECUTABLE=${VIRTUAL_ENV}/bin/python3 \
        --no-warn-unused-cli \
    || { for f in log/latest_build/*/stderr.log; do [ -s "$f" ] && { echo "=== $f"; tail -n 60 "$f"; }; done; exit 1; }

# rosidl_generator_py is not in the source set, so no Python message bindings exist; what
# remains in lib/python3* is build tooling (ament, rosidl generators) and is dropped. Then
# record which RPMs the shared libraries need, so the Python-free stages install exactly
# those. The build fails if any library would need Python at runtime.
RUN cd /opt/ros/${ROS_DISTRO} \
 && rm -rf lib/python3* local/lib/python3* \
 && find . -name '__pycache__' -prune -exec rm -rf {} + \
 && ! ls lib | grep -q rosidl_generator_py \
 && find . -type f \( -name '*.so' -o -name '*.so.*' \) -print0 \
      | xargs -0 ldd 2>/dev/null \
      | awk '/=> \// {print $3}' | sort -u | grep -v "^/opt/ros/" \
      | xargs -r rpm -qf --qf '%{NAME}\n' | grep -v 'not owned' | sort -u > .runtime-rpms \
 && echo "Runtime RPMs:" && cat .runtime-rpms \
 && ! grep -q '^python3' .runtime-rpms

# Runtime tree: drop headers, CMake config and Rust sources (only needed to compile).
RUN cp -a /opt/ros/${ROS_DISTRO} /opt/ros-runtime \
 && cd /opt/ros-runtime \
 && rm -rf include lib/*.a share/*/rust share/*/cmake share/*/msg share/*/srv share/*/action

# The products of ros-build alone (no compilers, sources or build trees).
FROM scratch AS ros-artifacts
COPY --from=ros-build /opt/ros/ /opt/ros/
COPY --from=ros-build /opt/ros-runtime/ /opt/ros-runtime/

FROM ${ROS_ARTIFACTS} AS ros

###############################################################################
FROM ${ROCKY_MINIMAL_IMAGE} AS base

ARG ROS_DISTRO=jazzy
COPY --from=ros /opt/ros/${ROS_DISTRO}/.runtime-rpms /tmp/runtime-rpms
# install_weak_deps=0 matters: epel-release only *recommends* dnf-plugins-core, which would
# pull in dnf and Python. The last line fails the build if Python ever sneaks back in.
RUN microdnf -y --setopt=install_weak_deps=0 install epel-release \
 && microdnf -y --setopt=install_weak_deps=0 --enablerepo=crb install $(cat /tmp/runtime-rpms) \
      bash procps-ng iproute findutils which less \
 && microdnf clean all && rm -f /tmp/runtime-rpms \
 && ! rpm -q python3 python3-libs

# The environment that `source /opt/ros/jazzy/setup.bash` would produce, written out
# statically: colcon's setup scripts call python3, which these images do not have.
ENV ROS_DISTRO=${ROS_DISTRO} \
    ROS_VERSION=2 \
    AMENT_PREFIX_PATH=/opt/ros/${ROS_DISTRO} \
    CMAKE_PREFIX_PATH=/opt/ros/${ROS_DISTRO} \
    LD_LIBRARY_PATH=/opt/ros/${ROS_DISTRO}/lib \
    PATH=/opt/robocar/bin:/opt/ros/${ROS_DISTRO}/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    ROS_DOMAIN_ID=1 \
    FASTRTPS_DEFAULT_PROFILES_FILE=/etc/robocar/fastdds.xml \
    RCUTILS_COLORIZED_OUTPUT=1

COPY config/ /etc/robocar/
COPY container/entrypoint.sh /usr/local/bin/robocar-entrypoint
ENTRYPOINT ["/usr/local/bin/robocar-entrypoint"]

###############################################################################
FROM base AS dev

ARG ROS_DISTRO=jazzy
# alsa-lib-devel: robocar-audio plays through ALSA (rodio/cpal).
RUN microdnf -y --setopt=install_weak_deps=0 install \
      rust cargo rustfmt clippy gcc git-core pkgconf-pkg-config ca-certificates \
      vim-minimal tar alsa-lib-devel \
 && microdnf clean all \
 && ! rpm -q python3 python3-libs
COPY --from=ros /opt/ros/${ROS_DISTRO} /opt/ros/${ROS_DISTRO}
# Every ROS library must load with only the installed RPMs.
RUN ! find /opt/ros/${ROS_DISTRO}/lib -name '*.so*' -type f -exec ldd {} + | grep 'not found'

ENV CARGO_HOME=/root/.cargo \
    CARGO_TARGET_DIR=/workspace/target
WORKDIR /workspace
CMD ["bash"]

###############################################################################
FROM dev AS nodes-build

WORKDIR /src
COPY Cargo.toml Cargo.lock ./
COPY crates/ crates/
# robocar-bringup compiles the shipped configuration in, for the type of each parameter.
COPY config/robocar.toml config/robocar.toml
RUN --mount=type=cache,target=/root/.cargo/registry \
    CARGO_TARGET_DIR=/src/target cargo build --release --locked \
 && mkdir -p /opt/robocar/bin \
 && find target/release -maxdepth 1 -type f -executable -name 'robocar*' -exec cp {} /opt/robocar/bin/ \;

###############################################################################
# The YOLO model robocar-detector runs on the GPU: YOLO26n (COCO, 384x640) as exported in
# github.com/ebeutz/yolo_vk, checked against its SHA-256. A stage of its own, so it is
# downloaded once, not on every code change. Override YOLO_MODEL_URL/_SHA256 for another
# model (and set the detector's `model` and `class_names` parameters).
FROM ${ROCKY_MINIMAL_IMAGE} AS models
ARG YOLO_MODEL_URL=https://raw.githubusercontent.com/ebeutz/yolo_vk/f9ef2ca2966ef238f8629375aad88cd3b62be0c268e7ce3331c10f12f171c10f/models/yolo26n_384x640.onnx
ARG YOLO_MODEL_SHA256=81534bf2316938957e8d0835c7fa515106d12703a90dc5c6fa19003fef110d19
RUN mkdir -p /opt/robocar/models \
 && curl -fsSL --retry 3 -o /opt/robocar/models/yolo26n_384x640.onnx "$YOLO_MODEL_URL" \
 && echo "$YOLO_MODEL_SHA256  /opt/robocar/models/yolo26n_384x640.onnx" | sha256sum -c -

###############################################################################
# The OAK-D build is split so that DepthAI-Core is not rebuilt for every change:
#   oakd-toolchain  Rust, clang and the C/C++ build tools; no ROS, so a ROS change does not
#                   touch anything below except oakd-build-1
#   oakd-skeleton   the workspace with every .rs file replaced by a stub
#   oakd-deps       compiles the depthai crate (DepthAI-Core, OpenCV, FFmpeg, ...) against
#                   the skeleton. Hours. Cached (cache-oakd-<key>) and, when its key
#                   changes, started from the previous image (OAKD_SEED): DepthAI-Core's
#                   CMake build in target/dai-build is reused incrementally
#   oakd-build-1    adds ROS, copies the real sources and compiles robocar-oakd: rclrs, the
#                   message crates and the robocar crates
FROM ${ROCKY_MINIMAL_IMAGE} AS oakd-toolchain

ARG BUILD_JOBS=4
# Build tools for DepthAI-Core and vcpkg. Python and perl are needed by some vcpkg ports
# (OpenCV, OpenSSL); they stay in the build stages. libclang is for autocxx.
RUN microdnf -y --setopt=install_weak_deps=0 install epel-release \
 && microdnf -y --setopt=install_weak_deps=0 --enablerepo=crb install \
      rust cargo gcc gcc-c++ clang clang-devel make cmake ninja-build git-core \
      pkgconf-pkg-config ca-certificates curl zip unzip tar perl python3 nasm \
      autoconf automake autoconf-archive libtool openssl-devel kernel-headers patch \
      bison flex findutils \
 && microdnf clean all
# vcpkg has no prebuilt tools for arm64 Linux: use the system cmake/ninja/git/curl.
# Dynamic calibration (a prebuilt closed library) and the events manager (cloud upload)
# are not needed on the car.
# Rocky 10's clang (22) rejects libnop's headers, which GCC accepts:
# "a template argument list is expected after a name prefixed by the template keyword".
# Downgrade that check for the bindgen (libclang) parse of the DepthAI headers.
ENV VCPKG_FORCE_SYSTEM_BINARIES=1 \
    VCPKG_MAX_CONCURRENCY=${BUILD_JOBS} \
    DEPTHAI_DYNAMIC_CALIBRATION_SUPPORT=0 \
    DEPTHAI_ENABLE_EVENTS_MANAGER=0 \
    BINDGEN_EXTRA_CLANG_ARGS="-Wno-missing-template-arg-list-after-template-kw" \
    CARGO_HOME=/root/.cargo \
    CARGO_TARGET_DIR=/src/target
WORKDIR /src

FROM oakd-toolchain AS oakd-skeleton
COPY Cargo.toml Cargo.lock ./
COPY crates/ crates/
# ("{ }", not "{}": find -exec would replace "{}" with the file name)
RUN find crates -name '*.rs' -exec sh -c 'echo "fn main() { }" > "$1"' _ {} \;

FROM oakd-toolchain AS oakd-noseed
RUN mkdir -p /src/target /root/.cargo/registry

FROM ${OAKD_SEED} AS oakd-seed

FROM oakd-toolchain AS oakd-deps
ARG BUILD_JOBS=4
COPY --from=oakd-seed /src/target/ /src/target/
COPY --from=oakd-seed /root/.cargo/registry/ /root/.cargo/registry/
COPY --from=oakd-skeleton /src/Cargo.toml /src/Cargo.lock /src/
COPY --from=oakd-skeleton /src/crates/ /src/crates/
# Only the depthai crate: it needs no ROS, and this builds the same units (same features,
# same hashes) that `cargo build -p robocar_oakd` uses later.
# The target dir and the cargo registry stay in this layer (no cache mounts): oakd-build-1
# needs both to find the dependencies up to date. vcpkg's intermediate build trees are
# deleted to keep the layer small; the installed libraries and DepthAI-Core stay.
# On failure, show vcpkg's own logs: cargo only reports that the build script failed.
RUN --mount=type=cache,target=/root/.cache/vcpkg \
    { cargo build --release --locked -p depthai -j ${BUILD_JOBS} \
      || { for f in target/dai-build/*/vcpkg-manifest-install.log \
                    $(ls -t target/dai-build/*/vcpkg/buildtrees/*/*.log 2>/dev/null | head -n 4); do \
             echo "===== $f"; tail -n 80 "$f"; done; exit 1; }; } \
 && rm -rf target/dai-build/*/vcpkg/buildtrees target/dai-build/*/vcpkg/downloads \
           target/dai-build/*/vcpkg/packages \
 && du -sh target /root/.cargo/registry

# OAKD_DEPS is the oakd-deps stage, or a published copy of it.
FROM ${OAKD_DEPS} AS oakd-build-1

ARG BUILD_JOBS=4
ARG ROS_DISTRO=jazzy
# ROS: the development tree and the system libraries it links against (from EPEL and CRB).
COPY --from=ros /opt/ros/${ROS_DISTRO} /opt/ros/${ROS_DISTRO}
RUN microdnf -y --setopt=install_weak_deps=0 --enablerepo=crb install \
      $(cat /opt/ros/${ROS_DISTRO}/.runtime-rpms) \
 && microdnf clean all
# What rclrs and ros-env read to find ROS and the message packages.
ENV ROS_DISTRO=${ROS_DISTRO} \
    ROS_VERSION=2 \
    AMENT_PREFIX_PATH=/opt/ros/${ROS_DISTRO} \
    LD_LIBRARY_PATH=/opt/ros/${ROS_DISTRO}/lib
COPY Cargo.toml Cargo.lock ./
COPY crates/ crates/
# COPY keeps the files' own (checkout) times, which can be older than the stub build:
# touch them so cargo rebuilds the robocar crates. depthai-sys is normally reused as it is;
# if cargo does rerun it ("Compiling depthai-sys"), it reuses DepthAI-Core's CMake build.
RUN find crates -name '*.rs' -exec touch {} + \
 && cargo build --release --locked -p robocar_oakd -j ${BUILD_JOBS} \
 && mkdir -p /out/oakd \
 && cp target/release/robocar-oakd /out/oakd/ \
 && find target/release -maxdepth 1 -name '*.so*' -exec cp -P {} /out/oakd/ \; \
 && ls -l /out/oakd \
 && if ldd /out/oakd/robocar-oakd | grep 'not found'; then \
      echo "robocar-oakd cannot find the libraries above" >&2; exit 1; fi
# depthai-sys links FFmpeg and libusb dynamically, next to the binary ($ORIGIN rpath).
# Record which system RPMs the binary and those libraries need at runtime.
RUN ldd /out/oakd/* | awk '$3 ~ "^/" {print $3}' | grep -v -e '^/out/' -e '^/opt/ros/' | sort -u \
      | xargs -r rpm -qf --qf '%{NAME}\n' | sort -u > /out/oakd-rpms \
 && echo "robocar-oakd runtime RPMs:" && cat /out/oakd-rpms \
 && ! grep -q '^python' /out/oakd-rpms \
 && { grep -aq 'no OAK-D on USB' /out/oakd/robocar-oakd || { echo "robocar-oakd is the stub build" >&2; exit 1; }; }

FROM base AS oakd-build-0
RUN mkdir -p /out/oakd && : > /out/oakd-rpms

FROM oakd-build-${WITH_OAKD} AS oakd-build

###############################################################################
FROM base AS runtime

ARG ROS_DISTRO=jazzy
# Sound for robocar-audio (ALSA, espeak-ng for speech; alsa-utils for `aplay -l`) and the
# GPU for robocar-detector (the Vulkan loader and Mesa's drivers, among them v3dv for the
# Pi 5's VideoCore VII). None of them needs Python.
# PipeWire and WirePlumber carry the sound to a Bluetooth speaker (pipewire-libs has the
# bluez5 plugin and its codecs), or to the wired card while it is away; pipewire-alsa makes
# ALSA's default device PipeWire's; pipewire-utils has pw-dump and pw-metadata, with which
# robocar-audio picks the speaker; bluez has bluetoothctl. The Bluetooth daemon is the Pi's
# own, reached over the host's D-Bus (/run/dbus, mounted by the unit and scripts/run.sh).
RUN microdnf -y --setopt=install_weak_deps=0 install \
      alsa-lib alsa-utils espeak-ng vulkan-loader mesa-vulkan-drivers \
      pipewire wireplumber pipewire-alsa pipewire-utils bluez \
 && microdnf clean all \
 && ! rpm -q python3 python3-libs
COPY container/sound/pipewire.conf /etc/pipewire/pipewire.conf.d/90-robocar.conf
COPY container/sound/wireplumber.conf /etc/wireplumber/wireplumber.conf.d/90-robocar.conf
# PipeWire's socket, for the server and its clients (robocar-audio, wpctl, pw-dump).
ENV PIPEWIRE_RUNTIME_DIR=/run/pipewire
RUN mkdir -p /run/pipewire
# Mesa caches the compiled GPU kernels here (about 20 s to compile on a cold start);
# /var/lib/robocar is a host directory in scripts/run.sh and the Quadlet unit, so the
# cache, the routes and the music survive container restarts.
ENV MESA_SHADER_CACHE_DIR=/var/lib/robocar/cache/mesa
RUN mkdir -p /var/lib/robocar/routes /var/lib/robocar/cache /var/lib/robocar/calibration \
 && for m in idle manual cruise caution stopped arrived; do mkdir -p /var/lib/robocar/music/$m; done
COPY --from=models /opt/robocar/models/ /opt/robocar/models/
COPY --from=ros /opt/ros-runtime /opt/ros/${ROS_DISTRO}
COPY --from=nodes-build /opt/robocar/bin/ /opt/robocar/bin/
COPY --from=oakd-build /out/ /tmp/oakd/
RUN if [ -s /tmp/oakd/oakd-rpms ]; then \
      microdnf -y --setopt=install_weak_deps=0 --enablerepo=crb install $(cat /tmp/oakd/oakd-rpms) \
      && microdnf clean all; \
    fi \
 && if [ -e /tmp/oakd/oakd/robocar-oakd ]; then \
      cp -a /tmp/oakd/oakd /opt/robocar/oakd \
      && ln -s ../oakd/robocar-oakd /opt/robocar/bin/robocar-oakd; \
    fi \
 && rm -rf /tmp/oakd \
 && ! rpm -q python3 python3-libs
RUN ! find /opt/ros/${ROS_DISTRO}/lib /opt/robocar -type f \( -name '*.so*' -o -perm -u+x \) \
        -exec ldd {} + 2>/dev/null | grep 'not found'
CMD ["robocar-bringup", "--config", "/etc/robocar/robocar.toml"]
