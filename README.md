# robocar-ros2-rust

ROS 2 Jazzy for the UCSD robocar (team 1), on **Rocky Linux 10 (arm64)**, with every node
written in **Rust** against the ROS 2 Rust bindings (**rclrs 0.8**, ros2-rust project).
The images used on the car contain **no Python**, and devices are found by USB identity, so
**serial port numbers never need to be configured**.

Hardware: see [HARDWARE.md](HARDWARE.md) (Raspberry Pi 5, VESC, LD06 lidar, CP2105 GNSS,
OAK-D Lite, Xbox controller over Bluetooth).

## What's here

| Path | What |
|---|---|
| `Containerfile` | Multi-stage podman build: ROS 2 Jazzy core from source → Python-free `dev` and `runtime` images |
| `ros/jazzy-rust-core.repos` | Pinned ROS 2 sources (rcl, Fast DDS, common messages, Rust message generator) |
| `interfaces/robocar_interfaces` | Custom messages (`VescState`), compiled into the image with Rust bindings |
| `crates/robocar_hw` | Hardware library, no ROS: sysfs port discovery, VESC / LD06 / NMEA / joystick protocols |
| `crates/robocar_ports` | `robocar-ports`: list, resolve, probe devices; generate udev rules |
| `crates/robocar_nodes` | rclrs nodes: `robocar-vesc`, `robocar-ld06`, `robocar-gps`, `robocar-joy`, `robocar-teleop` |
| `crates/robocar_oakd` | `robocar-oakd`: OAK-D Lite node on the experimental `depthai` Rust crate (optional image stage) |
| `crates/robocar_bringup` | `robocar-bringup`: starts and supervises the nodes from `robocar.toml` (stands in for `ros2 launch`) |
| `config/robocar.toml` | Device rules and node parameters |
| `config/fastdds.xml` | Fast DDS profile (UDP only, so other containers on the Pi can see the topics) |
| `udev/99-robocar.rules` | Host udev rules: `/dev/robocar/<role>` symlinks and permissions |
| `deploy/robocar.container` | Quadlet unit: start at boot with systemd |
| `scripts/` | `build-image.sh`, `run.sh`, `install-host.sh`, `regen-ros-repos.sh`; `ci-*.sh` for the CI build |
| `.github/workflows/container.yml` | Builds and publishes the arm64 images to ghcr.io (see [Prebuilt images](#prebuilt-images)) |

## Quick start (on the Pi)

The fastest way is to use the prebuilt images (see [Prebuilt images](#prebuilt-images)).
The repository is still needed for the scripts, udev rules and configuration:

```bash
git clone https://github.com/ebeutz/fall-2026-fnal-project-team-1.git ~/robocar && cd ~/robocar
```

```bash
export IMAGE=ghcr.io/ebeutz/fall-2026-fnal-project-team-1
```

```bash
sudo podman pull $IMAGE:latest
```

```bash
scripts/run.sh ports              # which device is which
```

```bash
scripts/run.sh probe              # does each device answer with the right protocol?
```

```bash
scripts/run.sh                    # start every node (Ctrl-C stops them; the motor is stopped first)
```

To start the nodes at boot instead:

```bash
sudo IMAGE=$IMAGE scripts/install-host.sh   # udev rules, /etc/robocar config, Quadlet unit
```

```bash
sudo systemctl start robocar
```

To build the images on the Pi instead of pulling them, skip the `export` and `pull` above
and run the build. `WITH_OAKD=0` leaves the OAK-D node out, and on a 4 GB Pi use
`BUILD_JOBS=2`. The build first pulls the stages CI already compiled for the same inputs
(see [Prebuilt images](#prebuilt-images)): the ROS 2 build and, with the OAK-D node, its
dependencies. Only the robocar code is then compiled on the Pi. If you changed the custom
interfaces, only they are built, on the cached ROS 2 core. `ROS_ARTIFACTS=build ROS_CORE=build`
compiles ROS 2 locally instead (about an hour on a Pi 5), and `OAKD_DEPS=build OAKD_SEED=none`
compiles DepthAI-Core and OpenCV locally, which takes hours. Each variable also takes an
image reference, to use a copy you built or pulled yourself:

```bash
scripts/build-image.sh
```

The images can also be cross-built on an x86_64 machine with `qemu-user-static`
(`PLATFORM=linux/arm64 scripts/build-image.sh`), then moved with `podman save` / `podman load`.

## Prebuilt images

GitHub Actions builds the images natively on an arm64 runner
([`.github/workflows/container.yml`](.github/workflows/container.yml)). It runs on every
push to `main` (changes to Markdown files alone do not trigger it), on `v*` tags, and on
demand from the Actions tab (*container* → *Run workflow*). Each image is smoke-tested
without hardware before it is published to GitHub Container Registry:

| Image | Contents |
|---|---|
| `ghcr.io/ebeutz/fall-2026-fnal-project-team-1:latest` | Runtime image with every node, including `robocar-oakd` |
| `ghcr.io/ebeutz/fall-2026-fnal-project-team-1:no-oakd` | Runtime image without the OAK-D node. Published first, so it is there even if the long OAK-D build fails |
| `ghcr.io/ebeutz/fall-2026-fnal-project-team-1:dev` | Development image: Rust toolchain, ROS 2 headers and message crates |

Every image also gets a tag pinned to its commit: `latest-<commit>`, `no-oakd-<commit>` and
`dev-<commit>`, with the first 12 characters of the commit hash. A `v1.2` tag also
publishes `:v1.2`, `:v1.2-no-oakd` and `:v1.2-dev`. The images are arm64 only.

The `cache-*` tags are internal, build caches rather than something to run:

| Tag | Stage | Holds | Key covers |
| --- | --- | --- | --- |
| `cache-roscore-<key>` | `ros-core` | ROS 2 Jazzy core (`/opt/ros`) | its stages in the Containerfile, `ros/jazzy-rust-core.repos` |
| `cache-ros-<key>` | `ros-artifacts` | ROS 2 with the custom interfaces, and the runtime tree | the `roscore` key, its stages, `interfaces/` |
| `cache-oakd-<key>` | `oakd-deps` | the `depthai` crate compiled: DepthAI-Core, OpenCV, FFmpeg, ... | the `oakdseed` key, its stages, depthai's entries in `Cargo.lock` |
| `cache-oakdseed-<key>` | `oakd-deps` | the latest `cache-oakd` image for a toolchain | the `oakd-toolchain` stage, the DepthAI version |

A key covers only the Containerfile lines of that stage (comments are ignored) and the
files it uses. `scripts/cache-key.sh <name>` prints a key; `scripts/cache-key.sh --show
<name>` prints what goes into it. What each kind of change rebuilds:

* Rust sources, other stages, comments, docs: nothing cached. CI compiles only the robocar
  crates, in minutes.
* `interfaces/`: only the interfaces, on the cached ROS 2 core (`cache-roscore`), in
  minutes.
* `ros/jazzy-rust-core.repos` or the ROS build stages: ROS 2, once (about 10 min in CI, an
  hour on a Pi 5). The OAK-D dependencies are unaffected: they contain no ROS.
  `robocar-oakd` is linked against the new ROS in the last step, as always.
* A new crate that `depthai` doesn't use: nothing cached.
* An update to one of depthai's dependencies in `Cargo.lock` (`cargo update`): the OAK-D
  stage starts from the previous one (`cache-oakdseed`) and recompiles only what changed.
  DepthAI-Core's CMake build is reused.
* A new `depthai` version or a change to the `oakd-toolchain` stage: DepthAI-Core from
  scratch, once (about 50 min in CI).

To rebuild a cache from scratch anyway, run the workflow by hand with *Rebuild the cached
ROS 2 build* or *Rebuild the cached OAK-D dependencies*, or bump `EPOCH_ROS` or `EPOCH_OAKD`
in `scripts/cache-key.sh`. Old `cache-*` tags can be deleted from the package page when
they are no longer needed.

**Using them.** `scripts/run.sh` takes the image from `IMAGE`. It runs `$IMAGE:latest`,
and `$IMAGE:dev` for `scripts/run.sh dev`:

```bash
export IMAGE=ghcr.io/ebeutz/fall-2026-fnal-project-team-1
```

```bash
sudo podman pull $IMAGE:latest
```

```bash
sudo podman pull $IMAGE:dev
```

```bash
scripts/run.sh probe
```

To run without the OAK-D node, tag `no-oakd` as `latest` locally. `robocar-bringup` then
skips `[nodes.oakd]` with a warning:

```bash
sudo podman pull $IMAGE:no-oakd && sudo podman tag $IMAGE:no-oakd $IMAGE:latest
```

**At boot.** `sudo IMAGE=$IMAGE scripts/install-host.sh` writes `Image=$IMAGE:latest`
into the Quadlet unit. Without `IMAGE` the unit runs the locally built
`localhost/robocar-ros2-rust:latest`. To update the car to the newest build:

```bash
sudo podman pull $IMAGE:latest && sudo systemctl restart robocar
```

To go back to a known-good build, pull its commit tag, tag it `latest` and restart:

```bash
sudo podman pull $IMAGE:latest-<commit> && sudo podman tag $IMAGE:latest-<commit> $IMAGE:latest
```

**Access.** The repository is public, but GitHub may create the container package as
private on its first publish. If so, `podman pull` answers `unauthorized` until the owner
makes it public, once, under *Danger Zone → Change visibility* in the package settings:
https://github.com/users/ebeutz/packages/container/fall-2026-fnal-project-team-1/settings. As a stopgap, log in
with a personal access token (classic) that has the `read:packages` scope:

```bash
sudo podman login ghcr.io -u <github-user>
```

## Port auto-configuration

Port numbers such as `ttyUSB0` change when devices are replugged (the lidar has also come up as
`ttyUSB3`). Nothing in this repository uses them. There are two layers:

1. **In the container (always on).** Every driver takes `port = "auto"`. At startup it walks
   `/sys/class/tty`, follows each port to the USB device that owns it, and picks the one
   matching its rule:

   | role | rule | today |
   |---|---|---|
   | `vesc` | USB `0483:5740` | `ttyACM0` |
   | `lidar` | USB `10c4:ea60` (CP2102) | `ttyUSB0` |
   | `gps` | USB `10c4:ea70` (CP2105), **interface 1** (NMEA only) | `ttyUSB2` |
   | `gps_rtcm` | USB `10c4:ea70`, interface 0 (NMEA + RTCM3) | `ttyUSB1` |
   | `joystick` | `/dev/input/js*` whose name contains "Xbox" | not connected |
   | `oakd` | USB `03e7:2485` / `f63b` / `f63c` | `/dev/bus/usb/...` |

   Only sysfs is used: no libudev, no udevd, and no `/run/udev` mount needed. If a device is missing, the node
   waits for it. If its port disappears, the node reconnects wherever the device comes back.
   Rules live in `robocar.toml` under `[devices.<role>]` and can add a USB `serial` (to
   choose between two identical adapters) or a fixed `path`.

2. **On the host (optional).** `robocar-ports udev-rules` turns the same rules into udev rules
   (`udev/99-robocar.rules`, kept in sync by a unit test) that create `/dev/robocar/vesc`,
   `/dev/robocar/lidar`, and so on, with `dialout` permissions. Useful for other tools on the
   host and for pinning `path = "/dev/robocar/lidar"` in the config.

`robocar-ports` commands:

```text
robocar-ports                 # list roles, USB serial ports (with by-id), joysticks, OAK-D state
robocar-ports resolve lidar   # print one path (exit 1 if missing), for scripts
robocar-ports env             # ROBOCAR_PORT_VESC=/dev/ttyACM0 ...
robocar-ports probe           # VESC firmware + voltage, LD06 packet rate, NMEA fix status, joystick
robocar-ports wait vesc lidar --timeout 30
robocar-ports joy-test        # print joystick axis and button numbers
robocar-ports udev-rules
```

Notes from HARDWARE.md that this handles:

* **`/dev` snapshot.** Podman copies `/dev` when the container starts. `scripts/run.sh` and the
  Quadlet unit bind-mount the live `/dev` instead, so devices plugged in later appear in the
  container without `mknod` or a restart. That covers a replugged lidar, the Bluetooth
  controller connecting after boot, and the OAK-D, which re-enumerates from `2485` to `f63b`
  when depthai boots it.
* **LD06 echo hang.** Ports are opened in raw mode with an exclusive lock as part of `open()`,
  so echo is never on. Do not run `stty` on the lidar port.
* **Stale `ld06.yaml` (`/dev/ttyUSB1`, which is the GPS).** Not used here. If the
  `robocar_team1` container is still running its own drivers, only one process can own each
  port. This container's nodes then report the port as busy and keep retrying until it is free.

## Nodes and topics

All nodes run in `ROS_DOMAIN_ID=1` with Fast DDS (the Jazzy default), so the existing Jazzy
container and any Jazzy machine on the network see the topics.

| Node (executable) | Publishes | Subscribes |
|---|---|---|
| `vesc` (`robocar-vesc`) | `vesc/state` (robocar_interfaces/VescState), `battery` (BatteryState), `odom` (Odometry), `/tf` (optional) | `cmd_vel` (Twist: `linear.x` m/s, `angular.z` steering angle rad), `commands/motor/{duty_cycle,current,brake,speed}`, `commands/servo/position` (Float64) |
| `lidar` (`robocar-ld06`) | `scan` (LaserScan, frame `laser`, ~10 Hz) | |
| `gps` (`robocar-gps`) | `fix` (NavSatFix), `vel` (TwistStamped, ENU), `time_reference` | |
| `joy` (`robocar-joy`) | `joy` (Joy) | |
| `teleop` (`robocar-teleop`) | `cmd_vel` while the dead-man button (LB) is held | `joy` |
| `oakd` (`robocar-oakd`) | `oakd/rgb/image_raw` (Image, `rgb8`), `oakd/stereo/depth` (Image, `16UC1` mm, aligned to rgb) | |

Safety: `robocar-vesc` sets the motor current to zero if no motor command arrives for
`cmd_timeout` (0.5 s), and on SIGINT/SIGTERM before it exits. `robocar-teleop` sends one zero
command when LB is released or the controller drops out, then goes quiet so an autonomy stack
can publish `cmd_vel`.

**Calibrate before driving:** `speed_to_erpm_gain`, `steering_angle_to_servo_gain/offset` and
`servo_min/max` in `robocar.toml` start from common F1TENTH values, not measurements of this car.
Parameters can be changed live with `ros2 param set` from any Jazzy machine on the domain. The
joystick axis numbers depend on the Bluetooth driver (xpadneo or hid-microsoft), so check them
with `robocar-ports joy-test`.

## Rust and Python

* **Bindings:** [rclrs](https://crates.io/crates/rclrs) 0.8 with
  [ros-env](https://crates.io/crates/ros-env) 0.3. Jazzy's `rosidl_core_generators` includes
  `rosidl_generator_rs`, so building ROS from source generates a Rust crate for every
  message package under `/opt/ros/jazzy/share/<pkg>/rust`. `ros-env` picks them up through
  `AMENT_PREFIX_PATH`. Nodes are built with plain `cargo build`: no colcon and no
  colcon-ros-cargo.
* **Where Python still runs:** only in the `ros-*` build stages, once per image build. colcon
  and the rosidl code generators are Python, and the build uses a throwaway venv pinned to
  Noble's versions; EPEL's empy 4 breaks Jazzy's templates. The `dev` and `runtime` images
  install no Python packages, and the Containerfile fails the build if `python3` ever gets
  in. Because colcon's `setup.bash` itself calls Python, the ROS environment is set through
  static `ENV` instead.
* **Consequence:** the Python CLI tools (`ros2 topic echo`, `ros2 launch`, rviz) are not in
  these images. `robocar-bringup` replaces launch. For introspection, run `ros2` from the
  existing `robocar_team1` Jazzy container or a laptop on the same domain. The topics are
  visible there because Fast DDS here is set to UDP (shared-memory transport only works
  between containers that share `/dev/shm`).

### Writing a new node

```bash
scripts/run.sh dev                # Rocky 10 + ROS + rustc/cargo, repo mounted at /workspace
```

```toml
# crates/my_node/Cargo.toml
[dependencies]
rclrs = "0.8"
ros-env = "0.3"
```

```rust
use rclrs::*;
use ros_env::sensor_msgs::msg::LaserScan;

fn main() -> Result<(), RclrsError> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("scan_listener")?;
    let _sub = node.create_subscription("scan", |scan: LaserScan| {
        println!("{} ranges", scan.ranges.len());
    })?;
    executor.spin(SpinOptions::default()).first_error()
}
```

Add the crate to the workspace and a `[nodes.<name>]` entry to `robocar.toml`, then rebuild
the image (or run `cargo build` inside `scripts/run.sh dev`). Custom messages go in
`interfaces/` (see [interfaces/README.md](interfaces/README.md)). They are generated at image
build time and used as `ros_env::<pkg>::msg::<Type>`.

## The OAK-D Lite camera

`robocar-oakd` (crate `crates/robocar_oakd`) drives the camera through **`depthai` 0.1.3**,
the experimental Rust binding to DepthAI-Core v3 on crates.io. Luxonis itself ships only C++
and Python. The node opens the camera, builds a pipeline and publishes:

* `oakd/rgb/image_raw`: colour camera (CAM_A), `rgb8`, frame `oakd_rgb_optical_frame`.
* `oakd/stereo/depth`: stereo depth from CAM_B/CAM_C, `16UC1` in millimetres (0 = no
  depth). It is aligned to the colour image by default (`align_depth`), so it shares that
  image's size and frame.

Defaults are 640x400 at 15 fps, because the camera is on a USB 2 port. The settings are in
`[nodes.oakd]` in `robocar.toml`. They are applied when the camera is opened, so a
`ros2 param set` takes effect at the next reconnect.

The node waits quietly until a `03e7` device is on USB. It reconnects with back-off after an
error or after `stall_timeout` (5 s) without frames, which is how it recovers from the
`X_LINK_ERROR`/over-current resets in HARDWARE.md. A powered hub or Y-cable is still the real
fix for those. On SIGINT/SIGTERM it closes the device, so the next process can open it.
Only one process can use the camera, so stop any other depthai program first.

Limitations of the binding (0.1.3):

* Frames are stamped with host time on arrival. Device timestamps are not exposed.
* No `camera_info` yet.

**Building.** depthai-sys compiles DepthAI-Core and, through vcpkg, its C++ dependencies
(OpenCV, FFmpeg, libusb, ...) from source. It needs clang and network access to GitHub. That
happens in the `oakd-deps` image stage. It runs on a toolchain stage without ROS and builds
only the `depthai` crate, against stub sources of the workspace. These are the same build
units `cargo build -p robocar_oakd` needs, so a ROS change or a code change leaves the
stage as it is. `oakd-build` then adds ROS and compiles rclrs, the message crates and the
robocar crates on top of it. Compiling the dependencies takes hours and about 15 GB of disk
on a Pi 5; add swap on a 4 GB board. CI publishes them (`cache-oakd-<key>`), and
`scripts/build-image.sh` pulls them instead of compiling when a matching copy exists.

The binary and the two shared libraries depthai-sys links dynamically (FFmpeg, libusb, built
without udev) go to `/opt/robocar/oakd`. The few system RPMs they need are added to the
runtime image from their `ldd` output, and the runtime image stays Python-free.

To leave the camera node out, use `WITH_OAKD=0 scripts/build-image.sh`. `robocar-bringup`
then skips `[nodes.oakd]` with a warning.

## Images

| Target | Contents | Size |
|---|---|---|
| `ros-tools`, `ros-core-build`, `ros-build` | Build stages only: compilers, Python venv, colcon, ROS sources; `ros-build` adds the custom interfaces | ~2 GB |
| `ros-core`, `ros-artifacts` | Build stages only: the installed ROS 2 tree alone, without and with the interfaces; published as `cache-roscore-<key>` and `cache-ros-<key>` | ~115 MB |
| `dev` (`:dev`) | Rocky 10 minimal, ROS 2 Jazzy core (with headers and Rust message crates), rustc/cargo/clippy/rustfmt 1.97 from Rocky AppStream | 839 MB |
| `runtime` (`:latest`) | Rocky 10 minimal, ROS 2 runtime libraries, robocar binaries, `robocar-oakd` with its FFmpeg/libusb libraries | 405 MB (arm64) |
| `runtime` (`:no-oakd`) | The same without the OAK-D node | 185 MB (arm64) |
| `oakd-toolchain`, `oakd-deps`, `oakd-build` | Build stages only: clang, vcpkg, DepthAI-Core, OpenCV; produce `robocar-oakd` | several GB |

Besides Rocky's minimal base, the runtime needs only glibc, libstdc++, libgcc, libatomic,
openssl-libs, zlib, libyaml, tinyxml2, spdlog and fmt. The build computes this list from
the libraries' `ldd` output and checks that every ROS library and robocar binary loads.

ROS 2 is built with `BUILD_TESTING=OFF`, tracing disabled (no lttng) and Fast DDS without
security. Adding a ROS package: `scripts/regen-ros-repos.sh <package>`, then rebuild.

## How this was tested

No robocar hardware was available, so nothing has run on the Pi or against real devices.
The arm64 images are built and smoke-tested by CI on GitHub's arm64 runners (see
[Prebuilt images](#prebuilt-images)). Before that, on x86_64 with the same Containerfile
(Rocky publishes the same packages for both architectures):

* `podman build` of every stage, from scratch: ROS 2 Jazzy (94 packages, about 7 min on 4
  cores), the `dev` image, the `runtime` image.
* Smoke test in the `runtime` image with emulated devices on ptys (an LD06 stream, NMEA with
  RTCM bytes mixed in, a VESC that answers COMM_GET_VALUES and COMM_FW_VERSION):
  `robocar-bringup` started all five nodes.
  * `/scan` at 10 Hz, `/fix` and `/odom` all correct.
  * `cmd_vel` became SET_RPM and SET_SERVO_POS frames.
  * The 0.5 s timeout and SIGTERM both zeroed the motor current.
  * The joystick node waited for a controller.
* Interop: from a stock Ubuntu `ros:jazzy` container on the same domain, `ros2 topic hz /scan`
  (9.7 Hz), `ros2 topic echo /fix`, `ros2 node list`, `ros2 param get/set` all worked against
  these nodes.

* OAK-D node: type-checked and clippy-clean against the real `depthai` 0.1.3 API, with unit
  tests for the frame conversion. On x86_64 this used depthai-sys's `no-native` mode,
  because the test sandbox could not download vcpkg's sources. The stub-dependency split
  (`oakd-deps` / `oakd-build`) was checked there too: after a code change only the robocar
  crates rebuild.
* CI on GitHub's arm64 runner: the full native build works. DepthAI-Core v3.6.1, its vcpkg
  dependencies (OpenCV, FFmpeg, libusb, ...) and the autocxx bindings build, and so does
  `robocar-oakd`. The first build of the dependencies took about 50 minutes. With
  `cache-oakd-<key>` published, a code change rebuilt and published all three images in
  17 minutes. The smoke test runs every image on the runner. In `:latest`, `robocar-oakd`
  loads its libraries, starts and waits for the camera. No real camera has been tried.

Still to check on the car: the images on the Pi, real devices (`scripts/run.sh probe`), the
OAK-D node with the camera, the VESC and steering calibration, and the Xbox controller's
axis mapping.

## Development

```bash
cargo test -p robocar_hw -p robocar_ports -p robocar_bringup   # anywhere, no ROS needed
```

The hardware protocols are unit-tested against fixtures: the CRC-checked sample packet from the
LD06 manual, CRC-16/XMODEM check values for the VESC, NMEA with interleaved RTCM, and a fake
sysfs laid out like the Pi's (including the lidar renumbering to `ttyUSB3`). The nodes need
ROS to build; compile them inside `scripts/run.sh dev`.
