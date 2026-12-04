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
| `crates/robocar_bringup` | `robocar-bringup`: starts and supervises the nodes from `robocar.toml` (stands in for `ros2 launch`) |
| `config/robocar.toml` | Device rules and node parameters |
| `config/fastdds.xml` | Fast DDS profile (UDP only, so other containers on the Pi can see the topics) |
| `udev/99-robocar.rules` | Host udev rules: `/dev/robocar/<role>` symlinks and permissions |
| `deploy/robocar.container` | Quadlet unit: start at boot with systemd |
| `scripts/` | `build-image.sh`, `run.sh`, `install-host.sh`, `regen-ros-repos.sh` |

## Quick start (on the Pi)

```bash
git clone <this repo> ~/robocar-ros2-rust && cd ~/robocar-ros2-rust
```

```bash
scripts/build-image.sh            # ~1-2 h the first time on a Pi 5; BUILD_JOBS=2 on a 4 GB Pi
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
sudo scripts/install-host.sh      # udev rules, /etc/robocar config, Quadlet unit
```

```bash
sudo systemctl start robocar
```

The images can also be cross-built on an x86_64 machine with `qemu-user-static`
(`PLATFORM=linux/arm64 scripts/build-image.sh`), then moved with `podman save` / `podman load`.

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
* **Where Python still runs:** only in the `ros-build` stage, once per image build. colcon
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

Device access is set up: a udev rule (mode 0666 for vendor `03e7`), the live `/dev`
mount that survives the USB re-enumeration when depthai boots the MyriadX, and detection in
`robocar-ports`, which also shows the link speed (it is on a USB 2 port) and the power the
device asks for.

There is **no camera node yet**. Luxonis publishes depthai as C++ and Python only. The one
Rust binding (`depthai` 0.1.3 on crates.io) is marked experimental, targets Ubuntu, and
compiles all of DepthAI-Core from source through autocxx. It has not been tried on Rocky
or tested here. The options are an rclrs node on that crate, or a small C ABI shim over
depthai-core built in an extra image stage. Either way, mind the power warning in
HARDWARE.md (`X_LINK_ERROR` together with USB over-current): use a powered hub or Y-cable
before running heavier on-device models.

## Images

| Target | Contents | Size (x86_64 test build) |
|---|---|---|
| `ros-build` | Build stage only: compilers, Python venv, colcon, ROS sources | ~2 GB |
| `dev` (`:dev`) | Rocky 10 minimal, ROS 2 Jazzy core (with headers and Rust message crates), rustc/cargo/clippy/rustfmt 1.97 from Rocky AppStream | 839 MB |
| `runtime` (`:latest`) | Rocky 10 minimal, ROS 2 runtime libraries, robocar binaries | 172 MB |

Besides Rocky's minimal base, the runtime needs only glibc, libstdc++, libgcc, libatomic,
openssl-libs, zlib, libyaml, tinyxml2, spdlog and fmt. The build computes this list from
the libraries' `ldd` output and checks that every ROS library and robocar binary loads.

ROS 2 is built with `BUILD_TESTING=OFF`, tracing disabled (no lttng) and Fast DDS without
security. Adding a ROS package: `scripts/regen-ros-repos.sh <package>`, then rebuild.

## How this was tested

No robocar hardware was available, so the arm64 image has not been built yet and nothing has
run on the Pi. What was done, on x86_64 with the same Containerfile (Rocky publishes the
same packages for both architectures):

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

Still to check on the car: the arm64 build itself, real devices (`scripts/run.sh probe`), the
VESC and steering calibration, and the Xbox controller's axis mapping.

## Development

```bash
cargo test -p robocar_hw -p robocar_ports -p robocar_bringup   # anywhere, no ROS needed
```

The hardware protocols are unit-tested against fixtures: the CRC-checked sample packet from the
LD06 manual, CRC-16/XMODEM check values for the VESC, NMEA with interleaved RTCM, and a fake
sysfs laid out like the Pi's (including the lidar renumbering to `ttyUSB3`). The nodes need
ROS to build; compile them inside `scripts/run.sh dev`.
