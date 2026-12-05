# robocar-ros2-rust

ROS 2 Jazzy for the UCSD robocar (team 1), on **Rocky Linux 10 (arm64)**, with every node
written in **Rust** against the ROS 2 Rust bindings (**rclrs 0.8**, ros2-rust project).
The images used on the car contain **no Python**, and devices are found by USB identity, so
**serial port numbers never need to be configured**.

Hardware: see [HARDWARE.md](HARDWARE.md) (Raspberry Pi 5, VESC, LD06 lidar, OAK-D Lite,
Xbox controller over Bluetooth; the GNSS receiver on the car is not used).

The car follows the dashed yellow centre line of a track on its own (it learns the paint's
colour and its own steering trim by itself, by day and by night),
recognises people, vehicles, signs and traffic cones with the OAK-D Lite and YOLO on the Pi 5
GPU, stops for people in its path and resumes when they leave, goes around cones, slows and
stops for what the lidar and the camera's stereo depth see, plays music that fits the
situation, announces what it is doing, and is controlled from a phone website. See
[Autonomy](#autonomy), and [OBJECTIVES.md](OBJECTIVES.md) for the project objectives and how
each one is met.

## What's here

| Path | What |
|---|---|
| `OBJECTIVES.md` | The project objectives, and how and how far each one is met |
| `Containerfile` | Multi-stage podman build: ROS 2 Jazzy core from source → Python-free `dev` and `runtime` images |
| `ros/jazzy-rust-core.repos` | Pinned ROS 2 sources (rcl, Fast DDS, common messages, Rust message generator) |
| `interfaces/robocar_interfaces` | Custom messages (`VescState`, `Detection(s)`, `Clearance`, `SafetyStatus`, `TrackLine`, `NavStatus`), compiled into the image with Rust bindings |
| `crates/robocar_hw` | Hardware library, no ROS: sysfs port discovery, VESC / LD06 / joystick protocols |
| `crates/robocar_autonomy` | Autonomy library, no ROS: the yellow line finder and its self-calibrating colour, the line follower (pure pursuit) and its steering trim calibration, lidar clearance and gap finding, safety governor, camera geometry and self-calibration, cone colour detector, music and announcement policy |
| `crates/robocar_ports` | `robocar-ports`: list, resolve, probe devices; generate udev rules |
| `crates/robocar_nodes` | rclrs nodes: `robocar-vesc`, `robocar-ld06`, `robocar-joy`, `robocar-teleop`, `robocar-safety`, `robocar-navigator` |
| `crates/robocar_vision` | `robocar-detector`: the track's yellow line in every frame, YOLO on the Pi 5 GPU + traffic-cone colour detector, with OAK-D stereo distances (AGPL-3.0, links yolo_vk) |
| `crates/yolo_vk` | The yolo_vk inference engine (WGSL kernels on wgpu/Vulkan), vendored from [ebeutz/yolo_vk](https://github.com/ebeutz/yolo_vk) (AGPL-3.0) |
| `crates/robocar_audio` | `robocar-audio`: situation music, voice announcements and the phone website; grown from [Autonomous-Robocar-Sound](https://github.com/ebeutz/Autonomous-Robocar-Sound) |
| `crates/robocar_oakd` | `robocar-oakd`: OAK-D Lite node on the experimental `depthai` Rust crate (optional image stage) |
| `crates/robocar_bringup` | `robocar-bringup`: starts and supervises the nodes from `robocar.toml` (stands in for `ros2 launch`) |
| `crates/robocar_sim` | `robocar-sim`: a simulated car for testing. It emulates the VESC, the lidar, the camera (with a track's yellow line painted on the floor, by day and by night) and the controller, the real nodes drive it through the scenarios in `crates/robocar_sim/scenarios`, and it judges what the car did. Not in the images |
| `config/robocar.toml` | Device rules and node parameters |
| `config/fastdds.xml` | Fast DDS profile (UDP only, so other containers on the Pi can see the topics) |
| `container/` | The image's entrypoint, and `sound/`: PipeWire and WirePlumber settings (sound through PipeWire, the Bluetooth speaker) |
| `udev/99-robocar.rules` | Host udev rules: `/dev/robocar/<role>` symlinks and permissions |
| `deploy/robocar.container` | Quadlet unit: start at boot with systemd |
| `scripts/` | `build-image.sh`, `run.sh`, `install-host.sh`, `regen-ros-repos.sh`; `ci-*.sh` for the CI build; `sim-matrix.sh` runs every simulator scenario |
| `.github/workflows/container.yml` | Builds and publishes the arm64 images to ghcr.io (see [Prebuilt images](#prebuilt-images)) |

## Quick start (on the Pi)

Use the **prebuilt images**: compiling on the Pi takes hours (ROS 2, the OAK-D libraries).
GitHub Actions builds them for arm64 on every push to `main` and publishes them on
ghcr.io (see [Prebuilt images](#prebuilt-images)). They are public, so no login is
needed. Pulling `:latest` gets everything: drivers, safety, navigation, the AI camera,
audio and the phone website. Only podman is needed on the Pi (Raspberry Pi OS:
`sudo apt install podman`).

**1. Get the repository.** It holds the scripts, udev rules and configuration (the
code itself is in the image):

```bash
git clone https://github.com/ebeutz/fall-2026-fnal-project-team-1.git ~/robocar && cd ~/robocar
```

If you already have it, update it instead:

```bash
cd ~/robocar && git pull
```

**2. Pull the image:**

```bash
export IMAGE=ghcr.io/ebeutz/fall-2026-fnal-project-team-1
```

```bash
sudo podman pull $IMAGE:latest
```

Without an OAK-D camera, or while the camera build is still running in CI, use the
image without the OAK-D node under the same name:

```bash
sudo podman pull $IMAGE:no-oakd && sudo podman tag $IMAGE:no-oakd $IMAGE:latest
```

**3. Stop the old ROS container**, if it is running (`robocar_team1`, see
[HARDWARE.md](HARDWARE.md)):

```bash
sudo podman stop robocar_team1
```

The lock these nodes take on a serial port keeps other robocar programs out, but not a
driver that does not ask for it: both containers are privileged and run as root, so the old
drivers can open the VESC's port next to the new ones, and both would command the motor.
The old stack also uses `ROS_DOMAIN_ID=1`, and whatever it publishes on `/cmd_vel` reaches
the VESC node directly, around the safety governor and the E-STOP. Start it again only to
look at topics (`ros2 topic echo`), with none of its launch files running.

**Check the devices** (optional, but useful the first time; do it before the service
runs: `probe` cannot open a port that a driver holds):

```bash
scripts/run.sh ports              # which device is which
```

```bash
scripts/run.sh probe              # does each device answer with the right protocol?
```

**4. Install it to start at boot.** This installs the udev rules,
`/etc/robocar/robocar.toml`, the data
folders in `/var/lib/robocar`, a kernel setting for the camera images
(`/etc/sysctl.d/90-robocar.conf`, see [Camera images over DDS](#camera-images-over-dds))
and the systemd (Quadlet) unit. On a Pi that had an older
version, `--force` replaces `robocar.toml` (the old one is kept as a backup; copy your
calibration values back into the new one):

```bash
sudo IMAGE=$IMAGE scripts/install-host.sh --force
```

```bash
sudo systemctl start robocar
```

```bash
journalctl -u robocar -f          # the logs of every node
```

To run in the foreground instead (Ctrl-C stops it; the motor is stopped first). Only one
of the two can run, so stop the service first (`sudo systemctl stop robocar`):

```bash
scripts/run.sh
```

`scripts/run.sh` uses `$IMAGE` if it is set, else the image of the installed unit.

**5. Open the website** on a phone on the same network: **http://\<pi-address\>:8000**.
It asks for no password: anyone who can reach the Pi on that network can use it, the
driving controls and the E-STOP included. Use a network only the team is on. It listens on
IPv6 as well (`listen = "[::]:8000"`): **http://[\<pi-ipv6-address\>]:8000**. On a Pi
without IPv6 it listens on IPv4 alone.

**6. Sound.** The Pi 5 has no headphone jack: use a USB speaker or DAC, or HDMI. Find
its name with `aplay -l` inside the container:

```bash
scripts/run.sh shell
```

Put the name or the card number in `alsa_card` under `[nodes.audio.params]` in
`/etc/robocar/robocar.toml` (the file belongs to root: `sudoedit /etc/robocar/robocar.toml`),
then restart:

```bash
sudo systemctl restart robocar
```

A Bluetooth speaker can play instead, with the wired one taking over while it is away:
pair it once on the Pi and put its address in `bluetooth_speaker` (see
[Bluetooth speaker](#bluetooth-speaker)).

**7. Music.** Copy mp3, ogg, wav or flac files into `/var/lib/robocar/music/<situation>/`
for `idle`, `manual`, `cruise`, `caution` and `stopped` (the folders belong to
root: `sudo cp`). They are picked up without a restart.

**8. Camera.** Nothing to measure: the camera calibrates itself while the car runs (see
[Automatic camera calibration](#automatic-camera-calibration)). The website's Camera
section shows its progress.

**9. Track.** Nothing to set either: stand the car on the track with the yellow line
ahead of it; the line's colour is learnt within seconds and the steering trim on the first
straights (see [Following the track's yellow line](#following-the-tracks-yellow-line-robocar-navigator)).
The website's Calibration section shows both, and *Recalibrate line colour* relearns the
colour when the light has changed a lot (the same track at night).

**Updating** after a new build on `main`. `install-host.sh` keeps your `robocar.toml` and the
unit's image, and refreshes the udev rules, `fastdds.xml` and the unit:

```bash
cd ~/robocar && git pull && sudo scripts/install-host.sh
```

```bash
export IMAGE=ghcr.io/ebeutz/fall-2026-fnal-project-team-1
sudo podman pull $IMAGE:latest && sudo systemctl restart robocar
```

```bash
sudo podman image prune -f        # delete the previous image (about 1 GB each)
```

Before the first autonomous drive, read [Autonomy](#autonomy): test with the wheels off
the ground, then drive slowly with someone holding the controller or the website's
E-STOP.

### Building the images yourself

Not recommended on the Pi. `scripts/build-image.sh` first pulls the stages CI already
compiled for the same inputs (see [Prebuilt images](#prebuilt-images)): the ROS 2 build
and, with the OAK-D node, its dependencies. Only the robocar code is then compiled, which
still takes a long time on a Pi. `WITH_OAKD=0` leaves the OAK-D node out, and on a 4 GB Pi use
`BUILD_JOBS=2`. If you changed the custom interfaces, only they are built, on the cached
ROS 2 core. `ROS_ARTIFACTS=build ROS_CORE=build` compiles ROS 2 locally instead (about an
hour on a Pi 5), and `OAKD_DEPS=build OAKD_SEED=none` compiles DepthAI-Core and OpenCV
locally, which takes hours. Each variable also takes an image reference, to use a copy you
built or pulled yourself:

```bash
scripts/build-image.sh
```

The images can also be cross-built on an x86_64 machine with `qemu-user-static`
(`PLATFORM=linux/arm64 scripts/build-image.sh`), then moved with `podman save` / `podman load`.
Without `IMAGE`, `scripts/run.sh` and `install-host.sh` use the image of the installed unit,
or the locally built `localhost/robocar-ros2-rust:latest` if no unit is installed. To move
a car from the prebuilt image to your own build:

```bash
sudo IMAGE=localhost/robocar-ros2-rust scripts/install-host.sh
```

## Prebuilt images

GitHub Actions builds the images natively on an arm64 runner
([`.github/workflows/container.yml`](.github/workflows/container.yml)). It runs on every
push to `main` (changes to Markdown files alone do not trigger it), on `v*` tags, and on
demand from the Actions tab (*container* → *Run workflow*). The workspace tests run in the
`dev` image (`scripts/ci-test.sh`), and each runtime image is smoke-tested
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

Without a camera there is no line to follow and nobody looks for people: the navigator
waits ("waiting: no line data from the camera"). The controller drives as usual.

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
robocar-ports probe           # VESC firmware + voltage, LD06 packet rate, joystick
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
* **Stale `ld06.yaml` (`/dev/ttyUSB1`, which is the GNSS receiver).** Not used here. Stop the
  `robocar_team1` container before this one starts. The port lock (`flock`) only keeps out
  programs that take it too (these nodes and `robocar-ports`, which report the port as busy
  and keep retrying). A driver that just opens the port gets it as well: the tty's exclusive
  mode (TIOCEXCL) does not apply to root with `CAP_SYS_ADMIN`, that is, to anything in a
  privileged container. The two then take bytes from each other: both see garbage, and both
  command the VESC.

## Nodes and topics

All nodes run in `ROS_DOMAIN_ID=1` with Fast DDS (the Jazzy default), so the existing Jazzy
container and any Jazzy machine on the network see the topics. They can publish too:
`robocar-vesc` obeys any `cmd_vel` or `commands/...` message on the domain, whoever sends it.
Only `robocar-safety` may publish those, so never run another stack's teleop or driving
nodes on domain 1 while the car is on the ground.

| Node (executable) | Publishes | Subscribes |
|---|---|---|
| `vesc` (`robocar-vesc`) | `vesc/state` (robocar_interfaces/VescState), `battery` (BatteryState), `odom` (Odometry), `/tf` (optional) | `cmd_vel` (Twist: `linear.x` m/s, `angular.z` steering angle rad), `commands/motor/{duty_cycle,current,brake,speed}`, `commands/servo/position` (Float64) |
| `lidar` (`robocar-ld06`) | `scan` (LaserScan, frame `laser`, ~10 Hz; one horizontal plane) | |
| `joy` (`robocar-joy`) | `joy` (Joy) | |
| `teleop` (`robocar-teleop`) | `cmd_vel/teleop` (remapped from `cmd_vel`) while the dead-man button (LB) is held | `joy` |
| `oakd` (`robocar-oakd`) | `oakd/rgb/image_raw` (Image, `rgb8`), `oakd/stereo/depth` (Image, `16UC1` mm, aligned to rgb) | |
| `safety` (`robocar-safety`) | `cmd_vel` (the only node that drives the VESC), `clearance` (Clearance), `safety/status` (SafetyStatus) | `cmd_vel/teleop`, `cmd_vel/nav`, `scan`, `scan/depth`, `detections`, `safety/estop` (Bool) |
| `navigator` (`robocar-navigator`) | `cmd_vel/nav`, `nav/status` (NavStatus) | `track/line`, `odom`, `scan`, `scan/depth`, `detections`, `safety/status`, `nav/command` (String) |
| `detector` (`robocar-detector`) | `track/line` (TrackLine: the yellow line, every frame), `detections` (Detections), `detections/image` (optional, annotated), `scan/depth` (LaserScan: obstacles from the stereo depth), `camera/calibration` (String) | `oakd/rgb/image_raw`, `oakd/stereo/depth`, `scan`, `odom`, `camera/calibration/reset`, `track/line/reset` (String) |
| `audio` (`robocar-audio`) | `nav/command`, `safety/estop`, `camera/calibration/reset`, `track/line/reset` (from the website) | `nav/status`, `safety/status`, `detections`, `track/line`, `camera/calibration`, `announce`, `tts_request` (String) |

Safety: `robocar-vesc` turns a zero speed into a zero speed set-point, which makes the VESC
brake (zero current would only release the motor and let the car coast). It sends the same
stop if no motor command arrives for `cmd_timeout` (0.5 s), and on SIGINT/SIGTERM before it
exits; the VESC releases the motor after its own timeout (1 s). `robocar-teleop` sends one zero
command when LB is released or when `joy` goes quiet for `joy_timeout` (0.5 s), then goes quiet
itself. `joy` goes quiet when the controller's device disappears, which is not when the radio
link does: a Bluetooth controller that is switched off or out of range keeps its device for a
while (with BlueZ 5.73 to 5.76 for good), `robocar-joy` goes on repeating its last state, LB and
throttle included, and **the car drives on**. `idle_timeout` in `[nodes.joy.params]` stops the
repeating after that long without an event from the controller; it is off (0) as shipped,
because a controller held still sends no events either. Until it is set and tried on the car,
the website's E-STOP is what stops a car whose controller is gone. `robocar-safety`
sits between every driver and the VESC: see [Autonomy](#autonomy).

**Calibrate before driving:** `speed_to_erpm_gain`, `steering_angle_to_servo_gain/offset` and
`servo_min/max` in `robocar.toml` start from common F1TENTH values, not measurements of this car.
Parameters can be changed live with `ros2 param set` from any Jazzy machine on the domain. The
joystick axis numbers depend on the Bluetooth driver (xpadneo or hid-microsoft), so check them
with `robocar-ports joy-test`.

### Camera images over DDS

The camera node and the detector are two processes, and Fast DDS is set to UDP only
(`config/fastdds.xml`), so every frame crosses the loopback interface: a 768 kB colour image
and a 512 kB depth image, each cut into 64 kB datagrams and sent as one burst, 15 times a
second. Linux gives a UDP socket 208 kB of receive buffer by default. In a test between two
nodes on one machine (x86_64, not the Pi) that dropped about half of the datagrams on
arrival: the colour image took about 12 ms, after resends, and 13 to 22 % of the depth
images never arrived. `fastdds.xml` therefore asks for a 4 MB receive buffer, with which
nothing was lost and both images arrived in about 1 ms. The kernel only grants what
`net.core.rmem_max` allows: `scripts/install-host.sh` raises it
(`/etc/sysctl.d/90-robocar.conf`), and the container prints a warning at start if it is
too low.

The nodes on the car find each other through the loopback interface, with or without
Wi-Fi. A laptop only sees nodes that were started while the Pi's network interface was
up: Fast DDS looks at the interfaces once, when a node starts. If the
Wi-Fi came up after the service did, `sudo systemctl restart robocar` (with the car
stopped) makes the topics visible to the laptop.

## Autonomy

```
 OAK-D ── robocar-oakd ── image, depth ──▶ robocar-detector (yellow line, YOLO on GPU, cone colours)
                                                   │ track/line, detections (class, distance, in_path)
                                                   ▼
 VESC ─── robocar-vesc ── odom ─────┬──▶ robocar-navigator ── cmd_vel/nav ──┐
 LD06 ─── robocar-ld06 ── scan ─────┘    (follow the line: pure pursuit,     │
                            │             steering trim, go around cones)    ▼
                            └──────────────────────────────────────▶ robocar-safety ── cmd_vel ──▶ robocar-vesc
 Xbox ─── robocar-joy ─── robocar-teleop ── cmd_vel/teleop ─────────▶ (people, clearance, e-stop)
                                                                             │ safety/status
 phone ── http://<pi>:8000 ── robocar-audio ◀── nav/status, track/line, detections
           (start/stop, E-STOP, recalibrate, music, volume, speech) ── nav/command, safety/estop
```

Everything that decides how the car drives is in `crates/robocar_autonomy` (plain Rust, no ROS,
unit tested with simulated drives); the nodes only move data in and out.

### Safety (`robocar-safety`)

The only node that publishes `cmd_vel`. Each cycle (20 Hz) it takes the teleop command (wins
while LB is held) or else the navigator's, and limits the speed:

- **Lidar and depth clearance**: the free distance is measured along the arc the car will
  actually drive at the commanded steering angle, against the lidar points plus the camera's
  depth obstacles (see [below](#what-the-lidar-cannot-see-use-the-cameras-depth-too)), through a band as wide as the car plus `margin`. The speed
  is cut to what can still stop `stop_distance` short of the nearest point
  (`v·reaction_time + v²/(2·decel) = room`), so the car slows as it closes in and stops before
  touching anything. The age of the points (a lidar revolution, plus the time since it
  arrived) is added to `reaction_time`. Reversing is checked against the points behind the
  car. `decel` and `reaction_time` are deliberately cautious: measure how the car really
  brakes before raising `decel` or lowering `reaction_time`.
- **The last decimetres**: the VESC regulates no speed below `s_pid_min_erpm` (900 by
  default, 0.195 m/s with the shipped gain) and brakes when asked for less. A limit at or
  below `min_speed` (0.2 m/s) is therefore a stop: the car stands about 0.12 m before
  `stop_distance`, or that much before `person_stop_distance`, and the status says
  STOP_OBSTACLE or STOP_PERSON. A slower command from the stick or the navigator is passed
  on as it is when nothing limits it.
- **People**: the car slows down for a person the camera reports in the path so as to be
  standing `person_stop_distance` from them, and stays stopped until the camera has shown the
  path clear for `person_hold` s. If the camera stops while a person is in the path the car
  stays stopped: engage and release the E-stop (then *Resume*) to go on.
- **E-stop**: `safety/estop` (the website's red button) holds the car at zero until released.
  It also pauses the drive: after the release the car stays where it is (the controller
  works again) until *Resume*.
- **No lidar**: if `scan` stops, speed is limited to `blind_speed` (0 by default: no driving).

`safety/status` says what it is doing (CLEAR, SLOW, STOP_OBSTACLE, STOP_PERSON, ESTOP, NO_SCAN)
and `clearance` gives free distances front, rear, left and right. This is a software safety
layer only: keep a hand on the controller (or the website's E-STOP) while testing.

### What the lidar cannot see: use the camera's depth too

The LD06 is a **2D lidar**: it spins one laser and measures distances in **a single
horizontal plane at its own mounting height**, all the way around the car. Anything entirely
below that plane is invisible to it: a curb, a low traffic cone, a wheel stop, a step down, a
ditch. So is anything entirely above it: a table top, a branch, the underside of a barrier.
On its own, the lidar can drive the car into those.

So the **stereo depth of the OAK-D Lite is used for obstacles too**. It sees the whole volume
in front of the car, about 70° wide and reliably to about 4 m. Each depth frame
`robocar-detector` places every depth pixel (on a grid) in the car frame with the camera
calibration, including its height above the floor. It reports:

- **Obstacles:** points between `depth_min_height` (5 cm, plus 1 cm per metre of distance
  for stereo noise) and `depth_max_height` (0.6 m) above the floor.
- **Drops:** with `detect_drops`, ground more than 12 cm below the floor, such as a step
  down or a ditch. The obstacle is put where the floor ends.

It publishes them as a virtual laser scan, `scan/depth` (1° sectors, origin on the rear
axle; a sector counts once it has at least 3 points, so stray pixels are ignored).
`robocar-safety` (`use_depth`) and `robocar-navigator` add these points to the lidar's, so the
car slows, stops or steers around a curb the same way as around a wall.

Limits:
- **Start:** `scan/depth` starts once the camera has found the floor, a few seconds after
  start (see [Automatic camera calibration](#automatic-camera-calibration)). Until then, and
  outside the camera's view (the sides and the rear), only the lidar plane is watched.
- **Stereo:** it needs texture and light. A blank wall, glass or darkness gives little depth.
- **Mounting:** mount the lidar low (about bumper height), so the plane it scans catches as
  much as possible.

### Following the track's yellow line (`robocar-navigator`)

The car follows the dashed yellow centre line painted on a track, round and round, from
*Follow the line* (*Start*) on the website until *Stop*. (It used to follow GPS routes; the
GNSS receiver never got a fix where the car drives, so the owner replaced them
with the line: see [OBJECTIVES.md](OBJECTIVES.md).) Nothing about the line, the light or
the car's steering is set by hand; three things are learnt and kept in
`/var/lib/robocar/calibration`, shown on the website, and can be learnt again with a button:

1. **The camera's height and tilt** from the floor in the stereo depth ([Automatic camera
   calibration](#automatic-camera-calibration)). The line can only be placed on the floor
   once the floor has been found; until then the navigator waits ("waiting: the camera has
   not found the floor yet").
2. **The line's colour** (`robocar-detector`, `line_colour_file`). Every colour frame is
   searched for the line (`robocar_autonomy::track_line`). Colours are measured relative to
   the floor around them, which takes out the colour and brightness of the light: sun,
   shade, dusk, sodium or LED street lights, lamps, and the camera's own exposure and white
   balance. A broad idea of yellow (the prior) finds the first dashes; marks count as line
   only if they lie flat on the floor (stereo depth) and are shaped like a line, so cones,
   shirts, bags and a yellowish patch of floor are not taken. From the line's own pixels the
   finder learns this paint's colour in about a second, then follows slow changes of light
   by itself. The prior keeps orange, white and grey out of the learnt colour however long
   it runs. A big change (the same track at night after calibrating by day) is caught by
   itself when the learnt colour no longer finds a line the prior still clearly sees, and by
   hand with **Recalibrate line colour** on the website: with the car standing on the track,
   the learnt colour is dropped and learnt again from the next frames that show the line; the
   page shows "learning" and then "done" (about 1 to 2 s), or "No yellow line in view" when
   there is none. One colour model, relative to the floor, rather than one per lighting
   condition picked by image brightness: the floor-relative colour changes little between
   lights, a choice between stored profiles would itself be a fragile threshold, and the
   model relearns in a second.
3. **The steering trim** (`robocar-navigator`, `steering_file`). A servo that is not centred
   makes the car run beside the line on straights; on straight stretches (the line straight
   for two metres, the car on it) the average steering is the servo's error and is added to
   the trim, until it settles (website: "learnt"). It also lengthens the lookahead of a car
   that weaves. *Relearn steering trim* on the website starts again from zero.

**Driving.** The line is turned into points on the floor in the car frame (`track/line`),
carried between frames by the odometry, and followed by pure pursuit with a lookahead that
grows with speed (`lookahead_min`, `lookahead_gain`, `lookahead_max`). The speed is
`cruise_speed` on straight line, lower in curves (`max_lateral_accel`: a 2 m bend at 1.5 m/s
at most) and when little line is in view. 2 m is about the tightest bend a track for this car
should have: the camera (69° wide) loses the line out of the side of the image in tighter
ones, and the servo turns the car on a circle of about 1 m.

**Line out of sight.** Worn paint, glare, a gap between dashes: the car goes on along the
line it remembers (SEARCHING, `search_speed` after `gap_time`). After `search_distance`
(1.5 m) without seeing it the car stops (LOST) and says so: "stopped: the line is gone; going
on when it is seen again", and goes on by itself once the line is seen in `found_frames`
frames in a row. With no line in view at *Start*: "stopped: no line in view (put the car on
the track with the line ahead of it)". At the end of an open line the car stops the same way.

**Obstacles.** A traffic cone or any other lidar or depth return in the path within
`avoid_distance` (1.2 m) makes the navigator leave the line (AVOIDING, at `avoid_speed`): it
drives the steering circle that is free for longest and turns least from the line, goes no
further than `avoid_max_offset` (1 m) from it, and comes back once the way along the line is
clear. Something is in the way when it is within `margin` (0.15 m) of the car's side; the
detour keeps `avoid_margin` (0.25 m) beside the car. With no way around the car stands
("blocked: no way around, waiting") until the way along the line is clear, or until *Stop*,
*Pause* and *Resume*, or *Start*: blocked stays blocked.

**People.** A person in the path makes the safety node stop the car; the navigator reports
WAITING ("waiting: person in the path") and drives on by itself once the person has left. It
does not go around people. The car also waits while nobody looks for people:
`robocar-detector` publishes its frames also while its model is still loading and after it
has failed, and no frames at all while the camera is away; to the lidar a person is then an
obstacle like a cone. So when no frame the model has seen has arrived for 1 s the car holds
(WAITING, speed 0) with "waiting: the camera is not looking for people", or "waiting: the
camera's model has not loaded yet, nobody is looking for people", and goes on by itself when
the model looks again. `require_people_check = false` switches this off.

**E-STOP** pauses the drive: after the release the car stays where it is until *Resume*.

`nav/command` (std_msgs/String) is the text interface the website uses, and works from any
Jazzy machine too: `start`, `pause`, `resume`, `stop`, `speed <m/s>`, `steering reset`. The
line colour is learnt again on any String published on `track/line/reset`, the camera's
calibration on `camera/calibration/reset`.

### The AI camera (`robocar-detector`)

`robocar-detector` runs **YOLO26n on the Pi 5 GPU** through
[yolo_vk](https://github.com/ebeutz/yolo_vk) (WGSL compute shaders on wgpu/Vulkan, Mesa
`v3dv`), on the OAK-D Lite colour image, and recognises people, bicycles, cars, motorbikes,
buses, trucks, traffic lights, stop signs and animals (the `classes` parameter). The COCO
model has no traffic-cone class, so a colour detector finds orange/red cones as well (and a
custom model with a `cone` class can be set with `model` and `class_names`). Each detection
gets its distance from the OAK-D stereo depth inside its box (without depth: from where it
stands on the floor, or from its size), its bearing, its position in the car frame, and
whether it is in the car's path. The camera calibrates itself (below).

The model (`yolo26n_384x640.onnx`, 10 MB) is downloaded at image build and checked by SHA-256.
The first start compiles the shaders (cached in `/var/lib/robocar/cache`). If the GPU or the
model is not available, the node keeps running with the line finder and the cone detector
only; the car then waits, as it does until the model has loaded (`require_people_check`,
under [Following the track's yellow line](#following-the-tracks-yellow-line-robocar-navigator)).

yolo_vk is AGPL-3.0, and is vendored in `crates/yolo_vk` (its repository uses SHA-256 git
objects, which cargo cannot fetch). The `robocar-detector` binary is therefore AGPL-3.0;
the other crates keep their own licences.

### Automatic camera calibration

Distances, bearings and the "in path" decision depend on where the camera is and how it
sees. Measuring that by hand is error-prone, so `robocar-detector` learns it while the car
runs (`auto_calibrate = true`, the default):

- **Height and tilt from the floor.** About once a second the lower part of the stereo
  depth image is fitted with a plane (RANSAC). A plane that is level across and below the
  camera is the floor: its orientation gives the camera's tilt, its distance the camera's
  height. Walls and obstacles fail the test and are skipped. The median of the last 25
  floor fits is used.
- **Field of view, aim and position from the lidar.** Every object the camera sees with
  stereo depth (a person, a cone, a car, a dog) is looked up in the lidar scan where the
  camera puts it. When the lidar has a return there, the pair (image column and depth on
  one side, lidar position on the other) is a calibration sample. Once there are 30
  samples spread over several bearings and distances, a robust least-squares fit finds the
  horizontal field of view, the yaw (how far left or right the camera points) and the
  distance ahead of the rear axle that make the camera agree with the lidar. Mismatches,
  such as someone who moved between the frame and the scan, are given no weight. The fit
  refines every 15 new samples. Samples are taken only while the car is slow (below
  0.4 m/s) and the scan is fresh.
- **Uses.** Every detection's position uses the calibration. Objects with no stereo depth
  (too far, no texture) get their distance from where the bottom of their box meets the
  floor, which works better than guessing from their size.

The calibration is saved in `/var/lib/robocar/calibration/camera.json` (at most every 30 s)
and loaded at the next start. The website's Camera section shows it, for example "field of
view 68.2°, aimed 1.4° left, 0.41 m ahead of the rear axle; 0.21 m high, tilted 7.5° down
(from the floor); aligned to the lidar from 86 matches (4 cm RMS)". The same text is
published on `camera/calibration`.

**To calibrate quickly:**
1. Put the car on the floor (not on a stand) in an open space.
2. Have someone walk slowly across in front of it, at 1–4 m, from one side of the view to
   the other. Cones placed at different angles work too.
3. A minute is usually enough.

After moving or remounting the camera, press **Recalibrate camera** on the website (or
publish any String on `camera/calibration/reset`) with the car standing on the floor: the
learnt values are deleted and learnt again; height and tilt come back from the floor within
a few seconds, and the page shows progress and the result. The floor is found in the
stereo depth, which needs texture and light: recalibrate the camera by day, and at night
only if the camera has been moved (the line colour's button is the one for the dark). `hfov_deg`, `camera_x`, `camera_height` and `camera_pitch_deg` in
`robocar.toml` are only the starting values. `auto_calibrate = false` keeps those values
fixed.

The lidar is the reference: the camera is aligned to it, so `lidar_x` in `robocar.toml`
(the lidar's position ahead of the rear axle) should be about right.

### Sound and the phone website (`robocar-audio`)

Grown from [Autonomous-Robocar-Sound](https://github.com/ebeutz/Autonomous-Robocar-Sound)
(same Rust web server and request checks, music player and espeak-ng speech), with
the driving controls added. Open **http://\<pi\>:8000** on a phone on the same network. There
is no password: anyone on the network can use the page. Only the page itself can send
commands, so a web page from another site open on the phone cannot. The page has:

- a large **E-STOP** button (and release, which works 3 seconds after the last tap on either
  button: the release button appears where the E-STOP button was, and a double tap must not
  undo the stop)
- **Track**: *Follow the line* / pause / resume / stop, cruise speed, and what the car is
  doing (following, searching, lost, going around, waiting, and why), whether the line is in
  view and how far the car is from it
- **Calibration**: the line colour (learning or learnt, with a swatch of the colour) with
  *Recalibrate line colour*, and the steering trim (learning or learnt, in degrees) with
  *Relearn steering trim*; a recalibration shows its progress and result on the page
- what the camera sees, with distances, and the camera calibration with *Recalibrate camera*
- typed messages to speak, quick phrases, and an on/off switch for announcements
- music: situation music on/off, a track list, play/pause/stop, volume

**Situation music**: put music files (mp3, ogg, wav, flac) in
`/var/lib/robocar/music/<situation>/` for `idle`, `manual`, `cruise`, `caution` (slowing or
going around something, the line out of sight) and `stopped` (person, obstacle, line lost).
A track has no destination, so there is no "arrived". The music changes when
the situation has lasted a few seconds; files directly in `music/` are used when a folder is
empty. **Announcements** ("Following the track.", "Person ahead. Stopping.", "Thank
you. The path is clear. Resuming.", "Obstacle ahead. Going around it.", "I have lost the line.
Stopping.", "Found the line again.", "Stop sign ahead.") are spoken between the music: it
pauses while the car speaks. Other nodes can speak by publishing a String on `announce` or `tts_request`.

The Pi 5 has no headphone jack: use a USB speaker or DAC, or HDMI audio, and set `alsa_card`
(`scripts/run.sh shell`, then `aplay -l`). The page says which speaker plays (under Music).

The sound goes through PipeWire, which runs in the container under `robocar-bringup`
(`[nodes.pipewire]` and `[nodes.wireplumber]`): `robocar-audio` plays to ALSA's default
device, which is PipeWire's, and PipeWire sends it to the chosen speaker. It is chosen
every 2 seconds: the Bluetooth speaker when it is connected, else the card in `alsa_card`
(empty: the card PipeWire prefers). Whatever is playing moves to it. `pipewire = false`
plays straight to `alsa_card` as before, without Bluetooth (set `enabled = false` in the
two PipeWire sections too, which would otherwise hold the card).

### Bluetooth speaker

The speaker is paired once, on the Pi, with `bluetoothctl`; there is no pairing on the
website. The container has no Bluetooth daemon of its own: its PipeWire plays through the
Pi's `bluetoothd`, over the host's D-Bus (the unit and `scripts/run.sh` mount `/run/dbus`
read-only). `scripts/install-host.sh` enables `bluetooth.service`. WirePlumber connects to
the Pi's D-Bus when it starts: if the container started without it, or the Pi's D-Bus was
restarted (a system upgrade), `sudo systemctl restart robocar`.

1. Switch the speaker on and make it discoverable (usually: hold its Bluetooth button until
   it blinks), then on the Pi:

   ```bash
   sudo bluetoothctl
   power on
   scan on            # wait for the speaker's name: note its address, AA:BB:CC:DD:EE:FF
   scan off
   pair AA:BB:CC:DD:EE:FF
   trust AA:BB:CC:DD:EE:FF
   connect AA:BB:CC:DD:EE:FF
   quit
   ```

   `trust` lets the speaker connect by itself later; the car also asks for it.
2. Put the address in `bluetooth_speaker` under `[nodes.audio.params]` in
   `/etc/robocar/robocar.toml` (`sudoedit`), keep `alsa_card` set to the wired speaker, and
   `sudo systemctl restart robocar`. The journal says `Bluetooth speaker ... connected`
   and `default speaker: <its name>`, and the website says `Speaker: <name> (Bluetooth)`.

**When the speaker goes away** (switched off, flat, out of range), the sound moves to the
wired speaker about 2 seconds after BlueZ notices the link is gone (a speaker walked out of
range can take BlueZ several seconds to notice), and the website says why
(`the Bluetooth speaker is away; connecting when it is back`). `robocar-audio` asks BlueZ
to connect it again every 5 seconds at first, then less often, up to once a minute; many
speakers also reconnect by themselves. When it is back, the sound moves to it at once, and
music that was playing goes on there. Speech in progress during a switch may be cut short.

What the website's note means:

| Note | What to do |
|---|---|
| `not paired with the Pi` | Pair and trust it (step 1). The address in `bluetooth_speaker` must be the speaker's |
| `the Pi's Bluetooth is off or missing` | `bluetoothctl list` shows no adapter: `sudo rfkill unblock bluetooth`, `power on` in `bluetoothctl` |
| `bluetoothd does not answer` | `sudo systemctl enable --now bluetooth` |
| `no D-Bus in the container` | The container runs without the host's `/run/dbus`: reinstall the unit (`scripts/install-host.sh`) |
| `connected but PipeWire has no sink for it` | Another sound server on the Pi took it (below). A few seconds after connecting this is normal |

**A Pi with its own sound server.** The desktop Raspberry Pi OS runs PipeWire and
WirePlumber in the logged-in user's session. That WirePlumber registers with the same
`bluetoothd`, takes the speaker, and the car's sound never reaches it.
`scripts/install-host.sh` warns about this. On the car, switch it off for every user:

```bash
sudo systemctl --global mask pipewire.socket pipewire.service wireplumber.service pipewire-pulse.socket pipewire-pulse.service
sudo reboot
```

(`unmask` undoes it.) The Lite image runs no sound server.

**The controller** is on the same Bluetooth adapter. A speaker that streams music, or that
the Pi keeps trying to reach while it is away, shares the radio with it; check that the
controller still answers at once with the speaker playing and with it switched off
([First drive](#first-drive-what-only-the-car-can-settle), step 14).

### Data on the Pi

`/var/lib/robocar` is mounted into the container: `music/<situation>/`,
`calibration/` (the camera's `camera.json`, the line colour's `line.json` and the steering
trim's `steering.json`) and `cache/`. A `routes/` folder from an older install is no longer
used. Upgrading from an older install: run
`sudo scripts/install-host.sh --force` once to get the new `robocar.toml` (the old one is saved
next to it with the date) and these folders, and copy your calibration
values back into it.

**Calibrate and test step by step**: car outline (`half_width`, `front_x`, `lidar_x`, ...) and
`wheelbase` in the safety and navigator sections (the camera calibrates itself, see
[Automatic camera calibration](#automatic-camera-calibration)); then check `safety/status`
and `clearance` with the car on a stand, then drive slowly (`cruise_speed` 0.5) in an open
area with someone at the controller.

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
  existing `robocar_team1` Jazzy container (with none of its own nodes or launch files
  running, see Quick start, step 3) or a laptop on the same domain. The topics are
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
| `runtime` (`:latest`) | Rocky 10 minimal, ROS 2 runtime libraries, robocar binaries, `robocar-oakd` with its FFmpeg/libusb libraries, the YOLO model, espeak-ng, ALSA, PipeWire and WirePlumber (with Bluetooth audio) and bluetoothctl, the Vulkan loader and Mesa drivers | 1.05 GB |
| `runtime` (`:no-oakd`) | The same without the OAK-D node (no camera, so the detector waits for images) | 703 MB |
| `models` | Build stage only: downloads the YOLO26n model from yolo_vk and checks its SHA-256 | 10 MB |
| `oakd-toolchain`, `oakd-deps`, `oakd-build` | Build stages only: clang, vcpkg, DepthAI-Core, OpenCV; produce `robocar-oakd` | several GB |

Besides Rocky's minimal base, the runtime needs only glibc, libstdc++, libgcc, libatomic,
openssl-libs, zlib-ng-compat, libyaml, tinyxml2, spdlog and fmt. The build computes this list from
the libraries' `ldd` output and checks that every ROS library and robocar binary loads. The
autonomy nodes add alsa-lib, alsa-utils, espeak-ng, vulkan-loader and mesa-vulkan-drivers,
and the sound server pipewire, wireplumber, pipewire-alsa, pipewire-utils and bluez (none of
them needs Python). The sound server and BlueZ add 28 MB to the image.

ROS 2 is built with `BUILD_TESTING=OFF`, tracing disabled (no lttng) and Fast DDS without
security. Adding a ROS package: `scripts/regen-ros-repos.sh <package>`, then rebuild.

## How this was tested

No robocar hardware was available, so nothing has run on the Pi or against real devices.
The arm64 images are built and smoke-tested by CI on GitHub's arm64 runners (see
[Prebuilt images](#prebuilt-images)). Before that, on x86_64 with the same Containerfile
(Rocky publishes the same packages for both architectures):

* `podman build` of every stage, from scratch: ROS 2 Jazzy (94 packages, about 7 min on 4
  cores), the `dev` image, the `runtime` image.
* Smoke test in the `runtime` image with emulated devices on ptys (an LD06 stream, a GNSS receiver's NMEA with
  RTCM bytes mixed in, a VESC that answers COMM_GET_VALUES and COMM_FW_VERSION):
  `robocar-bringup` started all five nodes there were then (nine now).
  * `/scan` at 10 Hz, `/fix` and `/odom` all correct.
  * `cmd_vel` became SET_RPM and SET_SERVO_POS frames.
  * The 0.5 s timeout and SIGTERM both zeroed the motor current. (Since then the node stops
    with COMM_SET_RPM 0, which brakes; `crates/robocar_nodes/tests/vesc_wire.rs` checks both on a pty.)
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

* Autonomy (safety, navigator, detector, audio and website): built in the `dev` image and
  unit-tested without hardware. The tests cover the line finder on synthetic camera images
  (dashed, solid, worn and curved lines; cones, a yellowish floor patch, a yellow box and a
  crossing line beside or on it; day, shade, dusk, sodium and LED street lights, lamps,
  glare, noise and exposure changes), learning the line's colour from the prior and
  relearning it after a change of light, by hand and by itself, without drifting onto
  distractors, the steering trim converging on straights and not on curves, the line
  follower (pure pursuit, slower in curves, bridging gaps, stopping when the line is gone and
  going on when it is back, going around cones, blocked stays blocked, waiting for people,
  the E-STOP pausing), lidar clearance along steering arcs, gap finding, stopping speeds,
  obstacles and drops in synthetic depth images, cone detection on synthetic images, the
  camera self-calibration (floor fits on synthetic depth images, recovering a 7°
  field-of-view, 3° yaw and 7 cm position error from noisy camera/lidar matches with
  outliers), music and announcement choices, the choice of speaker, the website's forms, and
  the node command handling. The `runtime` image smoke test starts every node and PipeWire,
  checks the YOLO model, espeak-ng and the Pi's Vulkan driver are installed, that speech
  reaches a PipeWire sink, and that the website answers and refuses a command posted from
  another site's page. YOLO on the GPU, the speaker, the line on a real track and the
  stop-for-people behaviour have not run on the car.

* Deployment: the published arm64 `:latest` and `:no-oakd` images were run under QEMU with
  rootful podman and the unit's options (`--privileged --network host -v /dev:/dev`).
  `robocar-bringup` is PID 1, `podman stop` stops every node in under a second, and a
  killed node comes back after the growing delay. The Quadlet unit was dry-run with podman
  4.9's generator and its keys checked against the podman 5.4 manual (the version in
  Raspberry Pi OS trixie). `install-host.sh`, `run.sh` and the entrypoint ran in a container
  with stand-ins for systemctl, udevadm and podman. Image delivery over DDS, a network
  interface that comes up late, and who can open a serial port a driver holds were tried
  with small rclrs programs and the real nodes on ptys. None of it on the Pi.

* Sound through PipeWire (x86_64, no sound card, no Bluetooth: the test machine's kernel
  has none). In the `runtime` image, PipeWire and WirePlumber run under `robocar-bringup`
  with no D-Bus at all and with a private `dbus-daemon`, where WirePlumber's BlueZ monitor
  waits for `org.bluez`; `robocar-audio`'s speech plays through ALSA default to a PipeWire
  null sink in real time (the smoke test checks this on every image). The speaker choice
  was tried with null sinks carrying the properties PipeWire gives a USB card and a BlueZ
  speaker, music playing: the Bluetooth sink appearing took the music in about 30 ms; its
  removal moved it to the card in `alsa_card` after 2.1 s (WirePlumber waits 2 s for a
  Bluetooth speaker to come back); its return took it back at once; a PipeWire restart
  had the node playing again within 3 s. Pairing, `bluetoothd`, A2DP, reconnecting, the
  Pi's D-Bus policy seen from the container and the radio shared with the controller have
  not been tried (First drive, step 14).

* Drivers against emulated devices: `crates/robocar_nodes/tests` start the real
  `robocar-vesc`, `robocar-ld06`, `robocar-joy` and `robocar-teleop` binaries
  against a VESC and a lidar on ptys and a controller on a FIFO, and check
  the bytes on the wire and the messages published: a stop is COMM_SET_RPM 0 (also after
  the command timeout and on SIGTERM), nothing is replayed when the VESC reconnects, only
  complete lidar revolutions are published, a removed controller gives a zero command. The protocol code was read against the VESC firmware
  (bldc 6.05), the LD06 vendor driver and the kernel's joystick interface, and the parsers
  were fuzzed.
* Line following and safety in a closed loop: `crates/robocar_autonomy/tests/drive` drives
  a simulated car (actuator lag, a mis-trimmed servo, odometry error) with a 10 Hz lidar and
  a camera that reports the line as the line finder would (noise, dashes, worn paint,
  glare), through the same `TrackFollower` and governor as `robocar-navigator` and
  `robocar-safety`. 22 scenarios assert on what the car did: laps of ovals, a figure eight
  and sharp bends; the line lost and found; no line at the start; a camera that has not
  found the floor; a servo that pulls to one side; a cone and a wall on the line; a person
  stepping onto the track; each sensor or process stopping mid-drive; the controller
  taking over; the E-STOP, pause, resume and stop; driving at walls by hand.
* YOLO: the real model ran on Mesa's software Vulkan driver (lavapipe), in the engine alone
  and through `robocar-detector` over ROS, on 18 photographs. f16 and f32 gave the same 88
  detections. What the engine needs from the GPU was compared with the Pi's driver (v3dv)
  in Mesa 26.1.1, the version in the image, from Mesa's source: it has no f16 shaders, so
  the detector falls back to f32 there. A GPU that is missing, fails while loading or fails
  mid-run leaves cones and `scan/depth` running.
* Website: every control was pressed in Chromium at a phone's screen size, and 101
  requests were checked with curl (forged origins, oversized and stalled
  requests, route formats), with a stub car behind the website and with the real
  `robocar-safety`, `robocar-navigator` and `robocar-audio`. On the loopback interface
  the E-STOP answered within 16 ms with 200 stalled connections open.
* The whole stack on a simulated car: `robocar-sim` (`crates/robocar_sim`) puts a VESC and
  an LD06 on ptys, renders the OAK-D's colour and depth images of a floor with the track's
  dashed yellow centre line painted on it in `robocar-oakd`'s place, and plays the
  operator (the website's HTTP API, a controller behind `robocar-joy`). `robocar-bringup`
  starts the real nodes with the shipped `robocar.toml`; the real line finder in
  `robocar-detector` finds the line in those images (`--line oracle` publishes the ideal
  line instead), and each run is judged on where the simulated car really was against the
  painted line. The emulated VESC does what firmware 6.05 does where it matters: speed 0
  brakes, there is no speed below `s_pid_min_erpm`, the motor is released 1 s after the
  last command, and nothing steers while the servo output is off. 60 scenarios (and 8 for
  the VESC alone): laps of an oval, a figure eight, bends and an amber solid line; the
  line worn away, hidden by glare, beside other yellow things, in shadows; daylight,
  night under sodium and LED lamps, and a slow change from one to the other; the
  website's recalibrations pressed with the car standing on the track by day and at
  night, and with no line in view; a camera mounted off and a car that pulls to one side;
  cones on the line, a kerb, a drop, an overhang, a wall and a dead end; people stepping
  out, standing on the line and beside it; each node killed and each cable pulled while
  driving; the controller lost; the E-STOP, pause and resume. The last matrix, with the
  real line finder, got through 74 of its 80 runs before the test machine stopped; the
  rest, and the runs a fix touched, ran again afterwards, on the merged code. Every run
  did what its scenario file says: all passed but `line-small-oval`, the bend under
  [Known limits](#known-limits), which stops as expected. (The three runs that need the
  real YOLO model were not part of it.) Under glare that saturates the
  camera, `line-lost-and-found` lost the line, stopped, and went on when the glare was
  gone.
  * Measured there: the stack is ready 4.4 to 6.5 s after `robocar-bringup` starts, and
    has learnt the line's colour about 1 s later. On the 40 m oval at 1 m/s a lap takes
    40 s and the car keeps within 0.07 m of the line (0.02 m on average). Pressed at
    night, *Recalibrate line colour* had learnt the colour 0.8 s later under sodium lamps
    and 4.5 s later under LEDs with the camera recalibrated at the same time; then the car
    lapped within 0.07 m of the line. A tap on the website's E-STOP stops the car within 0.20 m;
    a pulled VESC cable lets it roll 0.68 m. It stands 2.75 m from a person who steps out
    ahead or stands on the line, passes cones 0.22 m away and stops 0.67 m before a wall.
  * A fault that showed only here and was fixed: with both recalibrate buttons pressed
    at once, the website said "No yellow line in view" while the camera's recalibration
    had not yet found the floor again. The line colour now says that it waits for the
    floor, and counts the time without a line from when the floor is back. Also seen
    here: glare that only brightens the floor does not hide the line, because its colour
    is judged against the floor around it.
  * `scripts/sim-matrix.sh <dev image>` runs it again: about two and a half hours, five
    with `--seeds 1,2,3`. The emulated devices are as good as what is known about the
    real ones, no better: the car's braking, the camera's colours at night and the
    lidar's returns outdoors are assumptions until measured.

None of this ran on the car. What only the car can settle is listed, in order, in
[First drive](#first-drive-what-only-the-car-can-settle).

### Known limits

What the tests showed and the software does not solve. Each is a decision for whoever
drives the car.

* **A silent controller is not a released controller.** If the controller stops sending
  while its device is still there (out of range, before the link times out), the last
  stick position stays in force: in the simulator the car drove 19 m on and was stopped
  by the wall ahead. `idle_timeout` in `[nodes.joy.params]` ends this, but a stick held
  still sends nothing either, so it is off until tried with the real controller (step 9
  below).
* **The website is not a dead-man's switch.** A phone that loses the Wi-Fi does not stop
  the car. And it has no password: anyone on the same network can drive the car from it.
* **Anything on ROS domain 1 that publishes `cmd_vel` drives the motor** past the safety
  governor, the old `robocar_team1` container included.
* **A person next to the path.** The car stops for people within 0.60 m of its path
  (`half_width` + `person_margin`) and passes those further out. The car does not drive
  around people: somebody who stays on the line holds it for as long as they stay.
* **Bends tighter than 2 m** take the line out of the side of the camera's view. In a
  1.6 m bend only half a metre of line is in view, often a gap between dashes: the car
  went on along the line it remembered, lost it, and stopped in the bend for good
  (`line-small-oval`). Paint the track with bends of 2 m radius or more.
* **The camera's aim (yaw) is not found from the floor.** A camera turned a few degrees
  makes the car run beside the line by about the lookahead times that angle (for 3°,
  5 cm on average and 12 cm at most), until the lidar alignment has seen objects to
  align on.
* **A VESC that hears nothing lets go.** If `robocar-vesc` dies or the USB cable comes
  off, the firmware keeps the last command for its timeout (1 s by default) and then
  releases the motor without braking: about 2 m at 1.2 m/s. A shorter timeout with a
  brake current is set in VESC Tool (step 5). The same release leaves the car free to
  roll on a slope after it has stopped.
* **The lidar and the depth camera see what reflects.** Glass, black surfaces and direct
  sunlight read as free space.
* **Speeds above 2 m/s** rest on a braking distance nobody has measured (step 16), and the
  VESC's speed controller overshot a 2.5 m/s command to 2.84 m/s in the simulator.

## First drive: what only the car can settle

Everything in [How this was tested](#how-this-was-tested) ran without the car. The steps
below are what that cannot show, in the order to do them. Each stage assumes the one before
it passed. Keep the wheels off the ground until stage 3.

### 1. The Pi, before the service starts

1. `grep VERSION_CODENAME /etc/os-release; podman --version`: Raspberry Pi OS trixie with
   podman 5.4 or later. Older podman has no Quadlet, and the unit will not exist.
2. Stop the old stack and keep it stopped: `sudo podman stop robocar_team1`, and check that
   nothing restarts it at boot (`sudo podman inspect robocar_team1 --format
   '{{.HostConfig.RestartPolicy.Name}}'`). While it runs, two programs read the same serial
   ports and both command the VESC; whatever it publishes on `/cmd_vel` drives the motor
   without passing the safety governor.
3. `sudo podman pull $IMAGE:latest`, then `scripts/run.sh ports` and `scripts/run.sh probe`:
   every device is found and answers.
4. `sudo IMAGE=$IMAGE scripts/install-host.sh --force`, then `sudo systemctl start robocar`.
   After 20 s: `journalctl -u robocar -b | grep -c ' exited: '` prints 0, and the journal
   has no `WARNING: net.core.rmem_max`.

### 2. On a stand: devices and stopping

5. **VESC settings** (VESC Tool). The node logs the firmware version. *Enable Servo Output*
   must be on (it is off by default in firmware 6: no steering at all without it). Note the
   app timeout and its brake current (defaults: 1000 ms, 0 A: if `robocar-vesc` dies or the
   USB cable comes off, the motor is released after 1 s and the car coasts; a shorter
   timeout with a brake current stops it instead), and `s_pid_min_erpm` (default 900: no
   speed below 0.195 m/s). `min_speed` under `[nodes.safety.params]` (0.2) has to be at
   or just above `s_pid_min_erpm / speed_to_erpm_gain`: change it with either number.
6. **Directions.** Positive speed turns the wheels forwards, positive steering turns them
   left, and the servo does not bind at either end.
7. **A stop is a brake.** From 1 m/s to zero, the wheels stop at once instead of spinning
   down.
8. **Controller.** `robocar-ports joy-test`: note the numbers of LB, RB, the left stick's
   up/down axis and the right stick's left/right axis, and set `enable_button`,
   `turbo_button`, `axis_throttle` and `axis_steering` under `[nodes.teleop.params]`. The
   shipped numbers fit the xpadneo driver; the kernel's own driver numbers them
   differently (LB 6, RB 7, right stick 2).
9. **Controller lost.** Hold LB and the stick, switch the controller off, and time until
   the wheels stop; repeat by walking out of range. If it takes more than a second, set
   `idle_timeout = 1.0` under `[nodes.joy.params]` and check that a steady stick still
   drives for 10 s.
10. **Losing parts.** While the wheels turn: `sudo systemctl stop robocar` (stop at once);
    `sudo podman exec robocar_rust pkill -KILL robocar-vesc` (stop within the VESC's
    timeout, node back after 2 s); pull the VESC's USB cable (stop within a second, and
    nothing moves when it is plugged in again).
11. **Website.** E-STOP stops the wheels; a second tap
    does not release it; Release works 3 s later; the car goes on only after Resume.
12. **Lidar direction.** Something 1 m ahead is at angle 0 in `scan`, something on the right
    at -90°; `clearance` agrees with hands held around the car. In open space
    `safety/status` is CLEAR: if not, a part of the car is outside the outline in
    `[nodes.safety.params]`.
13. **Camera and YOLO.** The journal says `GPU model ready: V3D ... (Vulkan) f32` (not
    llvmpipe) and, every 30 s, the model's time per frame (about 110 ms expected; the car
    waits whenever it is more than a second, see `require_people_check`). Note how long
    after boot the model is ready. `oakd` reports 15 fps for both streams after a minute.
    Stand 2 m ahead: `detections` has a person, `in_path`, at the right distance. Unplug
    and replug the camera: it comes back.
14. **Speaker.** `aplay -l` in the container, set `alsa_card`, press a quick phrase: the
    website says `Speaker: <card> (wired)` and the phrase is heard. Then the Bluetooth
    speaker ([Bluetooth speaker](#bluetooth-speaker)), with music playing:
    1. `scripts/install-host.sh` printed no warning about a sound server of the Pi's own,
       and `sudo podman exec robocar_rust wpctl status` lists the speaker's sink under
       Sinks, marked `*` (the default), after `sudo systemctl restart robocar`.
    2. The music and a quick phrase come from the Bluetooth speaker, and the website says
       `(Bluetooth)`. Note how late the speech is against the button press (Bluetooth
       adds a delay; the announcements should still come before the car reaches what
       they are about).
    3. Switch the speaker off: the music goes on from the wired speaker within a few
       seconds, and the website says the speaker is away. Switch it on: the music is back
       on it without anyone touching the Pi (at once if the speaker reconnects by itself,
       else at the car's next try: 5 s at first, up to a minute). Write down both times.
    4. Walk the speaker out of range and back: the same, and note the time BlueZ needs to
       notice the link is gone.
    5. Reboot the Pi with the speaker on: it plays without anyone running `bluetoothctl`.
    6. The controller with the speaker playing, and with the speaker switched off for a
       minute (the Pi keeps paging it): steps 8 and 9 still pass, and the wheels answer
       the stick without lag.
    7. `journalctl -u robocar -b | grep -c ' exited: '` still prints 0, and the journal
       shows no PipeWire or WirePlumber restarts.

### 3. On the floor, by controller

15. **Measure the car.** Outline (`half_width`, `front_x`, `rear_x`, `lidar_x`: the same
    four numbers under safety, navigator and detector), turning
    radius at full lock both ways (`max_steering = atan(wheelbase / radius)` of the wider
    side), servo offset until it runs straight, and 5 m driven against `odom`
    (`speed_to_erpm_gain`).
16. **Braking.** From 1, 2 and 2.5 m/s to zero: measure the distance. `decel` must not be
    more than the car really does, `reaction_time` not less than its delay. Until this is
    measured keep `max_speed` and `turbo_speed` at 2.0 or below.
17. **A wall.** Drive at a cardboard box at 0.5, 1 and 2 m/s with the stick held: the car
    stops 0.4 to 0.5 m short and `safety/status` says STOP_OBSTACLE. The same backwards.
18. **The floor and low things.** Standing on a flat floor for 10 s, `camera/calibration`
    gives the lens height within 1 cm and `scan/depth` is empty; braking and accelerating
    add no phantom obstacles. A 10 cm box at 1.5 to 2 m is in `scan/depth`. A real cone at
    1, 2 and 4 m is a `traffic cone`; somebody in an orange top is not.
19. **A person.** Walk into the path at 1 m/s: the car slows from about 4 m and stands
    about 3 m away, and drives on by itself when the path is clear. With the camera
    unplugged while somebody stands there, it stays. Then walk beside the path, 1 m and
    2 m from it: note where the car stops for you and where it passes.

### 4. On the track, by day

20. **The track.** A dashed or solid yellow centre line, 4 to 10 cm wide, bends of 2 m
    radius or more, and about a metre of free floor either side for going around cones.
21. **The line's colour, standing.** Put the car on the line, looking along it. The
    website's Calibration section goes from "learning" to "learnt" within a few seconds of
    the camera finding the floor, with a swatch of the paint's colour. Press
    *Recalibrate line colour*: "learning", then "done" within 2 s. Turn the car away from
    the line and press it again: "No yellow line in view". Check the Camera section's
    height and tilt against a tape measure.
22. **Things that are not line.** With the line learnt, walk past in yellow or orange
    clothes, put a cone beside the line and a yellow bag on it, and drive over any
    yellowish patches of the floor: the line in `track/line` (and the line drawn on the
    website) stays the painted one.
23. **First laps** at `cruise_speed` 0.5 with someone at the controller: the car follows
    the line round and round; the website shows how far it runs from the line (a few
    centimetres) and the steering trim learning on the straights, then "learnt". Then
    raise the speed to 1.0. Note the trim; *Relearn steering trim* and see it learnt again.
24. **Line out of sight.** Cover a metre of the line (a towel): the car goes on over it.
    Cover five metres: it stops within about 1.5 m of where the line ended, the website
    says "the line is gone", and it goes on by itself when the cover is lifted. Unplug the
    camera on the way: the car stands within a second ("waiting: no line data from the
    camera") and goes on when it is back.
25. **E-STOP on the track**, then walk the phone out of Wi-Fi range while the car drives:
    it keeps driving. The website is not a dead-man's switch; the controller's LB is.
26. **Cone on the line, then a person:** round the cone and back, keeping about 0.25 m;
    a person stepping onto the line ahead holds the car about 3 m away until they leave.
    A box across the whole track: the car reports that it is blocked and stays there.
27. **Sunlight, glass and black surfaces:** a lidar beam that does not come back reads as
    free space. Watch `scan` there before trusting it. Strong sun on the paint or wet paint
    can wash the line out: watch "Line seen" on the website on the brightest stretch.

### 5. On the track, at night

The simulator showed the line found and learnt again under dim, noisy, sodium and LED
light (see [How this was tested](#how-this-was-tested)); what the real camera does in the
dark it cannot show.

28. **The camera at night.** `robocar-oakd` leaves the OAK-D's auto exposure and auto white
    balance on (the `depthai` crate it uses has no camera controls yet): the right choice
    for a car that drives from day into night, but nobody has looked at its images in the
    dark. With the car on the track under the track's own lights, look at the website's
    camera view: the paint must be visibly yellow, not white (overexposed) or black. Note the
    frame rate in the journal (`oakd` reports it every minute): at night the camera may
    lengthen its exposure and lower the rate, and the image may smear at speed.
29. **Flicker.** Street lights and LED lamps flicker at 100 or 120 Hz: dark bands across
    the image move from frame to frame. If they show, note it; the line finder copes with
    some banding, a fixed anti-banding setting needs the camera controls above.
30. **Stereo depth in the dark.** The floor (camera calibration), the line's place on it,
    and `scan/depth` all come from the stereo depth, which needs light and texture: check
    that the Camera section still shows the floor at night and that `scan/depth` is not full
    of phantom obstacles. Do not press *Recalibrate camera* at night unless the camera has
    been moved: the floor may not be found again until it is light.
31. **Recalibrate at night.** Having learnt the line by day, park on the track at night and
    watch the website: the line colour either keeps finding the line or relearns by itself
    within a few seconds. Then press *Recalibrate line colour*: "done" within 2 s. Drive
    slow laps (0.5 m/s), then at `cruise_speed`. Repeat under every kind of light on the
    track (sodium, white LED, floodlights, lamp-lit corners, the darkest stretch).
32. **Glare and shadows.** By day: hard shadows across the line, and the sun low ahead.
    At night: headlights or a floodlight facing the camera. Note where the website says "Line not seen".

## Development

```bash
cargo test -p robocar_hw -p robocar_ports -p robocar_bringup -p robocar_autonomy   # anywhere, no ROS needed
cargo test -p robocar_audio --no-default-features   # music, speech, website; needs ALSA headers, no ROS
```

The hardware protocols are unit-tested against fixtures: the CRC-checked sample packet from the
LD06 manual, CRC-16/XMODEM check values for the VESC, and a fake
sysfs laid out like the Pi's (including the lidar renumbering to `ttyUSB3`). The nodes need
ROS to build; compile them inside `scripts/run.sh dev`.

The simulator drives the real nodes on a simulated car (see
[How this was tested](#how-this-was-tested)). It needs the `dev` image and no hardware:

```bash
scripts/sim-matrix.sh <dev image:tag> target/sim-runs/matrix --seeds 1          # every scenario once
scripts/sim-matrix.sh <dev image:tag> target/sim-runs/wall --only teleop-wall   # the scenarios with that in their names
```

One line per run says PASS, KNOWN (only what the scenario lists as a known failure) or FAIL.
Each run's directory has the nodes' log, the statuses over time and the car's true track. A
scenario is a TOML file in `crates/robocar_sim/scenarios`: the world (the track, its paint
and the light over time), what the
operator does and when, faults, and the criteria. Run the matrix after changing
`robocar-safety`, `robocar-navigator`, the line finder in `robocar-detector` or the defaults
in `robocar.toml`. `--line oracle` publishes the ideal line in the detector's place, to tell
the finder's part from the follower's.
