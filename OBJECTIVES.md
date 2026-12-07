# Project objectives

## Final project objective

Build an intelligent autonomous RC car that can navigate to a destination, understand its
surroundings, react to obstacles, and interact with people.

### Core functionality

* **GPS:** Determine the car's location and autonomously follow a recorded route to a
  destination. Ideally allow using Google Maps or similar software to plot a path ahead of
  time. *Replaced by the owner:* the GNSS receiver never gets a fix where the car drives,
  so the car follows a track marked by a dashed yellow centre line instead (below).
* **AI Camera (OAK-D Lite):** Recognize people, traffic cones, vehicles, signs and other
  objects. Stop when a person is in its path, resume when the path is clear, and navigate
  around traffic cones. Use the Vulkan GPU port as reference at:
  <https://github.com/ebeutz/yolo_vk>
* **LiDAR:** Measure distances to obstacles, determine available clearance and prevent
  collisions.
* **Intelligent Audio:** Automatically play different music depending on driving
  situations and make voice announcements.
* **Phone Website:** Control music, adjust volume and type custom messages for the car to
  speak. Use this repo as reference: <https://github.com/ebeutz/Autonomous-Robocar-Sound>,
  adding to it as needed.
* **Raspberry Pi 5:** Process sensor information and run the vehicle's software.
* **ROS 2:** Allow all hardware and software components to communicate.

### Constraints

* Rust only: no Python in the images or in the code written for this project.
* Commits carry no `Claude-Session:` lines.

## How each objective is met

What runs where, and how far each part has been tested. Details are in the
[README](README.md#autonomy). Nothing has run on the real car yet: everything below was tested
in containers without hardware (unit tests, the real nodes against emulated devices, the
whole stack driving a simulated car, and the CI smoke test on GitHub's arm64 runners). How,
and what that leaves open, is in the README under
[How this was tested](README.md#how-this-was-tested).

| Objective | Implementation | Tested |
|---|---|---|
| **GPS → track line** (replaced by the owner: no GNSS fix where the car drives) | GNSS is not used. `robocar-detector` finds the track's dashed yellow centre line in the OAK-D colour image and places it on the floor with the camera calibration (`track/line`). It learns the line's colour by itself, relative to the floor around it, so one model holds by day, at night and under changing light; it relearns on its own when the colour stops matching, and the website's **Recalibrate line colour** relearns it on demand with the car standing still. `robocar-navigator` follows the line with pure pursuit, slows for bends, bridges a brief gap, stops and says so when the line is gone and goes on when it is found again; it learns the steering trim from how the car drives along the line. Both calibrations are kept in `/var/lib/robocar`, shown on the website and can be reset there | Line finding, the colour model (day, night, sodium and LED light, glare, other yellow objects), the follower and the trim in unit tests. In the simulator, with the real line finder on rendered camera images: laps of an oval, a figure eight, bends of 2 m radius and an amber solid line 0.02 to 0.12 m from the line (largest error, with the camera yawed 3°), 40 s laps of a 40 m oval at 1 m/s; the colour learnt about 1 s after the stack was ready; recalibrated by the website at night in 0.8 s (sodium) and 4.4 s (LED, with the camera recalibrated at the same time); a gradual change from day to night with no press; a car 10 % fast whose steering pulls 1.7° to the left, with the camera 4 cm higher and 4° down, learnt its trim and lapped within 0.074 m. A bend of 1.6 m radius is too tight (see the README's Known limits) |
| **AI camera** | `robocar-oakd` streams the OAK-D Lite colour and stereo depth images. `robocar-detector` runs **YOLO26n on the Pi 5 GPU through yolo_vk** (vendored in `crates/yolo_vk`). It recognises people, vehicles, signs, traffic lights and animals, and a colour detector finds traffic cones. Stereo depth gives each object's distance and whether it is in the path. The depth also covers the obstacles the single-plane lidar misses (see LiDAR). A person in the path makes `robocar-safety` **stop** the car; the navigator **resumes** on its own once the path is clear and **steers around cones**. The camera **calibrates itself** against the floor and the lidar. | Cone detection, camera geometry and self-calibration in unit tests; self-calibration against a simulated camera and lidar over ROS (it recovered the camera's field of view, aim, position, height and tilt); the model is in the image. The real model ran on a software Vulkan driver on 18 photographs, and in the simulator it stopped the car for a photographed person and let it go on afterwards; the car waits while the model is not looking. YOLO on the Pi 5 GPU has not run: the test machines have no Pi GPU |
| **LiDAR** | `robocar-ld06` publishes `scan`. The LD06 is a **2D lidar: it scans one horizontal plane at its mounting height**, so it misses anything entirely below or above that plane (curbs, low cones, steps down, overhangs). The **OAK-D Lite stereo depth is therefore used for obstacles as well**: `robocar-detector` turns it into `scan/depth` (obstacles above the floor and drops below it, about 70° ahead to 4 m), and both are merged. `robocar-safety` measures the free distance along the arc the car is about to drive, against the lidar and depth points, and limits the speed so the car can always stop short of an obstacle. It publishes `clearance` (front, rear, left, right) and handles the emergency stop. The navigator uses both to find a free gap around obstacles. | Clearance, gap finding, stopping speeds, and obstacles and drops in synthetic depth images in unit tests; over ROS, a 10 cm curb below the lidar plane (simulated) was seen at 1.81 m by `scan/depth`, and `robocar-safety` reported 1.36 m clear ahead of the bumper; the LD06 protocol against the manual's sample packet. In the simulator the car stopped 0.47 m before walls, passed cones, a kerb, a drop and an overhang with 0.30 m or more to spare, and stopped when the lidar was unplugged |
| **Intelligent audio** | `robocar-audio` plays music from `/var/lib/robocar/music/<situation>/`, chosen by the driving situation (idle, manual, cruise, caution, stopped; a track has no destination, so there is no "arrived"). It plays through a **Bluetooth speaker** paired on the Pi (PipeWire in the container, through the Pi's BlueZ), reconnects to it, and falls back to the wired output while it is away. It speaks announcements with espeak-ng, for example "Following the track.", "Person ahead. Stopping.", "Thank you. The path is clear. Resuming.", "I have lost the line. Stopping." and "Found the line again." | Music and announcement choices in unit tests, for every change of state the nodes can report; espeak-ng and PipeWire are in the image; the smoke test checks speech reaches a PipeWire sink, and switching between a (stand-in) Bluetooth speaker and the wired output was timed. Not heard on a real speaker yet, and Bluetooth has not run: the test machines have none |
| **Phone website** | Built from Autonomous-Robocar-Sound and served by `robocar-audio` on port 8000 (no password: keep it on a network only the team uses). It has music controls, volume, typed messages to speak and quick phrases, and an on/off switch for announcements. Added for driving: an **E-STOP** button; *Follow the line*, pause, resume, stop and the cruise speed; what the car is doing and where the line is; the line colour and the steering trim it has learnt, with **Recalibrate line colour** and **Relearn steering trim**; what the camera sees; and the camera calibration with **Recalibrate camera**. A recalibration shows its progress and result, or "No yellow line in view". | Unit tests for forms and the page; in the runtime image, the CI smoke test (a command posted from another site's page is refused). Earlier, every control was pressed in Chromium at a phone's screen size. In the simulator the website started, paused, resumed and stopped the car, changed its speed, and recalibrated the line colour and the camera with the car standing on the track, by day and by night (see the line-following row); its E-STOP was a motor command within tens of ms of the tap |
| **Raspberry Pi 5** | Rocky Linux 10 arm64 container images, prebuilt on GitHub's arm64 runners and published to ghcr.io. They run under podman with a systemd unit (`scripts/install-host.sh`). YOLO uses the Pi 5 GPU through Mesa's v3dv Vulkan driver. | The images are built and smoke-tested on arm64 in CI; not yet run on a Pi |
| **ROS 2** | ROS 2 Jazzy with the Rust bindings (rclrs). Every node is in Rust and uses Fast DDS on domain 1, so other Jazzy machines on the network see the topics. Custom messages are in `interfaces/robocar_interfaces`. `robocar-bringup` starts and supervises the nodes from `robocar.toml`. | All nodes start under bringup in the smoke test; earlier interop checks from a stock Ubuntu Jazzy container. In the simulator each node was killed while the car drove: the car stopped, bringup restarted the node and the car went on along the line (after the navigator itself was killed, once *Start* was pressed again) |
| **Rust only** | Every node, the website and the inference engine are Rust. The `dev` and `runtime` images install no Python, and the build fails if `python3` gets in. Python runs only inside the throwaway stages that build ROS 2 itself (colcon and the message generators). | Checked by the Containerfile and the smoke test |

## Still to do on the car

The steps, in the order to do them, are in the README:
[First drive](README.md#first-drive-what-only-the-car-can-settle). In short:

* Stop the old `robocar_team1` container, and check the VESC's own settings (servo output
  enabled, its timeout, its lowest speed).
* Run the images on the Pi with the real devices (`scripts/run.sh probe`).
* Set the controller's button and axis numbers, and decide `idle_timeout` after trying what
  the car does when the controller goes out of range.
* Calibrate the VESC speed and steering and the car outline in `robocar.toml`.
* Check YOLO's speed on the Pi 5 GPU: the car waits while it sees less than a frame a second.
* Let the camera calibrate itself with real scenes, and check that `scan/depth` sees curbs
  and steps down without stopping for the floor.
* Pair the Bluetooth speaker on the Pi and set `bluetooth_speaker` (and `alsa_card` for the wired fallback).
* Follow the real track's line, slowly at first, with someone holding the controller or
  the website's E-STOP: by day, then at night under the track's own lights (what the
  camera's auto exposure and white balance do in the dark, flicker, and whether the stereo
  depth still finds the floor), pressing *Recalibrate line colour* once the light has
  changed.

What the software does not solve is listed under
[Known limits](README.md#known-limits).
