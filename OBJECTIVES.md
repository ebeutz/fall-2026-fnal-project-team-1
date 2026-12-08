# Project objectives

## Final project objective

Build an intelligent autonomous RC car that can navigate to a destination, understand its
surroundings, react to obstacles, and interact with people.

The objectives were first met on a Raspberry Pi 5 with ROS 2, an OAK-D Lite camera, an LD06
lidar and an external GNSS receiver. The car now runs as an Android app on a phone mounted on
the car: the phone's camera, GNSS, motion sensors and speaker take the place of those parts,
and the lidar is optional (an LD06 on USB, untested on a phone). The objectives below are the same; what meets them has changed.

### Core functionality

* **GPS:** Determine the car's location and autonomously follow a recorded route to a
  destination. Ideally allow using Google Maps or similar software to plot a path ahead of
  time.
* **AI camera:** Recognize people, traffic cones, vehicles, signs and other objects. Stop
  when a person is in its path, resume when the path is clear, and navigate around traffic
  cones.
* **Obstacles:** Measure distances to obstacles, determine available clearance and prevent
  collisions. (On the Pi this was the LiDAR's job.)
* **Intelligent audio:** Automatically play different music depending on driving
  situations and make voice announcements.
* **Phone website:** Control music, adjust volume and type custom messages for the car to
  speak. Use this repo as reference: <https://github.com/ebeutz/Autonomous-Robocar-Sound>,
  adding to it as needed.
* **Computer on the car:** Process sensor information and run the vehicle's software (was
  the Raspberry Pi 5; now the phone).
* **Communication:** Let all hardware and software components work together (was ROS 2;
  now threads of one app).

### Constraints

* Rust only: no Java, Kotlin or Python in the app or in the code written for this project.
* Commits carry no `Claude-Session:` lines.

## How each objective is met

What runs where, and how far each part has been tested. Details are in the
[README](README.md#autonomy). **Nothing has run on a phone or on the car yet**: everything
below was tested on a Linux machine without hardware (unit tests, the app's own logic, and
the car's control code driving a simulated car). How, and what that leaves open, is in the
README under [How this was tested](README.md#how-this-was-tested).

| Objective | Implementation | Tested |
|---|---|---|
| **GPS** | The phone's GNSS receiver, read through Android's LocationManager (`crates/robocar_android/src/jni/gnss.rs`), about one fix a second with its own accuracy, speed and course. The navigator (`crates/robocar_core/src/navigator.rs`) follows a route with pure pursuit; its position and heading come from a Kalman filter over the GPS fixes and course, the compass, the phone's gyroscope and the VESC's speed, and the gyroscope makes the car turn as asked. Routes can be drawn in **Google My Maps** (KML export), given as a **Google Maps directions link**, uploaded as GPX/GeoJSON or a lat,lon list, or **recorded** by driving the car along the path. They are stored in `Android/data/edu.ucsd.robocar/files/routes` on the phone. | Route import (every format) in unit tests. Closed-loop drives on a simulated car (`crates/robocar_core/tests/drive`) along straight, L-shaped, curved and looping routes, under GPS errors from none to a phone's (1 Hz, noise, a wandering bias, latency), with and without the gyroscope, through GPS outages and jumps. A real phone's GNSS has not been read |
| **AI camera** | The phone's back camera through NDK Camera2. **LibreYOLO9t (YOLOv9-T) with TensorFlow Lite** on the phone's NPU (NNAPI), GPU or CPU (`crates/robocar_vision`, `crates/robocar_tflite`): people, vehicles, signs, traffic lights and animals; a colour detector finds traffic cones. Each object's distance comes from where it meets the ground, with the camera's measured height and the tilt from the phone's gravity sensor; the field of view comes from the camera itself. A person in the path makes the safety governor **stop** the car; the route **resumes** on its own once the path has been clear for a second, and the navigator **steers around cones** and parked cars. Routes wait while the model is not looking for people. The phone's screen shows the picture with the objects found. | Cone detection and camera geometry in unit tests; the ONNX-to-TensorFlow Lite conversion checked against the ONNX reference (tract) op by op, and with the real model through TensorFlow Lite's library on Linux. In the simulated drives the car stood more than 2 m from a person stepping into its path and went on after they left, went around cones and a parked car, and did not move while the camera was off with a person in view. The NPU and GPU delegates and the real camera have not run |
| **Obstacles** | **Partly met.** There is no lidar and no depth camera on the phone. The safety governor (`crates/robocar_core/src/safety.rs`) measures the free distance along the arc the car is about to drive, against the objects the camera recognises (each a disc sized by its class), and limits the speed so the car can stop short of them. It handles the emergency stop, and does not drive while the camera is not delivering frames. **Without the optional lidar, walls, kerbs, posts and anything the model does not recognise are not seen**, nor is anything beside or behind the car. With an LD06 on USB (README, The lidar; untested on a phone) its points are obstacles too, all round at its height, forward and reversing. | Clearance along arcs and stopping speeds in unit tests. In the simulated drives the car, driven by hand at a parked car or a person at stick speeds of 1 to 3 m/s, also with a car slower to respond and with weaker brakes than assumed, stopped without contact. Without the lidar the Pi's wall, kerb and reversing scenarios fail (README, Known limits); with a simulated LD06 the car stops short of a wall ahead and reversing (`tests/drive/lidar.rs`) |
| **Intelligent audio** | `crates/robocar_audio` plays music from `music/<situation>/` on the phone (idle, manual, cruise, caution, stopped, arrived), chosen by the driving situation, through the phone's speaker. It speaks announcements with Android's text-to-speech, for example "Person ahead. Stopping.", "Thank you. The path is clear. Resuming." and "We have arrived at the destination." | Music and announcement choices in unit tests, for every change of state the car can report. Not heard on a phone yet |
| **Phone website** | Built from Autonomous-Robocar-Sound and served by the app on port 8000 (no password: keep it on a network only the team uses). It has music controls, volume, typed messages to speak and quick phrases, and an on/off switch for announcements. Added for driving: an **EMERGENCY STOP** button (the E-STOP); route start, pause, resume, stop and drive back; a route map with a Google Maps link; route upload and recording; what the camera sees; and the camera calibration. The phone on the car also has an emergency stop bar on its own screen, sharing the website's release rule. | Unit tests for forms, routes, the page and the emergency stop's 3-second release rule. Not served from a phone yet |
| **Computer on the car** | An Android phone (Android 9 or newer, 64-bit ARM): the app `crates/robocar_android`, a NativeActivity in Rust, built into an APK by `scripts/build-apk.sh` and by CI (`.github/workflows/apk.yml`). The VESC is on the phone's USB-C port (USB OTG), the controller on its Bluetooth. | The APK builds, and is checked with the Android SDK's own tools (aapt2, apksigner, zipalign) in CI. Not installed on a phone yet |
| **Communication** | One process: the camera, the GNSS, the gyroscope, the controller and the VESC link are threads that feed the car's 20 Hz control thread (`crates/robocar_core/src/car.rs`) through method calls. Leaving the app engages the emergency stop. | The control code is the same in the app and in the simulated drives. The app's threads and the Android services have only been compiled |
| **Rust only** | The app, the website, the model converter and the APK packer (`tools/apkpack`) are Rust. The app calls Android's Java services through JNI from Rust; there is no Java, Kotlin or Python source, and no Gradle. TensorFlow Lite is Google's prebuilt C library. Python runs only in the optional Linux build of TensorFlow Lite for host tests (XNNPACK's CMake scripts). | The manifest declares no code (`android:hasCode="false"`); the build has no Java step |

## Still to do on the car

The steps, in the order to do them, are in the README:
[First drive](README.md#first-drive-what-only-the-car-can-settle). In short:

* Install the APK on the phone; check the camera picture, the model's accelerator and its
  time per frame, the GNSS fixes and the voice.
* Check the VESC's own settings (servo output enabled, its timeout, its lowest speed), and
  that the phone opens it over USB.
* Check the controller's directions, and how long the car takes to stop when the controller
  goes out of range.
* Calibrate the VESC speed and steering, the car outline, and where the phone sits
  (`camera_x`, `camera_height`) in `robocar.toml`; check the distances on the screen
  against a tape measure.
* Drive routes with the phone's real GNSS accuracy, slowly at first, with someone holding
  the controller or the website's E-STOP, where there are no walls or kerbs to drive into.

What the software does not solve is listed under
[Known limits](README.md#known-limits).
