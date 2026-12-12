# robocar (Android)

The software for the UCSD robocar (team 1) as an **Android app**, written entirely in
**Rust**. An Android phone mounted on the car takes the place of the Raspberry Pi 5: its
back camera, its GNSS receiver, its gyroscope and gravity sensor and its speaker replace the
OAK-D Lite, the external GNSS receiver and the Pi's USB speaker. The VESC stays, on the
phone's USB-C port. The Xbox controller stays, paired with the phone over Bluetooth. The
app is a NativeActivity in Rust: there is no Java, Kotlin or Python in it, and no Gradle in
the build.

The car drives a GPS route on its own (routes drawn in Google Maps or recorded by driving),
recognises people, vehicles, signs and traffic cones with LibreYOLO (YOLOv9-T) on the phone's NPU, GPU or
CPU (TensorFlow Lite), stops for people in its path and goes on when they leave, goes around
cones and parked cars (both as shipped: see [People and traffic cones](#people-and-traffic-cones)), plays music that fits the situation, announces what it is doing, and
is controlled from a website the phone serves. The phone's own screen shows what the camera
sees and has an emergency stop bar.

**Read [Known limits](#known-limits) before the car goes on the ground.** There is no depth
camera any more, and the lidar is optional: without it the car only avoids what its camera
model recognises. Walls, kerbs, posts and anything else the model has no name for are not
seen. An LD06 lidar on USB adds walls and posts at its height, ahead and behind
([The lidar](#the-lidar-optional)); its support has not run on a phone or with a real LD06.
And **nothing has run on a real phone yet**: [First drive](#first-drive-what-only-the-car-can-settle)
lists what has to be checked first.

Hardware: see [HARDWARE.md](HARDWARE.md). The project objectives and how far each one is met:
[OBJECTIVES.md](OBJECTIVES.md).

## In short

**Build** (Linux, with Rust and the Android NDK; see [Building the APK](#building-the-apk)):

```bash
scripts/build-apk.sh                      # → target/robocar.apk
```

Or take the `robocar-apk` artifact of the latest run of the *apk* workflow on GitHub
([CI](#ci)).

**Install** on the phone (USB debugging on), or copy the APK to the phone and open it there:

```bash
adb install -r target/robocar.apk
```

**Set up.** Open *Robocar* on the phone and allow the camera and the location. Plug the VESC
into the phone's USB-C port through a USB OTG adapter and allow USB access in the dialog.
Pair the Xbox controller with the phone in Android's Bluetooth settings. The dialogs put the
app in the background, which engages the emergency stop: tap the bar at the bottom of the
screen (RELEASE) once they are done. Mount the phone in landscape, either way round (its
USB port on the left or on the right), level across, with its back camera looking forward
and its screen towards the back of the car, and measure where it sits (`camera_x`,
`camera_height` in `robocar.toml`; see [Mounting the phone](#mounting-the-phone)).

**Drive.** Hold **LB** to drive (dead-man button), left stick up/down is the throttle,
right stick left/right the steering, **RB** is turbo, **B** is the emergency stop. Routes,
music and the emergency stop are on the website: **http://\<phone's Wi-Fi address\>:8000**
(the phone's screen shows the address); its drive page, **/drive**, drives the car from the
browser while a finger or a key is held ([Driving from the website](#driving-from-the-website)).

Before the first drive on the ground, go through
[First drive](#first-drive-what-only-the-car-can-settle): wheels off the ground first, then
slowly, with someone holding the controller.

## What's here

| Path | What |
|---|---|
| `OBJECTIVES.md` | The project objectives, and how and how far each one is met |
| `HARDWARE.md` | The phone, the VESC, the controller, how they connect, power |
| `LICENSE` | The WTFPL, the licence of everything here but `third_party/tiny_http/`, the models and `slides.pdf` ([License](#license)) |
| `NOTICE` | What the WTFPL does not cover: `third_party/tiny_http/`, the models, `slides.pdf` |
| `config/robocar.toml` | The configuration, packed into the APK and copied to the phone at first start; every key is documented there |
| `crates/robocar_android` | The app: a NativeActivity in Rust. `src/app` (start-up, threads, the screen, the controller, the emergency stop bar), `src/jni` (UsbManager, LocationManager, TextToSpeech, permissions, folders, called through JNI), `src/media` (NDK Camera2 and the motion sensors). `AndroidManifest.xml` |
| `crates/robocar_core` | The car as one process: the 20 Hz control thread, the controller, the safety governor, the navigator, the VESC driver, the obstacles from the camera. `tests/drive`: closed-loop drives on a simulated car |
| `crates/robocar_autonomy` | The decisions as plain functions: GPS geometry, route import (Google Maps, KML, GPX, ...), pure pursuit, clearance along the steering arc, the safety rules, camera geometry, the cone colour detector, music and announcement policy |
| `crates/robocar_sim` | The simulated car: physics, an emulated VESC, the phone's GNSS, gyroscope, accelerometer, compass, barometer and camera as models, and the in-app simulator built on them; `robocar_core`'s closed-loop drives use the same models |
| `crates/robocar_hw` | The VESC's serial protocol (framing, commands, telemetry), without I/O |
| `crates/robocar_vision` | The detector: LibreYOLO9t, YOLOv9-T (TensorFlow Lite on the phone, tract on any other machine) and the cone colour detector; distances from where an object meets the ground |
| `crates/robocar_tflite` | TensorFlow Lite from Rust: loads `libtensorflowlite_c.so` at run time with the NPU (NNAPI), GPU or CPU (XNNPACK), and `onnx2tflite`, which converts the ONNX model at build time |
| `crates/robocar_audio` | Situation music, voice announcements and the website (its Settings page: `src/settings`, `src/web/settings_pages.rs`); grown from [Autonomous-Robocar-Sound](https://github.com/ebeutz/Autonomous-Robocar-Sound) |
| `crates/robocar_config` | `robocar.toml` as the app reads it, in one place for the app and the Settings page: each table's loader, the check before a save, the defaults, which keys apply while running, and putting a new file in force |
| `tools/apkpack` | Builds and signs the APK in Rust (manifest, icon, zip alignment, APK Signature Scheme v2 and v3), in place of aapt2, zipalign and apksigner |
| `scripts/build-apk.sh` | Builds `target/robocar.apk` |
| `scripts/ci-signing-key.sh` | Gives CI a private signing key (repository secrets) in place of the test key, run once on your machine |
| `keys/test/` | The public test signing key every build uses by default (local and CI) |
| `scripts/build-tflite.sh` | Provides the TensorFlow Lite library: Google's prebuilt one for Android, built from source for Linux (host tests) |
| `third_party/tflite` | Pinned versions and checksums for `build-tflite.sh`, and the CMake wrapper for the Linux build |
| `.github/workflows/apk.yml` | CI: tests on the host, builds and checks the APK |

## Building the APK

The build runs on Linux (x86_64). It needs:

* Rust (from rustup). The script adds the `aarch64-linux-android` target if it is missing.
* The Android NDK. `build-apk.sh` accepts r26 or newer; r29 was used here. It is found
  through `ANDROID_NDK_HOME` (or `ANDROID_NDK_ROOT`, `ANDROID_NDK_LATEST_HOME`,
  `ANDROID_NDK`), else the newest under `$ANDROID_HOME/ndk` or `/opt/android`.
* A platform `android.jar` (API 28 or newer), only for the manifest's attribute IDs:
  `ANDROID_PLATFORM_JAR`, else the newest under `$ANDROID_HOME/platforms` or
  `/opt/android/android-*`. `sdkmanager "platforms;android-36"` installs one.
* `curl` (or `wget`), `sha256sum`, `git` and `unzip`, and network access for the first build.

No Java, no Gradle and no SDK build-tools: `tools/apkpack` compiles the manifest, aligns
the zip and signs it.

```bash
scripts/build-apk.sh
```

What it does:

1. Builds `crates/robocar_android` for `aarch64-linux-android` (release) and checks that the
   library exports `ANativeActivity_onCreate`.
2. Gets TensorFlow Lite with `scripts/build-tflite.sh android-arm64`: Google's prebuilt
   LiteRT 1.4.2 libraries (the `litert` and `litert-gpu` AARs from Google's Maven
   repository, SHA-256 checked against `third_party/tflite/version.env`).
   `libtensorflowlite_jni.so` goes into the APK as `libtensorflowlite_c.so` (the C API, the
   XNNPACK and the NNAPI delegates) and `libtensorflowlite_gpu_jni.so` as
   `libtensorflowlite_gpu_delegate.so` (OpenCL, with an OpenGL ES fallback). Nothing is
   compiled; it takes seconds, and a rerun with the same inputs does nothing. The headers
   come from the TensorFlow v2.22.0 sources (fetched with git, at a pinned commit). LiteRT
   2.x is not used: it has no C entry points for the NNAPI and GPU delegates.
3. Downloads LibreYOLO's tiny detector, `LibreYOLO9t.onnx` (YOLOv9-T, COCO), from
   LibreYOLO's Hugging Face repository at a pinned revision, checks its SHA-256, and converts
   it to `LibreYOLO9t.tflite` with `onnx2tflite` (`crates/robocar_tflite`): fixed at 480x640 (the camera's landscape
   frame, so no pixels are spent on padding), float16 weights (4.4 MB), and without the export's
   box-decoding tail, so every operation is one the GPU delegate and NNAPI run; the boxes are
   decoded and filtered (NMS) in Rust. The model's MIT `LICENSE` is packed next to it.
4. Packs `config/robocar.toml` as an asset.
5. Checks that every bundled library needs only Android system libraries at the minimum API
   level, and warns about libraries not aligned for 16 KiB pages (Android 15+ devices may
   use them).
6. Packs, aligns and signs `target/robocar.apk` with `apkpack`.

Downloads are kept in `target/apk-cache` and `~/.cache/robocar-tflite`
(`TFLITE_CACHE_DIR`): the next build only rebuilds the Rust code.

Options (`scripts/build-apk.sh --help`):

| Option | |
|---|---|
| `--out PATH` | write the APK here (default `target/robocar.apk`) |
| `--no-tflite` | leave the TensorFlow Lite libraries out (the app then runs with the cone detector only, and routes wait: see [The camera](#the-camera-and-the-detector)) |
| `--model tflite\|none` | the converted model (default), or no model: the app then runs with the cone detector only |
| `--no-config` | leave `robocar.toml` out (the app then uses its built-in defaults) |
| `--so PATH` | package this `librobocar_android.so` instead of building the app crate |

Environment variables:

| Variable | |
|---|---|
| `ROBOCAR_KEY`, `ROBOCAR_CERT` | signing key (PKCS#8 PEM, ECDSA P-256 or RSA) and its certificate (PEM or DER); the script's header shows how to get them out of a Java keystore |
| `ROBOCAR_DEBUG_KEY_DIR` | without the two above, a key made once in this directory and reused; without it, the public test key in [`keys/test/`](keys/test/README.md) |
| `ROBOCAR_MIN_SDK` | the lowest Android version (API level; default 28, Android 9) |
| `ROBOCAR_CONFIG` | the `robocar.toml` to ship (default `config/robocar.toml`) |
| `ROBOCAR_TFLITE_DIR` | use this TensorFlow Lite directory (with `lib/libtensorflowlite_c.so`) instead of running `build-tflite.sh` |
| `ROBOCAR_VERSION_CODE`, `ROBOCAR_CARGO_FLAGS` | override the versionCode; extra cargo flags (CI passes `--locked`) |

**Signing.** Android installs an update only if it is signed with the same key as the
installed app; otherwise the old app has to be uninstalled first, and uninstalling deletes
its files on the phone: routes, music and the edited `robocar.toml`. By default every build
is signed with the **test key in the repository**, [`keys/test/`](keys/test/README.md)
(certificate SHA-256 `d116b80e…df39ee`), on any machine and in CI, so every build updates any
other. That key is public: anyone with the repository can sign an update the phone accepts.
For an app given to other people, sign with a private key (`ROBOCAR_KEY`/`ROBOCAR_CERT`); a
phone switching between the two keys must uninstall the app first. To make a private key:

```bash
cargo run -p apkpack -- keygen ~/.config/robocar
```

### CI

[`.github/workflows/apk.yml`](.github/workflows/apk.yml) runs on pushes to `main` and
`android-backup`, on pull requests, on `v*` tags and by hand (changes to Markdown files alone
do not trigger it). The *test* job runs `cargo test --locked` and the app's own tests
(`-p robocar_android`) on Ubuntu. The *apk* job builds the APK with
`scripts/build-apk.sh`, checks it with the SDK's own `aapt2`, `apksigner` and `zipalign`,
and uploads it as the run's **`robocar-apk`** artifact. A `v*` tag also attaches it to that
tag's GitHub release.

CI signs with the test key in [`keys/test/`](keys/test/README.md), as local builds do, so
an APK from any CI run installs over one built on your machine and the other way round. The
run checks that the APK carries that key's certificate, and its summary says which key
signed it (a `v*` tag signed with the test key gets a warning).

For a private key instead, set the repository secrets `ROBOCAR_SIGNING_KEY` and
`ROBOCAR_SIGNING_CERT` (a PKCS#8 PEM key and its certificate); CI then signs with them. To
make the key and set both, run once on your own machine (needs `cargo` and the GitHub CLI,
logged in with `gh auth login`, and admin rights on the repository):

```bash
scripts/ci-signing-key.sh
```

It makes the key in `~/.config/robocar` unless it is there already and prints the
certificate's SHA-256. Keep a copy of that directory somewhere safe (GitHub cannot give the
key back), and sign local builds with it too (`ROBOCAR_DEBUG_KEY_DIR=~/.config/robocar`), or
the phone takes builds from one place only.

## Installing and updating

With USB debugging on (Settings → About phone → tap *Build number* seven times; then
Developer options → USB debugging):

```bash
adb install -r target/robocar.apk
```

Or copy the APK to the phone and open it in the Files app (Android asks once to allow
installs from it). The phone needs Android 9 (API 28) or newer, 64-bit ARM. An update keeps
the app's files; one signed with another key is refused (see *Signing* above).

## On the phone

### First start

The app asks for the **camera** and the **location** (precise). Without the camera there is
no driving at all (below); without the location there is no route. A tap on the status
text asks again for a missing permission.

The first time the VESC is plugged in, Android asks whether *Robocar* may use the USB device.
If the answer was no, unplug and plug it in again to be asked again.

Each of these dialogs puts the app in the background for a moment, and that engages the
emergency stop. The screen then says "The app was in the background: emergency stop
engaged". Tap the bar at the bottom (RELEASE) once everything is allowed.

The app keeps the screen on, and holds the landscape orientation (either way round).

### Mounting the phone

In landscape, with the back camera looking ahead along the car and the screen towards the
back; either landscape works (USB port left or right, seen from behind the car), and the
phone may be turned over from one to the other while the app runs: the screen turns with
it, and the sensors line says how it sits (`sensors: ...; landscape, USB port left`).
Tilted down a little (up to about 25°) is fine and measured from gravity; leaning sideways
is not corrected, so mount it level across. If the camera does not look straight along the
car, `camera_yaw_deg` says how far left it looks.

Nothing but the screen depends on which landscape it is. The camera's picture is turned
upright from gravity (not from the screen's rotation): in either landscape the detector,
the boxes and the website's camera view get the same upright, unmirrored picture, so
someone on the car's left is on the left of the picture and gets a bearing to the left.
The tilt, the compass's heading (of the camera's axis, made level: the car's forward), the
gyroscope's turn rate and the accelerometer's forward and sideways (for the slope, wheel
slip and stalls) are taken in the car's level frame, built from gravity and the camera's
axis, so they read the same either way round. A portrait mount works for all of that too,
but the screen is then sideways and the detector sees less (below).

The one thing that does not carry over is the compass's calibration: it includes the
phone's own magnetism, which turns with the phone. It is kept with the way the phone sat
when it was learnt (`compass_mount.txt`, next to `compass.txt` in the app's private files),
and once the phone has sat in the other landscape for 20 s it is forgotten: the compass
line asks for a full circle again, and until then the GPS course gives the heading. A
phone taken out of the mount for a moment, held in portrait or laid flat, keeps it.

### The screen

The left part (in portrait, the top) shows the camera picture with the objects found: red
boxes are in the car's path, yellow ones are not, each with its distance. Beside it (below
it) are the status lines; yellow ones say what is wrong. The text is sized for reading at
arm's length (about 12-14 dp a character, the bar's words at least 16 dp), so long lines
wrap, and when there is no room for all the least important go first: alerts and the
simulation stay, then driving, safety, GPS, sensors, and device details. They show the
route and the
safety governor's state, the GPS fix and its accuracy, the camera's frame rate, the VESC's
battery voltage and firmware (or why it is not connected), the controller, the sensors,
problems in `robocar.toml`, and `Website: http://192.168.1.23:8000` for each network the
phone is on. The light's line also has the headlight (`light: night; headlight auto: lit`),
and the controller's line says which buttons do what (`controller connected: hold LB to
drive, B = emergency stop, Start = headlight`). The model's line is `loading`, `ready: <where
it runs>, 85 ms` or `failed: ...; trying again in 20 s`, where *where it runs* names the
NNAPI accelerator, the GPU delegate or `XNNPACK CPU, 4 threads`, and how many of the model's
operations it took.

Nothing is drawn under the status bar, the navigation bar, the camera's cutout or the
display's rounded corners but the bar's colour. A cutout at the top edge in portrait is on
the left in landscape with the USB port on the right, and on the right with the USB port
on the left. When the phone is turned over the layout follows within a fraction of a
second: Android may send no event for that turn (the window keeps its size), so the app
reads the insets again as soon as gravity says the phone turned. The emergency stop bar
spans the whole width and stays in the same rows, so a tap just as the screen turns still
lands on it. The screen is drawn at half its resolution and scaled up, except on 280 and
320 dpi phones and small 480 dpi ones, which are drawn at full size so that the text stays
12-14 dp (at half size a 720p phone's was 16 dp: a fifth fewer lines). On a phone only
360 dp high in landscape (e.g. 1600x720 at 320 dpi) 6-9 status lines fit beside the
picture: the alerts, the route, the controller, the safety governor and the GPS.

The **bar at the bottom** is the emergency stop. Red, `EMERGENCY STOP`: a tap stops the car.
Yellow, `STOPPED - tap to RELEASE`: a tap releases it, but only 3 s after the last tap on
the bar or on the website's buttons (a refused release counts as a tap). So a double tap, or
someone hammering the button, never undoes the stop. The screen and the website share this
rule and the memory of taps.

**Leaving the app engages the emergency stop.** When the app goes to the background (home
button, another app, a dialog, the screen off), the camera stops and the controller's input
goes elsewhere: the car could neither see people nor be stopped by LB. The stop stays
engaged when the app comes back, until someone releases it on the screen or the website.
The website refuses to release it while the app is in the background.

**A protection switched off is always on the screen.** With `people` or `cones` under
`[safety]` set to anything that takes a protection away (see [People and traffic
cones](#people-and-traffic-cones)), a yellow alert line says so at the top, among the alerts
that are never dropped for lack of room: "NOT stopping for people: only braking before
contact", "NOT stopping for people: going around them on routes, only braking before
contact", "IGNORING people: the car drives into them", "IGNORING traffic cones: the car
drives into them".

### Files on the phone

The app keeps what you may want to change in its folder on the phone's shared storage:

```
Android/data/edu.ucsd.robocar/files/
    robocar.toml                 the configuration
    routes/                      route files; uploads and recordings go here too
    music/idle/  manual/  cruise/  caution/  stopped/  arrived/
```

**The website does all of it**: the [Settings](#settings) page edits every key of
`robocar.toml` (or the whole file, or downloads and uploads it) and uploads, lists and
deletes music; the main page uploads, records and deletes routes. No cable, no text editor,
no *Force stop* for most settings.

Over USB, as an alternative: connect the phone to a computer with a USB cable, choose
*File transfer* on the phone, and copy files there. (The VESC uses the same port: unplug it
first.) Some file manager apps on the phone itself cannot open `Android/data` on Android 11
and newer; a computer can.

`robocar.toml` is copied out of the APK at the first start and never overwritten after
that: an update keeps your edits (and does not bring new defaults; the Settings page shows
each key's default and marks the ones that differ). The file is read once per process:
after editing it **over USB**, restart the app (Settings → Apps → Robocar → *Force stop*,
then open it again; closing the app's screen leaves the car's threads running with the old
settings). Saved on the Settings page, it is checked first and applied with *Apply*. Every
key is optional and documented in the file; an unknown key or a value of the wrong type is
shown on the screen, and that table runs on its defaults. A key that an older version of
the app had and this one no longer uses is ignored (the Settings page drops it from the
file at the next save). Music and routes are picked up without a restart.

Uninstalling the app deletes this folder.

## Driving

### The controller

Any controller Android sees as a gamepad works; the Xbox Wireless Controller is the one on
the car. Android maps its buttons itself, and the app tells from the axes a controller
reports where its right stick and triggers are (Z/RZ on Xbox, PlayStation and most pads,
RX/RY on pads Android has no layout file for), so there are no numbers to configure.

| Control | What it does |
|---|---|
| **LB** (hold) | dead-man button: the car drives only while it is held |
| left stick up/down | speed, up to `max_speed` (1.0 m/s) |
| **RB** (with LB) | turbo: up to `turbo_speed` (2.0 m/s) |
| right stick left/right | steering, up to `max_steering`; within `deadzone` (0.08) of the centre, straight ahead |
| **B** | emergency stop (released on the screen or the website) |
| **Start** (≡, *Menu*) | headlight: one press steps it Auto → On → Off → Auto (see [At night](#at-night)) |

`invert_throttle` and `invert_steering` under `[teleop]` flip a direction. Releasing LB
gives one stop command, and the navigator may drive again. The controller wins over a route
and over the website's drive page while LB is held. **Start**, the small button in the
middle that no stick or shoulder is near, only turns the headlight; it never moves the car
and works during the emergency stop. The car says the new setting ("Headlight on.").

The steering stick asks for a circle, and the gyroscope makes the car drive it (see
[Steering by the gyroscope](#steering-by-the-gyroscope)): the same stick turns the car the
same whatever the servo's trim. With the stick centred and the car going straight, it
**holds its heading**: a side slope or a bump does not turn it, until the stick moves.
`gyro_steering = false` under `[teleop]` gives the stick straight to the servo as before;
`heading_hold = false` keeps the correction without the hold.

The app repeats the controller's state 20 times a second. When the controller disconnects
the car stops within `joy_timeout` (0.5 s). The app checks once a second that the
controller's input device still exists, but a controller that goes out of range keeps its
device until the Bluetooth link times out, and until then its last state stays in force
(see [Known limits](#known-limits)).

### The website

Open **http://\<phone's address\>:8000** on another phone or a laptop on the same network
(the car's phone can also run a Wi-Fi hotspot for it). The address is on the car's screen.
Opening the website on the car's phone itself puts the app in the background, which
engages the emergency stop.

The page has:

- a large **EMERGENCY STOP** button, the E-STOP (then *Release emergency stop*, with the
  3-second rule above);
- *Drive by joystick*: the drive page, to drive the car from the browser (see
  [Driving from the website](#driving-from-the-website));
- the route buttons *Start route*, *Pause*, *Resume*, *Stop* and *Drive the route back to
  its start* (called *Start*, *Pause*, ... below), cruise speed, *Go to* a point (*Drive
  straight there*), a route map and a Google Maps link, route upload, recording and
  deleting;
- in the Driving section, first, what `people` and `cones` under `[safety]` switch off
  (the same lines as on the screen, with a link to the Settings); the drive page's status
  line and the status JSON (`drive.protections_off`, a list, empty as shipped) say it too;
- a live view of the camera (below), what the camera sees, with distances (an object the
  car does nothing about, with `people` or `cones` set to `"ignore"`, is marked
  "(ignored)"; the status JSON's `drive.seen[].ignored`), and the camera calibration with a *Recalibrate camera*
  button (it forgets the smoothed tilt and measures it again, for after the phone has been
  moved in its mount);
- the phone's sensors: how well the position is known, the compass, the light and the
  steering trim, with *Calibrate compass* (then drive or carry the car round one full
  circle) and *Reset steering trim* (after adjusting the servo or its linkage), and the
  car's latest alert (a stall, the light changing);
- typed messages to speak, quick phrases, and an on/off switch for announcements;
- music: situation music on/off, a track list, play/pause/stop, volume;
- the **Headlight**: *Auto*, *On* and *Off* (the one in force is highlighted), and whether
  the phone's flashlight is really lit (see [At night](#at-night));
- the **Simulator** (below): on/off, a map of the simulated car, virtual obstacles;
- *Settings*: every key of `robocar.toml`, the music files (see [Settings](#settings)).

It asks for no password: anyone on the same network can use it, the E-STOP and the routes
included, **and watch the phone's camera**. Use a network only the team is on. Only the page itself (or a client that sends
the header `X-Car-Request: 1`) can post commands, so a web page from another site open in
the same browser cannot. Requests that name the phone by a public DNS name are refused (403): a
web page whose own name was pointed at the phone's address could otherwise read the car's
position and send commands as if it were the car's page. Open the page by the phone's IP
address (or a local name such as `phone.local` or `phone.lan`). It also has a JSON API (`/api/status`, `/api/drive`, `/api/route`,
`/api/speak`, `/api/music`), as the Pi version did, `/api/simulator`, and `/api/headlight`
(`{"mode": "auto"}`, `"on"`, `"off"` or `"next"`; the status JSON's `drive.headlight` has
the mode and whether it is lit).

**The live camera view** (under *Camera*) is an MJPEG stream, `/camera.mjpg`, shown in an
`<img>` (no JavaScript); *Open a still* is `/camera.jpg`, one picture, for browsers that show
no live view. The picture is scaled to `camera_feed_width` (320) px, JPEG quality
`camera_feed_quality` (70), at most `camera_feed_fps` (5) pictures a second, for at most
`camera_feed_viewers` (3) viewers at once (one more gets 503, "try again later"). The
detector's boxes are drawn on it with their class and distance: people red, vehicles blue,
traffic cones orange, other things grey (thicker when in the path); while simulating it has a
purple SIMULATION band (with `real_camera = false`, "car ignores camera": the car then sees
only the virtual obstacles, which are not drawn). Without a camera picture it shows a
placeholder that says so, and ends after a minute without one (reload the page then); it
also ends when the app goes to the background. The phone's detector loop only hands its
frame over; each new frame is scaled and encoded once, on the website's threads, only
while someone watches, however many do. To keep the camera private, set
`camera_feed = false` under `[audio]` in robocar.toml: both addresses then answer 404. Its
replies are `Cache-Control: no-store` and `Cross-Origin-Resource-Policy: same-origin` (a page
from another site cannot even show it), and a request naming the phone by a public DNS name
gets 403, as for the rest of the website.

#### Driving from the website

**http://\<phone's address\>:8000/drive** (*Drive by joystick* on the main page) drives the
car from a browser: a phone, a tablet or a laptop on the same network. The page has the
**EMERGENCY STOP** button (a plain form: it works without JavaScript too), the live camera
view, the car's speed, the governor's reason, the emergency stop's state and who is driving,
and a joystick to drag with a finger or the mouse. On a laptop the arrow keys or WASD drive
too (Space lets go, Esc is the emergency stop), and so does a controller plugged into the
laptop, with LB held as on the car (B is the emergency stop). Its **Headlight** button
("Headlight: Auto · out (light enough)"), the L key and a plugged-in controller's Start step
the headlight Auto → On → Off; none of them moves the car. It is the one page of the
website with JavaScript: one small file from the car (`/drive.js`); its Content Security
Policy allows that file and nothing else, and every other page stays script-free.

- **Hold to drive.** The car moves only while a finger, the mouse button, a key or LB is
  held. While held, the page sends the stick 10 times a second; letting go sends a stop.
- **Dead-man by time.** A command counts for `web_timeout` (0.4 s) under `[teleop]` (0.2
  to 1.0; any other value is refused, and the table runs on its defaults). After that the
  car stops, as when LB is let go, and says "Website driver gone. Stopping.": a tab hidden
  or closed, a browser in the background, a lost Wi-Fi, a locked phone. The page also lets
  go by itself when it is hidden or loses the focus.
- **The controller's limits.** Full stick is `max_speed` (1.0 m/s) and `max_steering`
  under `[teleop]`, with its `deadzone`; no turbo unless `web_turbo = true`. The governor
  limits the speed as for the controller (obstacles, people, the camera, turning blind, the
  dark), and the emergency stop holds whoever asks.
- **Who wins.** The controller with LB held, then the website, then a route. Driving from
  the page while a route runs takes over from it, and letting go (or going quiet) hands
  back, as the controller does. When the controller takes over, the page waits until its
  stick is let go or centred before it drives again.
- **One driver at a time.** The page gives each browser a random session cookie (HttpOnly,
  SameSite=Strict; it ends when the browser closes, and is worth nothing after the app
  restarts). The first browser to drive holds the car until it has sent nothing for 5 s;
  another one sees "Someone else (192.168.1.23) is driving" and can still press EMERGENCY
  STOP.
- **No code, no password.** Anyone who can reach the website can drive the car from it.
  Use a network only the team is on, or turn it off: `web_driving = false` under
  `[teleop]` (the page then answers 404; the main page's E-STOP stays). Commands are taken
  only from the car's own page: the Host must name the phone (no public DNS name), the
  `Origin` must be the page's own (or, from a browser that sends none,
  `Sec-Fetch-Site: same-origin`), and the session cookie must be there. The E-STOP stays
  open to everyone, as on the main page.
- **What the car shows and says.** The car says "Website driving." when a browser starts
  driving; its screen shows "website driving: 192.168.1.23" while it does, the main page
  "driven from the website", and the status JSON's `driver` is `web`.

The JSON behind the page: `GET /drive/status`, and `POST /drive/command` with
`{"throttle": -1..1, "steer": -1..1}` (steer + = right; `"turbo": true` where allowed) or
`{"release": true}`.

One address may hold 64 connections at once; a connection idle for 20 s, or whose request
header takes over 15 s to arrive, is closed. A client flooding the server from one address
cannot keep the E-STOP from the others. `cargo run -p robocar_audio --example web_sim` serves
the website on the host in front of the real car code and the simulator (port 8000).

### Settings

**http://\<phone's address\>:8000/settings** (*Settings* on the main page) edits
`robocar.toml` from the browser, so nothing needs a USB cable, a text editor or *Force
stop*. Like the main page it has no script: every button is a form.

- **One section per table**, every key with its value, an input of its type (a checkbox, a
  number, a list of choices, one entry a line), its unit, the help from the shipped file's
  comments, and the code's default; a value that differs from the default is green and says
  "(changed)". Optional keys without a default (`start_lat`, `start_lon`, `start_heading`
  under `[simulator]`) are empty until set; emptied, they are removed again.
- **Save** checks the whole file with the same loaders the app uses at its start. Anything
  they would refuse or replace (`nan`, `inf`, a value out of range, a wrong type, an
  unknown key) is not saved: the page comes back with the problem next to its key and what
  was typed still in the fields, and the file is untouched. A valid save changes only the
  values that changed: comments and layout stay as they were. It is written to a temporary
  file, flushed to disk and renamed over `robocar.toml`, so a crash leaves the old file or
  the new one, never half of one; the previous file is kept as `robocar.toml.bak`.
- **Apply** (or *Save and apply*) puts the saved file in force while the app runs. It
  first **engages the emergency stop**, waits up to 5 s for the wheels to stand (and
  refuses, changing nothing, if they do not, or while a route is being recorded), then
  rebuilds the car's control with the new values. The stop stays engaged: release it on the
  main page or the screen, 3 s after the last tap as always. What the car has learnt stays
  (the compass's calibration, the steering's trim and gain, the slope, the light); a loaded
  route is loaded again; a route being driven must be started again. The USB link to the
  VESC, the camera and the website keep running.
  - **In force at once**: all of `[vesc]`, `[teleop]`, `[safety]` and `[navigator]`
    (`people` and `cones` under `[safety]` included: a list of their choices, read from
    the shipped file's comment above each);
    `[detector]` except the keys below; `[audio]` `volume`, `auto_music`,
    `announcements`, `announce_detections`, `voice` and `speech_rate`; `[camera]` `torch`,
    `torch_on_lux` and `torch_off_lux` (the camera takes them through its open session; a
    new `torch` switches the headlight now, new thresholds alone keep it as it was
    switched).
  - **After a restart** (marked "applies after the app restarts" on the page, and listed
    as "Saved, in force after the app restarts" until then): `[detector]` `accelerator`,
    `threads`, `class_names`, `camera_x`, `camera_yaw_deg` and `hfov_deg`; `[audio]`
    `listen` and the camera view's `camera_feed*`; the rest of `[camera]`, and all of
    `[simulator]`.
    Android gives an app no clean way to restart itself, so the page says how: Settings →
    Apps → Robocar → *Force stop*, then open the app again.
- **Learnt values**: *Calibrate compass*, *Reset steering trim* and *Recalibrate camera*
  (they are not in `robocar.toml`, and no setting change resets them).
- **Music files**: upload (several at once), list and delete, folder by folder (`idle`,
  `manual`, `cruise`, `caution`, `stopped`, `arrived`, or the top folder for any situation).
  Only mp3, ogg, wav and flac, at most 30 MB a file; a name is cleaned as route names are
  (spaces become `_`, letters of any script stay, ASCII punctuation but `-`, `_` and `.` is
  dropped), any folder part in it is dropped, and a file of the same name is replaced.
- **The file**: download it, upload one (checked as a save is), *Restore the shipped*
  values of one table or of the whole file (a confirmation page lists what changes first),
  and an *Advanced* text box with the whole file, checked the same way.

**Anyone who can reach the phone's website can change its settings**, as they can drive
the car: there is no password or pairing code. Run the car on a hotspot only you can join
(the car's phone's own hotspot with a password of your own). Only the Settings page itself
can post: another site's page open in the same browser (another `Origin`, a cross-site
`Sec-Fetch-Site`, or none of these headers), and a request naming the phone by a public DNS
name, get 403 and change nothing. `X-Car-Request: 1` is not enough here.

### Simulator: trying the app without the car

With no VESC connected the app can drive a **simulated car**, so the phone alone shows how
everything works: the screen, the controller, the website, recording and driving routes,
the governor stopping for a person the real camera sees, detours, E-STOP, pause and resume,
announcements and music. It is off unless turned on.

**Turning it on.** The button `SIMULATOR ON (no car)` above the bar on the phone's screen,
or *Turn the simulator on* in the website's Simulator section, where a route can be chosen
to start at. The simulated car starts at the first point of that route facing the second;
else at `start_lat`/`start_lon` under `[simulator]`; else at the phone's last GPS fix,
facing the compass's heading. Indoors without a fix, choose a route or set a start.
`enabled = true` under `[simulator]` turns it on by itself once the app has found no VESC.

**What is simulated and what is real.** The car's own code runs unchanged: the controller,
the navigator, the safety governor and the VESC driver, through `Car::run_vesc`, talk to an
emulated VESC (the real protocol, ERPM, servo, tachometer, its 1 s command timeout). The
simulated car answers with speed lag, limited acceleration and Ackermann steering. In place
of the phone's own sensors the car gets a simulated GPS (once a second, late, with a
wandering bias and noise: `gps_noise`, 3 m by default), gyroscope, accelerometer, compass
and barometer; the phone's are read and dropped. **The camera stays real**: what it sees
goes to the car, so a person stepping in front of the phone stops the simulated car. The
virtual obstacles (*Person ahead*, *Cone ahead*, *Parked car ahead*, a distance ahead of
the simulated car) are added to its detections as the camera would see them, through the
same field of view. `real_camera = false` gives the car the virtual obstacles alone. The
controller, the website, the sound and the routes are all real.

**While simulating** the screen has a yellow `SIMULATION` banner on the picture, the line
"SIMULATION: no car; ...", "VESC: simulated", and a map (north up: the route white, where
the car went green, GPS fixes yellow dots, obstacles red, the car yellow with its heading).
The website has a `SIMULATION` banner on top and the same map in its Simulator section; the
status JSON's `simulator` key has it in metres east and north of the start. What the car
learns while simulating (the compass's offset, the steering trim) is not kept.

**Switching is a stop.** Turning the simulator on or off engages the emergency stop, and
it is released as always (3 s after the last tap). Commands meant for nothing could
otherwise start something real, or the other way round. Plugging a VESC in while
simulating ends the simulation at once, with the emergency stop engaged and announced. The
real VESC's link opens only after that, and stays stopped until someone releases it. The
simulator cannot be turned on while a VESC is connected (or before the app has looked).

## Autonomy

```
 back camera ── Detector (YOLOv9 on NPU/GPU/CPU + cone colours) ───┐ objects: class, distance,
 (NDK Camera2)   distances from the ground, tilt from gravity      │ position, in path
                                                                   ▼
 GNSS (LocationManager) ── fix ──┐                        ┌─▶ safety governor ── command ──▶ VESC
 gyroscope, accelerometer,       │                        │   (people, room ahead,         (USB OTG)
 compass, barometer ─────────────┼──▶ navigator ── cmd ───┤    slope, light,                  │
 VESC telemetry ── speed ────────┘    (Kalman filter,     │    emergency stop)                │
                                       route, detours)    │                                   │
 Xbox controller (Bluetooth) ── LB, sticks, B ── teleop ──┘                                   │
                                                                                              │
 website :8000 / screen ── routes, E-STOP, music, speech ◀── statuses ────────────────────────┘
```

On the Pi each box was a ROS 2 node. On the phone they are threads of one app, and the
topics are method calls. Everything that decides how the car drives is in
`crates/robocar_autonomy` (plain functions) and `crates/robocar_core` (the state machines
around them). Neither depends on Android; both are tested on any machine, including
closed-loop drives on a simulated car. One control cycle, 20 times a second: the
controller's command, then the navigator's, then the governor picks one and limits its
speed, and last the gyroscope corrects its steering so the car turns as asked.

### Safety governor

Every command to the VESC passes through it. Each cycle it takes the controller's command
(while LB is held) or else the navigator's, and limits the speed (never the steering):

- **Room ahead.** The free distance is measured along the arc the car will drive at the
  commanded steering angle, against the obstacles from the latest camera frame, through a
  band as wide as the car plus `margin`. The speed is cut to what can still stop
  `stop_distance` short of the nearest one (`v·reaction_time + v²/(2·decel) = room`), so
  the car slows as it closes in and stops before touching. The age of the camera frame
  (capture to now, the model's time included) is added to `reaction_time`. The room may grow
  by at most `free_growth_rate` (2 m/s) from one frame to the next, so one frame in which the
  model missed an object does not let the car lunge forward. `decel` and `reaction_time`
  are deliberately cautious: measure how the car really brakes before changing them.
- **Turning: only what the camera sees counts as room.** The camera sees about 65° ahead,
  so the more the wheels are turned the less of the car's circle is in the picture: from
  about 13° of steering, none of it. Along that circle (the one the car's centre line
  drives, for the steering asked, the steering the servo really reaches, and the circle the
  gyroscope says it is driving) the room is no more than the part the camera sees, and the
  speed fits that room as it fits the room to an obstacle: about 1.8 m/s at 5°, 0.7 m/s at
  10°, stopped from about 13°, the same either way. By controller, tight turns are much
  slower, and at full lock the car stands: the screen and the website say "turning blind:
  straighten the wheels", the car says "Turning blind: straighten the wheels", and it drives
  on the moment the wheels are turned back. On a route the navigator steers no tighter than
  leaves `avoid_min_free` (1 m) of its circle in view (about 10.6°, a 1.8 m circle): it
  takes tight corners wider and slower instead of standing in them at full lock, and starts
  a detour 0.5 m earlier. The camera is taken to see 65°, from 0.40 m ahead of the rear
  axle (`Control::set_camera_view` sets another). `blind_turns = true` under `[safety]`
  counts the unseen part of a turn as free, as before (for measuring the turning circle).
- **The last decimetres.** The VESC regulates no speed below its `s_pid_min_erpm` (900 by
  default, 0.195 m/s with the shipped gain) and brakes when asked for less. A limit at or
  below `min_speed` (0.2 m/s) is therefore a stop.
- **People.** For a person the camera reports in the path, the car slows so as to stand
  `person_stop_distance` (3 m) from them, and stays stopped until the camera has shown the
  path clear for `person_hold` s. If the camera stops while a person is in the path, the car
  stays stopped: release the emergency stop to go on (whoever releases it has looked).
  That is `people = "stop"`, as shipped; the other choices are below.
- **Emergency stop.** From the screen's bar, the website or the controller's B: the car is
  held at zero until released. It also pauses a route: after the release the car stays
  where it is (the controller works again) until *Resume*.
- **No camera, no driving.** If no camera frame has arrived for `scan_timeout` (0.5 s), the
  speed is limited to `blind_speed`: 0 as shipped, which means **no driving at all, by
  controller either**. The screen says "camera: not running (no driving)".
- **Reversing** is checked only against what the camera sees ahead (the nose swinging out),
  not against anything behind the car.
- **Downhill** (the slope comes from the barometer, below) gravity takes `g·sin(slope)` of
  the brakes' `brake_capacity` (3 m/s²): the governor plans with that share of `decel` and
  drives at most `max_speed` times its square root. On a 15 % slope down to a parked car the
  simulated car stopped 1.4 m short or more; planned as if level (no barometer), as close as 0.07 m.
- **Stall.** Told to drive at `min_speed` or more while the wheels do not turn for
  `stall_time` (2 s; twice as long uphill): a kerb, a wall, too steep. A route pauses and
  says so; by controller the throttle is cut until the stick is let go, then it drives
  again. This is how the car finds a kerb the camera cannot see: after touching it.
- **Light.** The camera's exposure time and ISO (and the phone's light sensor when the
  camera says nothing) say whether it is day, dusk, night or too dark; a class changes only
  after holding for 3 s past a margin, and is not known after 5 s without news. At night a
  long exposure smears a moving picture: the speed is limited so that something
  `blur_distance` (4 m) away smears by at most `blur_px` (4) pixels (about 1 m/s at 33 ms),
  and `night_reaction_time` (0.3 s) is added to `reaction_time`. Too dark for the camera
  (without the flashlight): routes wait. Each change is announced once.

The status says what it is doing: clear, slowing for an obstacle, stopped: obstacle,
stopped: person in path, EMERGENCY STOP, no camera frames. This is a software safety layer
only: keep a hand on the controller (or the E-STOP) while testing.

#### People and traffic cones

Two keys under `[safety]` say what the car does about the people and the traffic cones the
camera sees (a cone of the model's class or of the colour detector alike). Vehicles and
everything else are always obstacles that the governor brakes for and routes go around. The
manual E-STOP, the controller, the website's dead-man and `blind_speed` do not depend on
them.

`people`:

- `"stop"` (shipped): as above. The car stands 3 m back from a person in its path, holds
  for `person_hold` and while the camera cannot confirm they left, and a route waits.
  **Safety:** the most margin; the car halts well short of every pedestrian in its way.
- `"around"`: no stop at `person_stop_distance`. On a route the navigator goes around a
  person as around a cone, keeping `avoid_person_margin` (0.30 m) more than `avoid_margin`
  from them (under `[navigator]`), at `avoid_speed`, within its usual turn limits. A person
  who keeps stepping into the car's way does not make it weave for ever: the third time
  within 60 s, or a detour with a person in its way for 30 s, and the car stops and waits
  ("waiting: a person keeps stepping into the way; going on once they are clear"; it says
  "A person keeps stepping into the way. Waiting for them."), and goes on once no person has
  been in its way for 3 s. By hand it is `"obstacle"`: the driver steers. **Safety:** the car
  still never drives into a person it sees (the governor brakes `stop_distance` short of
  one who steps into the new path), but it passes people close by, at walking pace.
- `"obstacle"`: no stop at `person_stop_distance` and no hold: a person is only a disc of
  `person_radius`, like any other object, and the governor stops the car `stop_distance`
  (0.35 m) short of them. A route waits behind them ("waiting: obstacle in the way, not
  driven around"), and goes on when they leave. **Safety:** the car does not drive into a
  person it sees, but drives right up to one, and a person the detector misses in a frame
  or two is not held for.
- `"ignore"`: people are left out of the governor and the navigator. **Safety: the car
  drives into people the camera sees.** Only for a closed area with nobody in it.

`cones`:

- `"around"` (shipped): braked for, and on a route driven around (see the navigator's
  detours). **Safety:** as always.
- `"obstacle"`: braked for, but not driven around: a route waits behind a cone. **Safety:**
  nothing is taken away; the route stands until the cone is moved.
- `"ignore"`: cones are left out of the governor and the navigator: no braking, no detour.
  **Safety: the car drives into the cones the camera sees** (and over them).

Both apply at the Settings page's *Apply*, without a restart. Anything that takes a
protection away (`people` other than `"stop"`, `cones = "ignore"`) is on the phone's screen,
the website's main page, the drive page and `/api/status`, and is said at the start and when
it changes ("Warning: not stopping for people.", or with `"around"` "Warning: not stopping
for people. Going around them on routes.", "Warning: ignoring people. The car will
drive into them.", "Warning: ignoring traffic cones. The car will drive into them.", and
"Stopping for people again." or "Braking for traffic cones again." when it is back). What is
ignored is still detected: it is in the lists, the camera view and the announcements, and
marked "(ignored)" on the website.

### What the camera cannot see

On the Pi, the LD06 lidar saw everything around the car at its own height ten times a
second, and the OAK-D's stereo depth saw low things ahead. The phone has no depth, and the
lidar is optional ([The lidar](#the-lidar-optional)). Without it, its obstacles are **the
objects the camera's model names**, each made into a disc whose radius
depends on its class (`person_radius` 0.3 m, `vehicle_radius` 1.0 m, `cone_radius` 0.2 m,
`other_radius` 0.3 m, under `[safety]`), placed where the detector puts it. That is all
there is:

* **What the model has no name for is not there**: walls, kerbs, steps, posts, fences,
  hedges, furniture, holes. The car drives into them, by controller and on a route alike.
  With the lidar, those as high as its scan plane (`height`, 0.19 m) are obstacles too;
  kerbs, steps and holes below it are still not seen.
* **Only what is in the picture**: about 65° ahead. Nothing beside or behind the car, and
  nothing too close below the lens (the lidar, where there is one, sees all round).
* **Distances are estimates.** There is no depth: the distance comes from where the bottom
  of the box meets the ground, with the camera's height (`camera_height`) and its tilt, and
  from the object's typical size, weighed by how good each is
  ([How far away](#how-far-away)). The ground alone goes wrong quickly far away: with the
  lens 0.20 m high, an object 4 m ahead is about 3° below the horizon, so 1° of tilt error
  puts it at about 3 m or about 6 m; a person 10 m ahead with the tilt 2° too far down
  was put 3.6 m away, in the path, and the car stopped for them. The size does not care
  about the tilt but takes a child for a far adult. Measure `camera_height`, mount the
  phone rigidly, and check the distances against a tape measure (First drive, step 16).
* **While the model is not running** (loading, failed, `--no-tflite`), a frame has only the
  cones found by their colour: people and vehicles are not obstacles then. The governor says
  so, and routes wait (below).
* An object is used until the next frame replaces it, never longer: an object kept from an
  older frame would be in the wrong place once the car has moved.

### The lidar (optional)

An LDROBOT **LD06** lidar (the Pi car's) can be plugged into the phone beside the VESC. It
measures the distance all round the car, 4500 times a second in one plane at its own
height, ten turns a second, out to 12 m. Its points become obstacles for the safety
governor alongside the camera's discs. **Its support is written and tested on the PC
only: it has not run on a phone, or with a real LD06** (see *What only a phone can show*
below).

**What it adds.** Walls, posts, fences, parked bicycles, furniture: anything as high as its
scan plane, whether the camera's model has a name for it or not, ahead, beside and
**behind** the car. The governor brakes for them as for the camera's objects, by controller
and on a route, forward and **reversing** (the car's rear is `rear_x` under `[safety]`
behind the rear axle; backing up, the room along the same steering circle behind the car
is checked). Driven at a wall by the controller at 1.5 m/s, the simulated car stops about
0.4 m short of it; without the lidar it drives into it. **What it does not change:** people
are still found by the camera alone (the person rules, `person_stop_distance` and the rest,
are the camera's); things lower than the scan plane (kerbs, steps, a fallen cone) are not
seen; and **the camera is still required**: with no camera frames the car does not drive,
lidar or not. The navigator does not steer around what only the lidar sees: a wall across
a route stops the car (the governor) and the route waits there.

**Connecting it.** The LD06 sends 230400 baud serial; its USB adapter board is a Silicon
Labs **CP2102** (`10C4:EA60`), sometimes a WCH **CH340** (`1A86:7523`) or a CH9102
(`1A86:55D4`). The app sets each up itself (there are no drivers on Android). With the VESC
there are two USB devices, so the phone needs a **USB OTG hub**:

```
 phone USB-C ── OTG hub (powered) ─┬─ VESC
                                   └─ LD06 adapter (CP2102) ── LD06
```

* **Power: 5 V, about 180 mA for the LD06** (its motor starts higher). A phone's OTG port
  may not give that on top of the VESC link: use a **powered hub**, or feed the LD06's 5 V
  and ground from the car's 5 V BEC (the ESC's or a separate one) and leave only TX and
  ground to the adapter. Never join two 5 V supplies: with the BEC feeding the LD06, cut
  the adapter's 5 V to it.
* **Permission.** Android asks once per plug-in for each device ("Allow Robocar to access
  ..."). The app asks for one device at a time (a second dialog while one is up is lost).
  The screen and the website say, for each device: `allow USB access in the dialog` while
  its own dialog is up; `waiting for the VESC's USB permission dialog to close` (or the
  lidar's) while the other one's is, until it is answered or for 30 s at most; `no USB
  access (refused, or no answer in 30 s): replug to ask again` once its own went unanswered
  that long (the app is not told of a refusal). A refused dialog is asked again after
  unplugging and plugging back in.
* **Unplugged and plugged back** (or the hub losing power): the app looks again every
  second and opens it again, as for the VESC.
* The screen says what the link does while no scans come: `lidar <name>: USB open, no data:
  is it powered?` (wired but no power, or TX not connected), `data but no scans` (the wrong
  device or rate).

**Mounting and measuring.** Mount it level, high enough that the car's own body, wheels
and the phone's mount are below or outside its plane, and where nothing of the car blocks
much of its view. Then, under `[lidar]`: `x` and `y` (its axis ahead of the rear axle and
left of the centre line, m), `height` (its scan plane above the floor), and `yaw_deg`
(where its 0° mark points, degrees counter-clockwise from straight ahead). To check
`yaw_deg`, put a box about 1 m straight ahead and look at the website's scan (*Lidar sees*,
the car's front up): the box must be straight above the car's arrow. `clockwise` is
`true` for an LD06 the right way up (its angles go clockwise seen from above); `false` only
for one mounted upside down. Parts of the car in its view (mount posts, a cable) go in
`mask`, one direction range a line, e.g. `150..-150` for the back. Points inside the car's
outline under `[safety]` are always dropped, and those nearer than `range_min` or weaker
than `min_intensity` (bright sunlight gives weak false points: try 15 outdoors).

**On the screen and the website.** A line `lidar: 10 Hz, 450 pts, nearest 1.2 m ahead`
(the nearest point, from the car's outline); the website has it under Driving, a drawing of
the last scan under *Lidar sees*, and the same in the status JSON (`drive.lidar`: state,
line, rate, points, nearest, the scan in metres in the car's frame). The car says "Lidar
connected." when scans start and "Lidar lost." when they stop. With no lidar ever plugged
in nothing is shown and nothing changes.

**When it is lost.** A scan older than `timeout` (0.3 s) is no scan. A lidar that was there
and is gone (unplugged, no power, its motor stopped) holds the car at `lost_speed` (0: it
stops), the screen says `lidar unplugged: no scan for 3 s; lidar lost: not driving (engage
and release the emergency stop to drive without it)`, and once it is back the car drives on
by itself. Engaging and releasing the emergency stop accepts the loss: the car then drives
on the camera alone, as without a lidar, until one sends scans again. `enabled` under
`[lidar]`: `"auto"` (shipped) as described; `"on"` requires a lidar (no driving without
one, from the start, and the release does not do without it); `"off"` never opens one.
All of `[lidar]` applies from the Settings page without restarting.

**In the simulator** the website's Simulator section has *Put a simulated lidar on the car*
(an LD06 emulated byte for byte, read by the same parser as the real one, mounted where
`[lidar]` says) and *Wall ahead (lidar only)*; `lidar = true` under `[simulator]` puts it on
from the start. Taking it off while driving shows the loss as above.

**What only a phone can show**, in order: that the CP2102 or CH340 opens (the screen's line
turns from `USB open, no data` to `lidar: 10 Hz, ...`; `adb logcat | grep -i lidar` shows
the chip and any refused set-up request); that the hub carries the VESC and the lidar
together and the two permission dialogs come one after the other; that the LD06 has enough
power with the motor running (its rate stays near 10 Hz); `yaw_deg` and `clockwise` with
the box test above; that unplugging it while driving slowly stops the car and says "Lidar
lost."; and that the car stops short of a wall (cardboard first) by controller at walking
pace, then reversing.

### Following a GPS route

Routes live in `Android/data/edu.ucsd.robocar/files/routes` (the website uploads there).
Accepted formats:

- **Google My Maps**: draw a line along the path at <https://www.google.com/mymaps>, then
  ⋮ → *Export to KML/KMZ* → *Export as KML* (tick "KML instead of KMZ"), and upload the
  file. This is the easiest way to plot an exact path.
- **Google Maps directions link** (`https://www.google.com/maps/dir/32.88,-117.23/32.881,-117.235`
  or a link with dropped pins): the stops become waypoints. The car drives straight between
  them, so add stops where the path bends. Short `maps.app.goo.gl` links cannot be read:
  open them and copy the full URL.
- GPX (tracks, routes, waypoints), KML, GeoJSON, or one `lat,lon` per line (files ending in
  `.gpx`, `.kml`, `.geojson`, `.json`, `.csv`, `.txt` or `.url`, up to 4 MB).
- **Recording**: drive the car along the path (controller or by hand) with *Record* on the
  website; a waypoint is stored every `record_spacing` (2 m) and saved as GPX.

A route needs at least 2 different points (one place is for *Go to*). A line, point or stop
that is not a valid latitude and longitude (a word, `NaN`, out of range, `0,0`) refuses the
whole file, and the website says which one, with the pasted text kept to correct it. Route
names may be in any language (letters, digits and emoji of any script); spaces become `_`,
and characters no file name can have are left out. Names that differ only in letter case are
the same route, as they are to the phone's storage.

*Start* drives the route from its nearest point; *Drive the route back* drives it in
reverse order; *Go to* drives straight to one point (a `lat,lon` or a Google Maps link). A
route or a point more than `max_route_distance` (500 m) from the car is refused: it is the
wrong file, or latitude and longitude the wrong way round.

Steering is pure pursuit on a local metric frame, with a lookahead that grows with speed;
the gyroscope makes the car turn as pure pursuit asks (see below).

**Where the car is.** A Kalman filter (`robocar_autonomy::estimator`) keeps the position,
the heading, the gyroscope's bias, the odometry's scale and the GPS's slowly wandering
error, each with its uncertainty:

- *Between fixes* the VESC's speed and the gyroscope carry the position (the steering
  angle when the phone has no gyroscope). The distance is the horizontal one on a slope.
- *Each fix* is weighted by the accuracy the phone reports with it, and applied at the time
  it was measured (a phone's fix is 0.3-1 s old when the app reads it; at 1.2 m/s that is up
  to a metre): the filter goes back to that moment and replays what came after. A phone's
  GPS error is mostly slow (2-3 m that wander over a minute, `gps_bias`, `gps_bias_time`),
  so the filter follows the fixes' wander only slowly and does not let a run of fixes count
  as more than they are.
- *A fix that does not fit* the estimate (multipath near buildings: 10-40 m off) is not
  used. If fixes go on agreeing with each other and not with the estimate for
  `reacquire_time` (8 s), the estimate is moved to them (the car was carried, or slipped).
- *The GPS course over ground* (with the accuracy the phone gives for it) corrects the
  heading above `heading_min_speed` (0.5 m/s).
- *Standing still* (accelerometer quiet, wheels at rest) the gyroscope's reading is its
  bias, and the position does not drift.

The screen shows `position ±x m, heading ±y°, gyro bias` (`heading unknown` while the heading is lost).

**The heading at the start.** With a calibrated compass (below) the car knows which way it
points before it moves, and sets off along the route. Without one (or when the compass is
disturbed, or off with `compass = false`) the car drives straight at `acquire_speed` until
the GPS course shows its heading to `start_heading_error` (15°), for 15 s at most: without
a GPS course it stops and says so. In the simulation (car facing away from the route, 4
runs): by GPS course alone 5.1 s and 2.0 m driven before the heading was known, up to 13°
off; with the compass 0 m driven and 0.4° off.

**The compass** is the phone's magnetometer, uncalibrated by Android (whose own calibration
shifts while driving past the motor and steel), made level with gravity. Three things are
dealt with:

- *The car's and the phone's own magnetism* is learned while the car turns a full circle
  (or several partial ones, at any time) and kept across restarts (in the app's private
  files). Until then the compass gives no heading: "compass: not calibrated, turn a full
  circle (40% done)". The website's command `calibrate compass` forgets it and learns it
  again (after moving the phone in its mount, or changing the battery).
- *Magnetic north is not true north*: the declination where the car is comes from the
  World Magnetic Model built into Android, at the first GPS fix ("compass: waiting for a GPS
  fix" until then).
- *Disturbances* (the motor's current, rebar, a parked car beside it): a reading counts only
  when its strength, its horizontal part and its dip match the earth's field there, and when
  it turned as the gyroscope did. Its weight falls with the motor current and with speed;
  once the car is moving the GPS course takes over. "compass: disturbed (...)" says why.

**The slope** comes from the barometer: the height gained over the last 8 m driven, slow but
true, and from the phone's tilt, at once but including how the phone sits in its mount. The
mount's tilt is learned from the two while driving. The slope makes the governor brake
earlier downhill, gives the stall watch longer uphill, and makes the odometry count
horizontal metres. A phone without a
barometer says "slope: not known (no barometer)", and the car drives as if level.

**When the GPS is poor**, a running route waits: "waiting for GPS: ±12 m (needs 6 m)" while
the position is worse than `max_position_error` (6 m), and goes on by itself when it is
better. *Start* and *Go to* also wait for `settle_fixes` (3) good fixes in a row since they
were given ("waiting for GPS to settle: 1 of 3 good fixes, ±4.2 m"). A fix older than
`fix_timeout` (3 s) counts as lost, and the car stands until GPS is back. Driving with the
controller is never held by any of this.

What this gave in the closed-loop tests (`crates/robocar_core/tests/drive/gnss.rs`: 100 m
around a block with three turns, 8 runs each, phone-like GNSS at 1 Hz with a 2.5 m
wandering error and 0.3-0.8 s latency, a car with a 2° steering trim), compared with the
previous fixed-gain filter on the same runs:

| GNSS | Arrived (before → now) | Off the route, rms / worst (m) | Stopped from the goal, worst (m) | False stops |
| --- | --- | --- | --- | --- |
| Open sky | 4/8 → 8/8 | 2.34 / 6.86 → 1.41 / 3.44 | 33.7 → 3.7 | 4 → 0 |
| 20 s at ±20 m, then 6 s without | 0/8 → 8/8 | 2.46 / 8.42 → 1.58 / 4.05 | 39.1 → 3.4 | 8 → 0 |
| Multipath jumps every ~12 s | 0/8 → 8/8 | 2.41 / 9.75 → 1.83 / 4.30 | 39.6 → 5.4 | 8 → 0 |

A car that goes away from the route instead of along it is not steering (the VESC's servo
output is off, or the linkage is loose). When it has been `off_route_distance` (10 m)
further from the route than the nearest it has been since *Start* or *Resume*, for 2 s, the
route is paused and the website says how far off the car is.

#### Steering by the gyroscope

A steering angle asks for a circle: at speed v a yaw rate of v·tan(δ)/L. What the car
drives differs: the servo's trim (straight is not straight), its throw and its play, a
loose linkage, understeer, a side slope or a crosswind that pulls it aside. The gyroscope
measures the yaw rate the car really has, so the servo command is corrected until it
matches (`robocar_autonomy::steering`), long before the difference shows as a metre off the
route at the next GPS fix:

- *The loop* compares the asked angle with the angle the measured yaw rate means,
  atan(L·r/v): divided by the speed like this, one set of gains holds from walking pace to
  full speed. A PI correction (`gyro_steering_gain` 3/s) crosses over near 3 rad/s with a
  phase margin of 80° or more and a gain margin of 8 dB or more over 0.6-4 m/s and a
  steering 0.6-1.3 times as strong as assumed. Pure pursuit steers on a scale of seconds,
  five to ten times slower, so the two do not fight, and pursuit sees a car that turns as
  asked.
- *Bounds.* The correction is never more than `gyro_steering_max` (0.3) of half the servo's
  range (about 5°), changes by at most `gyro_steering_rate` (0.5 rad/s), and its integral
  stops at the servo's stops (anti-windup). It waits 0.4 s after a sudden change of the
  command, and compares against how the car would follow the command, so the car's own lag
  is not taken for an error.
- *Off* (the correction held as it is): below `gyro_steering_min_speed` (0.5 m/s; the gains
  ramp up to twice that), reversing, while the wheels slip (the accelerometer and the
  wheels disagree), and without a fresh gyroscope reading. If the car is measured turning
  against a clear turn for 1.5 s (a gyroscope whose sign is wrong), the correction goes off
  until `reset steering`, and the car says so.
- *The trim* is the slow part of the correction while driving straight (asked within 2°,
  0.8 m/s or more, not slipping, settled, not on a side slope: the phone's roll less its
  lean in the mount). It is learnt with a time constant of 10 s, at most `max_trim`
  (0.1 rad), kept in the app's files across restarts, and shown on the screen and the
  website: "steering trim +1.8°, learnt; gyro correction +0.2°". `reset steering` on the
  website forgets it (after work on the servo, or a crash). With `learn_trim = false` no
  trim is learnt or used.
- *The gain* (servo throw, linkage, understeer) is learnt the same way from steady turns
  once the trim is known (`learn_steering_gain`), within 0.6-1.3. The safety governor checks
  the circles the car can really drive with it (the servo's stops through the learnt trim
  and gain, so a trimmed car turns tighter one way than the other), and also the circle the
  gyroscope says it is driving; the navigator asks for no more than the car reaches.

`gyro_steering = false` under `[vesc]` turns it off on routes (`[teleop]` has its own).
In the closed-loop tests (`tests/drive/steering.rs`), with the correction off (as before)
and on:

| Car | Off: rms / worst off the route (m), arrived | On |
| --- | --- | --- |
| Perfect | 1.28 / 4.55, 4/4 | 1.28 / 4.57, 4/4 |
| 3° trim | 1.73 / 6.23, 4/4 | 1.31 / 4.75, 4/4 |
| Worn: 3° trim, 2° play, 85 % servo throw, understeer | 1.97 / 6.56, 4/4 | 1.31 / 4.78, 4/4 |
| Worn, on a 10 % slope | 4.64 / 10.05, 0/4 (3 paused, off the route) | 1.33 / 4.63, 4/4 |

(Routes around the block with the phone's GNSS; most of what is left is the GPS's own
error.) By controller, stick centred at 1.2 m/s with a 3° trim: before, the car drove a
circle of 6 m; now the heading changed by at most 1.6° and the car was 0.40 m off a
straight line after 24 m (worn car: 1.8°, 0.42 m). A stick held at 0.1 rad on the worn car
turned it 8 % too fast before, now within 1 %. The trim was learnt to within 0.1° on one route,
and a restart with it drives straight from the first metre (0.2° in 8 m, against 4.3°
without). With 2° of play the wheels stay within ±0.2° and the yaw rate is 0.1°/s RMS: no
hunting. While the wheels slip, the correction is held. Across a 12 % side slope the car
holds its line (0.4°, 0.11 m) and learns no trim from it.

**Detours.** A cone, a parked car or any other recognised object on the path within
`avoid_distance` (2 m; 0.5 m more while the steering is limited to what the camera sees,
see [Safety governor](#safety-governor)) makes the navigator leave the route at
`avoid_speed` (0.6 m/s, or the route's own speed if that is lower): it drives the free steering circle that turns least from the route, goes no
further than `avoid_max_offset` (2.5 m) from it, and keeps `avoid_margin` (0.30 m) beside
the car. An object leaves the camera's picture before the car has passed it, so the detour
lasts until the car has driven (by odometry) past where the object was last seen, and until
then it does not steer towards the object's side, nor stops for `avoid_max_offset`. So
along a row of objects across the route (cones, parked cars) a detour can follow the row
further out than `avoid_max_offset`, to its end: in the simulation a row ending 5 m to the
side was gone round 7.5 m from the route. It goes no further than `off_route_distance`
(10 m), where the route pauses ("paused: the car is N m from the route"). When there is no
way around within `avoid_max_offset` the car stands ("blocked: no way around near the
route, waiting") until the way clears, or until *Stop*, *Pause* and *Resume*, or *Start*;
before a long row it does that. The navigator never reverses.

**People** are not driven around: the governor holds the car while a person is in the path
(within `half_width` + `person_margin`, 0.60 m, of its centre line and 4 m ahead), the
navigator reports WAITING, and the route goes on by itself once they have left. With
`people = "around"` under `[safety]` they are driven around, and with `"obstacle"` (or
`cones = "obstacle"`) the car waits behind them instead (see [People and traffic
cones](#people-and-traffic-cones)).

**A route waits while nobody looks for people.** When no frame the model has seen has
arrived for 1 s (the model is loading or has failed, or the camera has stopped), a running
route holds with "waiting: the camera is not looking for people", and goes on by itself
when the model looks again. The car says "Waiting for the camera." Driving with the
controller is not affected by this (but see *No camera, no driving* above).
`require_people_check = false` switches it off: people are then obstacles and nothing more.

The website's commands are the navigator's text commands: `start [route]`, `load <route>`,
`goto <lat,lon>`, `reverse`, `pause`, `resume`, `stop`, `speed <m/s>`, `record <name>`,
`mark`, `record stop`, `record cancel`; and `calibrate compass`, `reset steering`.

GPS accuracy limits what the car can follow. A phone's GNSS is good to about 3-5 m in the
open, worse near buildings and trees, and the filter cannot remove the slow part of that
error: it shifts the whole path by a few metres for a minute at a time. Use wide paths (a
car park, a quad), and keep `goal_tolerance` (2 m) and the paths' width in line with that.

### The camera and the detector

The app opens the phone's back camera through NDK Camera2 at about `[camera]` width x
height (640x480) and `fps` (15), turns each frame upright using the gravity sensor, and
hands it to the detector (`crates/robocar_vision`). Two detectors run on it:

- **LibreYOLO9t** (YOLOv9-T, COCO classes): people, bicycles, cars, motorbikes, buses,
  trucks, traffic lights, stop signs, dogs, cats (the `classes` key), with scores above
  `conf`. It runs with TensorFlow Lite (`crates/robocar_tflite`), on the hardware chosen by
  `accelerator`:
  - `auto` (default): the phone's NPU or TPU through NNAPI (a device of type *accelerator*,
    such as a Pixel's Tensor TPU or a Qualcomm or MediaTek NPU), else the GPU delegate,
    else XNNPACK on the CPU with `threads` threads;
  - `npu`, `gpu` or `cpu`: only that one, falling back to the CPU if it cannot be used.

  A delegate that cannot be applied, or takes none of the model's operations, is skipped.
  The screen and the website say which one runs and its time per frame. NNAPI is
  deprecated from Android 15 on but still works where the phone's vendor ships a driver.
- **A colour detector for traffic cones**, which COCO has no class for (`cone_*` keys).
  Orange blobs that do not stand on the ground are ignored (`cone_floor_check`).

The model loads in the background. While it loads, if it fails, or if it fails later, the
detector says why, keeps finding cones, and tries the model again later.

Each object gets a distance, a bearing, a position in the car frame and an *in path* flag.
What the geometry needs comes from the phone where it can, from `[detector]` otherwise:

| | From |
|---|---|
| horizontal field of view | the camera's own characteristics (focal length and sensor size); else `hfov_deg` |
| tilt | the phone's gravity sensor, learnt while the car stands still for 2 s and held while it drives (plus `tilt_offset_deg`); before the car has stood still, the gravity sensor smoothed over about a second; else `camera_pitch_deg` |
| height above the ground | `camera_height` (measure it) |
| position ahead of the rear axle | `camera_x` |
| aim left or right | `camera_yaw_deg` |

The website and the screen show the result, for example "field of view 66.0° (camera),
aimed straight ahead (configured), 0.40 m ahead of the rear axle and 0.20 m high
(configured), tilted 7.5° down (learnt standing still, ±0.7°)": each value with where it
came from, and the tilt with the error the distances take it to have. Only the tilt is
learnt; *Recalibrate camera* on the website forgets it.

Why the tilt is learnt standing still: driving, the gravity sensor leans with every
acceleration (atan(a/9.81): 2 m/s² is 11.5°). Braking it says the camera looks further
down, so every ground distance shrinks (a person 10 m ahead read 1.2 m at the end of a
2 m/s² stop, and the car stopped for them); speeding up, everything moves away (a person
3 m ahead read 4.7 m). The phone is rigidly mounted, so its tilt to the car does not
change: it is measured when gravity is gravity alone (wheels at rest, the phone quiet, for
2 s), with the slope the car stands on added back when the car knows it, and kept. Before
the car has first stood still the gravity sensor is used as it is (±3° while driving).

#### How far away

Every object that stands on the ground gets two distances, each with its error:

- **the ground**: where the box's bottom meets the ground, h / tan(tilt + angle below the
  picture's centre). Its error is an angle: the tilt's (0.5° learnt standing still, 1°
  from gravity at rest, 3° from gravity while driving, 2° from `camera_pitch_deg`; 0.5°
  more for the ground's own unevenness), 2 px plus 2 % of the box for its bottom edge,
  and 1.2 cm of `camera_height`. An angle error matters as the distance squared: 2 m
  ahead it is ±10 %, 10 m ahead ±3 m or more;
- **the size**: the focal length times the class's height over the box's height (a person
  1.7 m; smaller ones, children and people sitting, ±35 % in log, larger ±15 %, none taller
  than 2.3 m). Good to about 15-35 % at any distance; it takes a child for an adult
  further away.

The two are combined where both fit (the least squares of their errors, in log distance,
with a 68 % interval). When they disagree beyond their errors (χ² over 6.6, 1 %), one
goes: a ground further than the size is dropped (nothing is taller than the size allows),
and so is a ground nearer than the size when it says 2 m or more (a tilt error, much more
likely than a person half the height); nearer than 2 m the ground is kept, and the car
stops. A box cut by the bottom of the picture has no ground: the object is at most as far
as where the bottom row meets the ground. One cut at the top has no size: the object is at
least as tall as the box. A person wider than tall (sitting, lying, bent) and the colour
detector's cones (part of a cone) count as possibly much smaller. Other classes (traffic
lights, signs) get the size alone.

With every combination of the tilt 3° wrong either way, the box's bottom 2 px high to 5 px
low and the field of view 5° off (`cargo test -p robocar_vision range_tests --
--nocapture` prints the table): an adult 10-25 m ahead was in the path (4 m) in 15-24 of
84 cases before and in none now, and half the distances are within 10 % (before, 15 %;
nine in ten within 20-35 %, before 70-87 %). With the tilt right, adults are within 25 %
at every distance. Near ones stay near: within 2 m everyone, child or adult, is in the path
with the tilt 2° wrong; within 3 m nobody is put more than 1.75 times too far with it 1°
wrong, or 2.2 times at 3° (before, 3.2). The unavoidable case is a child near the car with
the tilt wrong upwards: the ground and the size then both say too far. Children further
away read about 1.6-1.9 times too far (the size takes them for adults): they are far.

The website's list says it, for example "person 12 m ±3 (size, ground rejected: 4.1 m)" or
"person 2.1 m ±0.3 (ground+size)": the distance, half its 68 % interval, and what it came
from ("ground", "size", "ground+size", "size, ground rejected", "ground, size rejected",
"cut by the edge"); `/api/status` has the same as `distance_m`, `sigma_m`, `method` and
`ground_m`. The camera view's boxes say "person 12m+-3".

The picture is turned upright from gravity in 90° steps, so the phone may sit either way up
(see [Mounting the phone](#mounting-the-phone)). A phone that leans sideways is not corrected:
mount it level. Landscape, which the screen needs anyway, is also best for the detector: the
model's input is a landscape 640x480 picture, so a portrait picture is shrunk and padded at
the sides and the detector sees less detail.

#### At night

The camera keeps its frame rate fixed (15 fps), so auto exposure can never expose longer
than one frame (67 ms, about 8 cm of travel at 1.2 m/s); in the dark it raises the ISO
instead, which makes the picture noisy but not smeared. The phone's flashlight, next to the
back camera, serves as a headlight (`[camera] torch = "auto"`, or `"on"` / `"off"`): it lights
after 2 s darker than `torch_on_lux` (5 lux, judged from the camera's exposure and ISO, with
the light sensor as a check) and goes out after 5 s brighter than `torch_off_lux` (50 lux). It
stays on at least 10 s and off at least 5 s, and if it keeps going out soon after lighting
(a wall close ahead that it lights itself) it waits longer before trying again; it goes out
whenever the camera closes.

**Switching it while the car runs.** `torch` is only the mode the app starts in. The
website's *Headlight* section (*Auto*, *On*, *Off*), the drive page's button or its L key,
and the controller's **Start** (Auto → On → Off) switch it at once: the camera takes the
new mode through its open session within about a second, without reopening. The car says
it once ("Headlight on.", "Headlight off.", "Headlight automatic."), and the website, the
status JSON and the screen's light line (`light: night; headlight on: lit`) show what the
camera reports, not what was asked: "this phone has no flashlight", "the camera is not
open, so it is out" (the app in the background: it lights again when the app comes back),
or "Android put it out (the phone may be too hot)". Switched back to *Auto* it starts from
the state it is in (lit stays lit, dark stays dark), then follows the light with the usual
2 s and 5 s, without the least times above, which are against the torch switching itself
and not against a person. Switching never moves the car and works during the emergency
stop. It is not remembered: after a restart the headlight is `torch` again (change that on
the Settings page, where it applies at once). On the PC, `web_sim` plays the torch with a
stand-in, lit at once; type `night`, `day`, `noflash`, `flash`, `background` or
`foreground` on its input to try the rest.

The detector is not changed in the dark: on simulated night
pictures people scored within about 0.1 of daylight down to 1/128 of the light and almost
nothing was found below that, and a lower `conf` would only add false people (each one
stops the car). Slowing down and waiting in the dark is the governor's job (see *Light*
under [Safety governor](#safety-governor)). The phone's light sensor sits on the screen side
and reads the sky or the car, so it only backs up the camera's own measure.

The proximity sensor is not used: it reaches about 5 cm, mostly says only near or far, and
faces backwards on a phone whose camera looks ahead.

### Sound

Music and speech play through the phone's speaker (or whatever Android routes sound to: a
Bluetooth speaker works). The output reopens by itself when that changes.

**Situation music**: put mp3, ogg, wav or flac files in `music/<situation>/` for `idle`,
`manual`, `cruise`, `caution` (slowing or going around something), `stopped` (person or
obstacle) and `arrived`. The music changes when the situation has lasted a few seconds;
files directly in `music/` are used when a folder is empty. `auto_music` switches it on at
start.

**Announcements** are spoken by the phone's text-to-speech engine (`voice` is its language
tag, `speech_rate` its speed), between the music, which pauses while the car speaks:
"Starting the route campus loop.", "Person ahead. Stopping.", "Thank you. The path is
clear. Resuming.", "Obstacle ahead. Going around it.", "Stop sign ahead.", "Waiting for the
camera.", "We have arrived at the destination.", "Emergency stop.". `announcements` and
`announce_detections` (what the camera sees) switch them at start; the website switches them
while running. If the phone has no text-to-speech engine, the car is silent but the music
plays.

## Configuration

One file, `robocar.toml`, with a table per part: `[vesc]` (gains, servo limits, timeouts),
`[teleop]` (the controller's speeds), `[safety]` (car outline, stopping, speed limits,
obstacle radii), `[navigator]` (cruising, pursuit, GPS, detours, recording), `[detector]`
(classes, accelerator, where the camera sits, cone colours), `[audio]` (sound, voice, the
website's address and its camera view), `[camera]` (stream size and rate), `[lidar]` (the
optional lidar: whether it is used, where it sits, what of its scan is used) and
`[simulator]` (trying the app without the car). `config/robocar.toml` is the
shipped one, with every key documented; the defaults in the code are the same values.
Edit it on the website's [Settings](#settings) page (checked before it is saved, applied
without restarting the app for most keys), or over USB (see [Files on the phone](#files-on-the-phone)).
On the PC, `robocar_config` is the one place that reads it as the app does (`load`, `check`,
`defaults`, and `live`: which keys can change while the app runs).

**Calibrate before driving.** `speed_to_erpm_gain`, `steering_angle_to_servo_gain/offset`
and `servo_min/max` start from common F1TENTH values, not measurements of this car. The car
outline (`half_width`, `front_x`, `rear_x`, `wheelbase`) appears under `[safety]` and
`[navigator]` (and `half_width` under `[detector]`): keep them the same. `max_steering`
under `[safety]` and `[navigator]` is what the servo reaches at full lock: measure the
turning radius and set `atan(wheelbase / radius)`.

## How this was tested

No phone and no car were available. Everything ran on Linux (x86_64) without hardware:

* **Unit tests**, `cargo test` on the host: route import (Google Maps links, My Maps KML,
  GPX, GeoJSON), pure pursuit, clearance along steering arcs, stopping speeds, the safety
  rules and the person latch, cone detection on synthetic images, camera geometry, music and
  announcement choices, the website's forms and route storage and the 3-second release
  rule, the VESC protocol against CRC check values and fuzzed input, and that the shipped
  `robocar.toml` parses for every part.
* **The app's own logic**, also on the host: the USB descriptor parsing and the usbfs I/O,
  the lidar adapters' set-up requests (CP210x, CH34x and its baud divisor) and descriptors,
  which device is the VESC and which the lidar on a hub, one permission dialog at a time,
  the GNSS fix conversion, the gamepad mapping, the screen's drawing and touch areas, the
  emergency stop bar, the configuration split, the camera's colour conversion and rotation,
  field of view, tilt, yaw rate and orientation from sensor readings. The Android parts
  (JNI, Camera2, sensors, AAudio, the window) build for `aarch64-linux-android` but have
  only been compiled.
* **Closed-loop drives**, `crates/robocar_core/tests/drive`: the car's own control code (the
  controller, the navigator, the governor and the VESC driver, exactly as the app runs them)
  drives a simulated car (`crates/robocar_sim`: actuator lag, steering trim, odometry
  error) with a simulated
  phone GNSS (1 Hz, noise, a wandering bias, latency), gyroscope and camera with detector
  (about 65° wide, distance noise, missed objects, latency, frames without the model). The
  scenarios assert on what the car physically did: routes of four shapes under several kinds
  of GPS error, with and without the gyroscope; cones and a parked car on the route; a
  person stepping in and out (the car must stay more than 2 m away); the camera stopping,
  also with a person in the path (the car must not move until it is back); the model not
  running; GPS lost and jumping; driving at a parked car and at a person by hand, with cars
  that brake worse than assumed; the emergency stop, pause and resume; recording a route
  and driving it.

  ```bash
  cargo test -p robocar_core --test drive -- --nocapture --test-threads=1
  ```
  prints what the car did in each.
* **The in-app simulator**, `cargo test -p robocar_sim`: the car's own code drives the
  emulated VESC through `Car::run_vesc` in real time (it moves, the E-STOP stops it, the
  odometry matches the distance driven); a route driven end to end; a person seen by the
  camera and a virtual one stop it; switching on or off and a real VESC appearing engage the
  stop; the `[simulator]` table with nonsense. The website's simulator section and API, and
  the screen's button and map with empty and nonsense data, are tested in `robocar_audio`
  and `robocar_android`.

  The Pi's scenarios with walls, kerbs and reversing at a wall are gone for the camera
  alone: without the lidar the car fails them ([What the camera cannot see](#what-the-camera-cannot-see)).
* **The lidar** ([The lidar](#the-lidar-optional)): the LD06 packet parser (CRC, framing,
  resynchronising after garbage, whole revolutions); its points in the car's frame, the
  masks and limits; the governor with its points (stopping for a wall ahead and behind, a
  stale scan, a lost lidar holding the car, the loss accepted); the screen's line, the
  website's line, drawing and JSON. Closed-loop (`tests/drive/lidar.rs`), with an emulated
  LD06 whose bytes go through the same parser: a wall the camera cannot see (stopped short
  with the lidar, driven into without), reversing at a wall, the lidar unplugged mid-drive
  and plugged back, and never plugged in; and in the in-app simulator, the website's wall
  and lidar buttons. Nothing of it has run on a phone or with a real LD06.
* **The model conversion**: `onnx2tflite`'s output is run op by op against tract (the ONNX
  reference) on small graphs for every kind of operation the model uses, and on the real
  model when `ROBOCAR_TEST_ONNX` names it. With `ROBOCAR_TFLITE_LIB` (a TensorFlow Lite
  library built for Linux by `scripts/build-tflite.sh linux-x86_64`) and
  `ROBOCAR_TEST_PHOTO`, the converted model also runs through TensorFlow Lite's C library on
  a photo and is compared with tract. On two street photos tract, the converter's own
  interpreter and TensorFlow Lite (XNNPACK) found the same objects with the same boxes, with
  float32 and float16 weights, at 480x640 and 640x640 (25.7 ms a frame for float16 at
  480x640 on a 4-core x86 desktop, against 85–90 ms for tract). The NNAPI and GPU delegates
  have not run anywhere.
* **Every situation, including nonsense**: each part also has tests that sweep its inputs
  and settings rather than a few examples. Every `robocar.toml` key with the wrong type,
  `nan`, `inf`, zero or negative; every way the emergency stop can be asked for; frames of
  every size and odd camera poses; people, cars and cones at every distance and offset;
  stalls and wheel slip; damaged VESC frames; malformed and oversized website
  requests; malformed models; the model loading on one thread and running on another. About
  900 tests in all (`cargo test --workspace`); over 100 bugs they found were fixed, each
  with the test that found it.
* **The APK**: built with `scripts/build-apk.sh` and checked with the SDK's `aapt2 dump
  badging`, `apksigner verify` (v2 and v3 signatures) and `zipalign -c -P 16`, also in CI.
  It has not been installed on a phone.

### Known limits

What the software does not solve. Each is a decision for whoever drives the car.

* **Without the lidar, no depth: only recognised objects are obstacles.** Walls, kerbs,
  steps, posts, fences, unknown objects and anything beside or behind the car are not seen,
  by controller or on a route. Drive only where the way is open, with a hand on the
  controller. See [What the camera cannot see](#what-the-camera-cannot-see).
* **The lidar is optional and its support untested on a phone.** The USB set-up of its
  adapter (CP2102, CH340), the hub with the VESC, the permission dialogs, its power and the
  mounting have only been tested against the chips' documented protocols and a simulated
  LD06 ([The lidar](#the-lidar-optional) lists what to check). With it, things lower than
  its plane (kerbs, steps) are still not seen, people are still the camera's alone, the
  camera is still required, and a route does not go around what only the lidar sees: it
  stops there and waits.
* **Distances are estimated** from where an object meets the ground and from its typical
  size ([How far away](#how-far-away)). They are only as good as `camera_height`, the tilt
  learnt standing still and the field of view; a child is taken for a further adult by
  the size, and near the car with the tilt wrong upwards both say too far (up to 1.75
  times 3 m ahead with 1° of error). Things that do not stand on the ground (a balcony, a
  dog on a wall) get the size alone; a box cut by the picture's edge, a bound.
* **`people` and `cones` under `[safety]` can take protections away.** With
  `people = "around"` or `"obstacle"` the car no longer stands 3 m from a person: it passes
  or approaches them as close as `stop_distance` (0.35 m) plus the distance the detector
  misjudges, and a person missed for a frame or two is not held for. With `"ignore"` (people
  or cones) the car drives into what the camera sees. The screen and the website say so for
  as long as it is set ([People and traffic cones](#people-and-traffic-cones)).
* **A parked car square across the route** is often not got round: the car stops about
  1.5 m short of it and waits for good ("blocked: no way around near the route, waiting";
  it does not reverse). In the simulation a parked car dead centre on the route, or up to
  0.7 m to one side, was got round (0.5 m or more from it) in 4 drives of 12; in the other
  8 the car stood and waited.
* **Phone GNSS is about 3-5 m and about 1 Hz.** The route is where the GPS says it is: a
  person standing on the drawn line may be passed beside instead of stopped for, and a
  bystander next to the line may hold the car for as long as they stand there. The slow
  part of the error (2-3 m wandering over a minute) cannot be filtered out: nothing on the
  phone measures it. The whole path shifts with it, and a detour's `avoid_max_offset` is
  measured from where the GPS puts the route.
* **The steering's correction trusts the gyroscope.** A gyroscope with its sign wrong is
  caught only at the first clear turn; until then the correction can steer up to about 5°
  the wrong way. The heading hold drifts with whatever is left of the gyroscope's bias
  (a tenth of a degree a second or so once the phone has lain still). A car that sets off
  on a long side slope takes it for the phone's lean in the mount and learns some trim from
  it, which level ground takes back out.
* **Kerbs are found by touching them.** The camera does not see them; the stall watch stops
  the car after `stall_time` against one. It does not prevent the touch.
* **Collisions are not detected.** The car does not notice hitting something it did not see
  coming: the camera (people, cones, vehicles), the lidar where there is one, and the stall
  watch are what protect it, and
  the E-STOP is pressed by a person.
* **A phone without a gyroscope** steers by the steering angle between fixes: heading
  errors grow faster, and in a bad GPS stretch the car waits sooner, up to 10 m off the
  route (in the simulation, after a 50 s stretch; it then turns back to the route and
  arrives, 4 routes in 4). Without a barometer the slope is
  not known (no earlier braking downhill); without a magnetometer the car drives a few
  metres to find its heading.
* **Local magnetic fields** (rebar, manholes, a parked car, a steel post) bend the compass.
  The checks catch strong ones; a weak one beside the car at the start can still give a
  heading 10-20° off (a parked car alongside gave 17° in the simulation), which the GPS
  course corrects within a few metres. Start routes away from steel.
* **A silent controller is not a released controller.** A controller that goes out of range
  keeps its input device until Android drops the Bluetooth link; until then its last state,
  LB and throttle included, stays in force. Try it (first drive) and know how long it takes.
* **The website is a dead-man's switch for driving by joystick, not for routes.** The drive
  page stops the car within `web_timeout` when it goes quiet, but a route started from the
  website drives on when the phone that started it loses the Wi-Fi. A browser that keeps
  sending while its user looks away (a key held down by something on the keyboard, a
  stuck mouse button) keeps driving, as a controller with LB taped down would. And the
  website has no password: anyone on the same network can drive the car from it (the drive
  page or a route) and watch its camera (`web_driving = false` under `[teleop]` turns the
  drive page off, `camera_feed = false` under `[audio]` the camera view).
* **A VESC that hears nothing lets go.** If the app dies or the USB cable comes off, the
  firmware keeps the last command for its timeout (1 s by default) and then releases the
  motor without braking. A shorter timeout with a brake current is set in VESC Tool.
* **The phone runs on its own battery** while it is the USB host (see HARDWARE.md). A
  phone that dies or turns its screen off stops the car (emergency stop, then the VESC's
  timeout), possibly in the middle of a route.
* **Turning hard is turning blind, so the car turns slowly.** The camera sees about 65°
  ahead, so with more than about 13° of steering none of the car's own path is in the
  picture. The governor limits the speed to what stops within the part it sees (about
  1.8 m/s at 5°, 0.7 m/s at 10°) and stands the car from about 13° until the wheels are
  straightened: tight turns by controller are slow, and full lock does not drive at all.
  Routes take corners on a 1.8 m circle instead of the 1.2 m the servo allows. Only the
  centre of the car's path is asked to be in view: something on the inner side of a turn,
  within half the car's width of that line, can still be out of the picture. With
  `blind_turns = true` the governor does not slow down for it, as before.
* **Objects close below the lens are forgotten.** A car that has stopped closer to
  something than the bottom of the picture reaches can drive on into it.
* **VESC faults and a low battery are shown but not acted on.** Watch the voltage on the
  screen.
* **An emergency stop by the controller's B and a release on the screen or website at the
  same moment** are not ordered: the release can win. Release only with the controller in
  hand.
* **A model with three calls hung in the driver at once is switched off** until one of
  them returns, or the app restarts (the screen says so); meanwhile only the cones found
  by their colour are obstacles and routes wait. A call that stalls and then returns
  (more than 3 s) only costs a reload.
* **Nothing has run on a real phone.** Everything Android-specific (USB, the lidar, GNSS, the camera,
  the sensors' signs, text-to-speech, the controller, the accelerators) is untested
  hardware-side. The next section lists it.

## First drive: what only the car can settle

Everything above ran without a phone and without the car. The steps below are what that
cannot show, in the order to do them. Each stage assumes the one before it passed. Keep the
wheels off the ground until stage 3. `adb logcat -s robocar` shows the app's log on a
computer.

### 1. The phone alone

1. **Install and start.** The app opens and shows "starting: ..." and then status lines
   within a few seconds, without "Application not responding". Allow the camera and the
   location; the yellow "Permission missing" line goes away.
2. **Camera and the two landscapes.** A picture, upright, with the floor at the bottom.
   Turn the phone over to the other landscape while the app runs: the screen turns, the
   picture stays upright, nothing is drawn under the camera's cutout on its new side, and
   the sensors line changes between `landscape, USB port left` and `... right`; the bar
   still stops the car at its left and right ends. Someone standing on the camera's left is
   on the left of the picture (and of the website's camera view) in both landscapes.
   `camera ...: 640x480 at 15.0 fps` (or near) in the status.
   Tilting the phone down by about 10° changes the calibration line's tilt by about 10°
   *down* (gravity). The field of view says `(camera)` and a plausible value (60-80°).
3. **Model.** The model line reaches `ready: <device>, N ms`. Note which device (an NNAPI
   accelerator, the GPU delegate, or XNNPACK CPU), how many operations it took, and the
   time: routes are only sensible at a few frames a second. Try `accelerator = "gpu"` and
   `"cpu"` too (on the website's Settings page, under `[detector]`; it needs *Force stop*)
   and keep the fastest that works. Stand 2 m in front of it: a red `person 2.0
   m` box.
4. **GNSS.** Outdoors: `GPS: <lat>, <lon> ±N m` within a minute, a speed when walking with
   the phone. "GPS: off" means Location is off in Android's settings. In logcat, note how
   many fixes a second the phone gives (1 on most, up to 10 on some) and how old they are
   (the time a fix waits shows as the difference between its time and now). Leave it lying
   still in the open for 5 minutes and watch how far the position wanders and what
   accuracy it claims: if the wander is often more than `gps_bias` (2 m) or the claimed
   accuracy much smaller than the scatter, raise `gps_bias`.
5. **Sensors.** The status says which the phone has and how it sits: `sensors: gravity,
   gyroscope, compass (raw), barometer; landscape, USB port right`, and what is missing
   ("no barometer": no slope; "no compass": the car drives a few metres to find its
   heading). Outdoors, after the first fix, the compass line
   says "not calibrated, turn a full circle": that is right until it is calibrated on the
   car (step 18).
6. **Sound and Settings.** A quick phrase on the website is spoken in the chosen voice;
   music uploaded on the Settings page into `idle` plays. On the Settings page change
   `[audio] volume` and *Save and apply*: the emergency stop engages, the new volume is heard
   at once, and `robocar.toml.bak` appears next to `robocar.toml` (over USB).
7. **Background.** Press home and come back: the bar is yellow, "The app was in the
   background", and the website refuses Release until the app is back.
8. **Simulator.** With no VESC, tap `SIMULATOR ON (no car)` (or use the website; see
   [Simulator](#simulator-trying-the-app-without-the-car)): the stop engages, the banner and
   the map appear. Release, hold LB and drive the simulated car with the sticks; record a
   short route and drive it; stand in front of the camera while it drives and see it stop.
   Plug the VESC in while it simulates: the simulation ends with the stop engaged.

### 2. On a stand: the VESC and the controller

9. **VESC settings** (VESC Tool). *Enable Servo Output* must be on (it is off by default in
   firmware 6: no steering at all without it). Note the app timeout and its brake current
   (defaults 1000 ms and 0 A: the motor is released after 1 s and the car coasts), and
   `s_pid_min_erpm` (default 900: no speed below 0.195 m/s). `min_speed` under `[safety]`
   (0.2) has to be at or just above `s_pid_min_erpm / speed_to_erpm_gain`.
10. **USB.** Plug the VESC into the phone through the OTG adapter: the permission dialog,
   then `VESC 12.4 V, firmware ...` on the screen. If it stays at "USB open, no answer from
   the VESC yet", the USB link is the problem (logcat says more). Unplug and replug: it
   comes back by itself, and nothing moves.
11. **Controller.** Pair it, then: `controller connected` on the screen. Hold LB and push
   the left stick up: the wheels turn forwards; right stick left: the wheels steer left; B
   stops (yellow bar). If a direction is wrong, set `invert_throttle` or `invert_steering`.
   If the sticks do nothing or the wrong stick steers, the controller reports other axes
   than expected (logcat shows its input device).
12. **A stop is a brake.** From 1 m/s to zero, the wheels stop at once instead of spinning
    down. With no camera picture (cover the lens briefly, or leave the app), the wheels
    do not turn at all.
13. **Controller lost.** Hold LB and the stick, switch the controller off, and time until
    the wheels stop; repeat by walking out of range. Note how long it takes.
14. **Website.** E-STOP stops the wheels; a second tap does not release it; Release works
    3 s later; a route goes on only after Resume.

### 3. On the floor, by controller

15. **Measure the car.** Outline (`half_width`, `front_x`, `rear_x`), the turning radius at
    full lock both ways (`max_steering`; with `blind_turns = true` under `[safety]` for
    this, as the car does not drive at full lock otherwise), the servo offset until it runs
    straight, and 5 m driven against the speed shown (`speed_to_erpm_gain`). Measure
    `camera_x` and `camera_height` (lens to floor).
16. **Distances.** Stand the car still for 3 s on level ground (the website's calibration
    line then says "learnt standing still"; the field of view should say "(camera)" and be
    60-80° for a phone's main camera: over 85° is the ultra-wide's lens data, and every
    distance is then too short). A person at 2, 5 and 10 m straight ahead, measured with a
    tape: the website's list says how each was placed. At 2 m it should be "ground+size"
    within about 10 %. If the ground's distances are off (the near ones most), correct the
    tilt: `tilt_offset_deg` += degrees(atan(h / true) - atan(h / shown)), with h
    `camera_height`, from a person 2-3 m away (the ground's own distance, as "ground" or in
    "size, ground rejected: N m"); a positive result means the camera looks further down
    than the phone says. If every distance is off by the same ratio, `camera_height` is
    wrong. At 10 m the person must not be in the path, and the list should say "size" or
    "ground+size" with about ±3. Then a cone at 1 m and a seated person at 2 m: both near.
    A cone 1 m to the left is placed left (yaw sign). A real cone is a `traffic cone`;
    somebody in an orange top is not.
17. **Steering by the gyroscope.** By controller at 1-1.5 m/s with the stick centred, on
    level ground: the car drives straight, and the screen's steering line goes from
    "learning" to "steering trim ±N°, learnt" within a minute or so; N is the servo's trim
    (more than 3° is worth taking out with `steering_angle_to_servo_offset`). Hold the stick
    a quarter left: the car circles left steadily, without the steering twitching. If it
    swings from side to side, or the screen says "the gyroscope turns against the
    steering", set `gyro_steering = false` (both tables) and check the gyroscope's sign
    (next step). Restart the app: the trim is still there.
18. **Turning and the compass.** Away from cars and steel, on the website give `calibrate
    compass` and drive one slow full circle each way by controller (less than half lock:
    the car stands at full lock): "compass: good, ±N°"
    (the calibration is kept). The GPS heading, the gyroscope and the compass must agree
    while the car circles (a gyroscope or a compass whose sign is wrong makes routes swing:
    the closed-loop tests cannot see that). Then stand the car facing a known direction (a
    straight kerb on a map): the website's heading should be within about 10°. Turn the
    phone over to the other landscape in the mount: after 20 s the compass line asks for a
    full circle again; drive it, and the heading should again be within about 10°. Note
    what the compass line says with the motor running hard: "disturbed (...)" there means
    the phone sits too close to the motor or the battery cables.
19. **Stall.** By controller at walking pace, drive gently into a cardboard box held in
    place: "Stalled" within 2-4 s. Drive into a kerb: "Stalled" and the throttle cut until
    the stick is let go.
20. **Braking.** From 1 and 2 m/s to zero: measure the distance. `decel` must not be
    more than the car really does, `reaction_time` not less than its delay. `max_speed`
    (`[safety]`) and `turbo_speed` ship at 2.0 m/s; raise them only after measuring the
    braking from the higher speed too.
21. **A person.** Walk into the path at 1 m/s: the car slows from about 4 m and stands about
    3 m away, and drives on by itself when the path is clear. Then walk beside the path,
    1 m and 2 m from it: note where the car stops for you and where it passes.
22. **A parked car or a large box.** Driven at by hand: the car stops short of a car; it does
    **not** stop for a box the model does not recognise. Know which things it sees.

### 4. Outdoors, on a route

23. **Links.** Paste one real Google Maps directions link and one place link and check the
    waypoints on the website's map before driving them.
24. **First route** at 0.5 m/s (`speed 0.5`) in an open car park: the car first drives a
    few metres straight to find its heading, then follows; it stops within `goal_tolerance`
    of the end. With a calibrated compass it sets off along the route at once instead.
    *Start* first waits for three good fixes ("waiting for GPS to settle"). Cover the camera
    on the way: the car stands within a second and goes on when it sees again. Drive a route
    past a tall building or under trees: "waiting for GPS: ±N m" when the phone's accuracy
    is worse than 6 m, and on by itself after; note how often it waits and raise
    `max_position_error` only if the paths are wide enough.
25. **E-STOP on the route**, then walk the website's phone out of Wi-Fi range while the car
    drives: it keeps driving. The website is not a dead-man's switch for routes; the
    controller's LB is. Then drive from the drive page (`/drive`) on a phone and walk it out
    of Wi-Fi range, or lock it, while holding the joystick: the car stops within
    `web_timeout` (0.4 s) and says "Website driver gone. Stopping.".
26. **Cone on the route**, then a parked car beside it: round it and back, about 0.3 m from
    it.
27. **Battery.** Note how fast the phone's battery drains while driving with the screen on
    and the model running, and charge it between drives.
28. **A slope and the dusk.** Drive a ramp: the slope line shows it (within about 3 %),
    and the car brakes earlier going down. At dusk the screen's light line goes to dusk and
    night and the car slows to about 1 m/s (0.5 m/s once the exposure reaches its 67 ms);
    note the light at which it says "too dark".

## Development

```bash
cargo test
```

runs the workspace's default members (everything except `crates/robocar_android`'s
Android-only parts: `robocar_hw`, `robocar_autonomy`, `robocar_core`, `robocar_vision`,
`robocar_audio`, `robocar_tflite`, `robocar_sim`, `robocar_config` and `tools/apkpack`) on any Linux machine. On Linux
`robocar_audio` plays through ALSA, so the ALSA headers are needed (`libasound2-dev` and
`pkg-config` on Ubuntu). The app crate's host-testable logic:

```bash
cargo test -p robocar_android
```

The detector on photos, on a desktop (tract on the CPU, no phone):

```bash
cargo run --release -p robocar_vision --example detect_pictures -- \
    target/apk-cache/LibreYOLO9t.onnx photo.jpg --pitch 5
```

(`build-apk.sh` leaves the downloaded model in `target/apk-cache`.)

The model conversion against the real model and the real TensorFlow Lite library:

```bash
scripts/build-tflite.sh linux-x86_64 target/tflite-linux
ROBOCAR_TFLITE_LIB=$PWD/target/tflite-linux/lib/libtensorflowlite_c.so \
ROBOCAR_TEST_ONNX=$PWD/target/apk-cache/LibreYOLO9t.onnx ROBOCAR_TEST_PHOTO=$PWD/photo.jpg \
ROBOCAR_TEST_SIZE=480x640,640x640 \
    cargo test --release -p robocar_tflite real_model -- --nocapture
ROBOCAR_TFLITE_LIB=$PWD/target/tflite-linux/lib/libtensorflowlite_c.so \
ROBOCAR_TEST_ONNX=$PWD/target/apk-cache/LibreYOLO9t.onnx ROBOCAR_TEST_PHOTO=$PWD/a.jpg,$PWD/b.jpg \
    cargo test --release -p robocar_vision the_engines_find -- --nocapture
```

The Linux build of TensorFlow Lite compiles TensorFlow v2.22.0 from source with CMake
(about 16 minutes on 4 cores) and needs `cmake`, `ninja` (or make), `git`, a C++20 compiler
and `python3` (XNNPACK's CMake runs two small scripts; standard library only). Its sources
are pinned in `third_party/tflite/version.env` and `deps.lock`. It is only for these tests:
the APK uses Google's prebuilt library.

`config/robocar.toml` is parsed by the tests of `robocar_core`, `robocar_vision`,
`robocar_audio` (`tests/shipped_config.rs`) and `robocar_sim`: a key the code does not know fails them. Run the
closed-loop drives after changing the governor, the navigator or the defaults.

## License

Everything in this repository, except what is listed below, is licensed under the
**WTFPL**, version 2 (the text is in [`LICENSE`](LICENSE); `license = "WTFPL"` in the root
`Cargo.toml`; the exceptions are also in [`NOTICE`](NOTICE)): the code, scripts,
configuration, documentation and the test signing key in `keys/test/`. The exceptions:

* **`third_party/tiny_http/`**: tiny_http 0.12.0 is not this project's work and keeps its
  own licence, MIT or Apache-2.0 (`LICENSE-MIT`, `LICENSE-APACHE` there). The changes made
  to it for the car (marked `// robocar:`, listed in `ROBOCAR.md`) are WTFPL as well.
* **The models**, which are not in the repository: the build downloads the model and its
  licence (below) and keeps that licence.
* **`slides.pdf`** (wherever it is or will be in the repository, and any copy of it) is
  **proprietary**. It is **not** licensed under the WTFPL or under any other licence, and
  having access to this repository gives **no rights to it whatsoever**: not to use, copy,
  distribute, modify, publish or display it, in whole or in part. All rights are reserved.
  It must not be distributed or used under any circumstances.

The crates the workspace depends on (`Cargo.lock`) keep their own licences, as do the two
things the APK carries that are not this workspace's:

* **TensorFlow Lite**: Google's LiteRT 1.4.2 libraries, as published on Google's Maven
  repository. TensorFlow is Apache-2.0; `scripts/build-tflite.sh` copies TensorFlow's
  `LICENSE` next to the headers it installs.
* **The model**: LibreYOLO9t, YOLOv9-T as LibreYOLO republishes it (`LibreYOLO9t.onnx` from
  huggingface.co/LibreYOLO/LibreYOLO9t, the revision and SHA-256 pinned in
  `scripts/build-apk.sh`), converted to TensorFlow Lite. The weights are MIT-licensed
  (Copyright (c) 2024 Kin-Yiu Wong and Hao-Tang Tsui, from MultimediaTechLab/YOLO); the
  library LibreYOLO is MIT as well.
