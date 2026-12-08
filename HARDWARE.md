# Robocar hardware (UCSD robocar, team 1)

The car's computer is an Android phone mounted on the car, running the robocar app. It
replaced the Raspberry Pi 5, the OAK-D Lite camera, the GNSS receiver and the LD06 lidar
(dropped). The VESC and the Xbox controller stay.

```
 phone (the robocar app)
   back camera ──── looks ahead
   GNSS, gyroscope, gravity sensor, compass, barometer, light sensor
   flashlight ──── headlight at night
   speaker ─────── music and voice
   Wi-Fi ───────── the website, port 8000
   Bluetooth ───── Xbox controller
   USB-C ── OTG adapter ── USB cable ── VESC ── motor, steering servo
```

## 1. Compute, camera, GNSS, sensors: the phone

- Android 9 (API 28) or newer, 64-bit ARM (arm64-v8a). The app targets API 35.
- **Back camera**: the app uses the first back-facing camera Android lists, at about 640x480
  and 15 fps (`[camera]` in `robocar.toml`). It finds the field of view from the camera's
  own characteristics.
- **GNSS**: the phone's receiver (Android's "gps" provider), about one fix a second, good to
  about 3-5 m in the open. Location must be on in Android's settings, and the app needs the
  precise location permission.
- **Gravity sensor (or accelerometer) and gyroscope**: the camera's tilt, which way up the
  picture is, and the car's turn rate for the navigator. Without a gyroscope the turn rate
  comes from the steering angle, as on the Pi. The accelerometer also finds wheel slip
  and whether the car stands still.
- **Magnetometer (compass), barometer, light sensor**, where the phone has them: the
  heading before the car moves, the slope (earlier braking downhill), and a check on the
  camera's own measure of the light. The screen says which are missing (`sensors: ...;
  no barometer`); the car drives without them (README, Known limits).
- **Flashlight**: the headlight at night (`torch` under `[camera]`).
- **Model accelerator**: the detector runs on the phone's NPU or TPU through NNAPI where the
  phone has one, else on its GPU, else on the CPU (`accelerator` under `[detector]`). Which
  one is used, and how fast, is on the phone's screen.
- **Speaker**: music and voice. Android routes sound itself; a Bluetooth speaker works too.
- **Screen**: the camera picture, the status, and the emergency stop bar. The app keeps the
  screen on while it is open, and **going to the background engages the emergency stop**.

### Mounting

- The back camera looks forward along the car; the screen faces backwards, where people
  behind the car can see it.
- Portrait or landscape, either way up: the picture is turned upright in 90° steps from the
  gravity sensor. Mount the phone **level sideways** (no lean to one side): that is not
  corrected.
- Rigid: distances come from where objects meet the ground, using the camera's height and
  tilt. A phone that wobbles in its mount makes them jump.
- Measure, from the rear axle and the floor: `camera_x` (lens ahead of the rear axle) and
  `camera_height` (lens above the floor), under `[detector]`. If the camera points left or
  right of straight ahead, set `camera_yaw_deg` (+ = left).
- Leave the USB-C port free for the OTG adapter.

## 2. Motor controller: VESC

- STMicroelectronics ChibiOS virtual COM port, USB ID `0483:5740` (USB CDC-ACM).
- On the phone's USB-C port through a **USB OTG adapter** (USB-C plug to USB-A socket, or a
  USB-C to the VESC's connector cable that supports OTG). The phone is the USB host.
- The app finds it by its USB ID. The first time it is plugged in, Android asks whether
  *Robocar* may use it; if that was answered no, unplug and plug in again to be asked again.
  The phone's screen shows `VESC <volts> V, firmware ...` once it answers.
- Drives the motor and the steering servo. In VESC Tool: *Enable Servo Output* must be on
  (off by default in firmware 6), and note the app timeout and brake current (defaults
  1000 ms and 0 A: the motor is released, not braked, 1 s after the last command).

## 3. Teleop: Xbox Wireless Controller (Bluetooth)

- MAC `F4:6A:D7:C8:EE:AF`. Pair it with the phone in Android's Bluetooth settings (hold the
  pairing button on the controller until the Xbox button flashes fast).
- Any controller Android treats as a gamepad works. LB (hold) drives, left stick up/down
  is the throttle, right stick left/right the steering, RB is turbo, B the emergency stop.
- A controller that goes out of range keeps its last state until Android drops the
  Bluetooth link: test how long that takes (README, First drive).

## Power

- **The phone runs on its own battery while it is the USB host.** It powers the USB side of
  the VESC link instead of charging. Charge it fully before driving, and watch its battery
  level: the camera, the model and the screen together drain it quickly. If the phone shuts
  down or its screen turns off, the car stops (emergency stop, then the VESC's own timeout).
- To charge while driving, a powered USB OTG hub or an OTG Y-cable that feeds power to the
  phone can be used; not every phone charges while it is a USB host, so try it on the bench.
- The VESC and the motor run from the car's own battery, as before.

## Network

- The website is served by the app on port 8000 of every network the phone is on: its Wi-Fi,
  or its own hotspot (another phone or a laptop then joins the car phone's hotspot). The
  addresses are on the phone's screen.
- It has no password. Use a network only the team is on.
