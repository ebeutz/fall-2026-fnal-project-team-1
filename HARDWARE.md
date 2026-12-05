# Robocar hardware (UCSD robocar, team 1)

Hardware detected on this machine as of 2026-12-03, for designing a ROS 2 system.
Port numbers like `ttyUSBn` change when devices are replugged: always open serial
devices by their `/dev/serial/by-id/` path.

## 1. Compute: Raspberry Pi 5 Model B Rev 1.0

- Linux 6.18 (rpt-rpi-2712), aarch64. GPU: V3D 7.1 (Vulkan via Mesa v3dv).
- ROS 2 Jazzy runs in a rootful podman container, `robocar_team1`
  (`sudo podman exec ...`; after a reboot run `sudo podman start robocar_team1`).
  `ROS_DOMAIN_ID=1`. Workspace: `/home/projects/ros2_ws/src/ucsd_robocar_hub2/`.
- The container is privileged, but its `/dev` is a snapshot taken when the container
  starts. A device plugged in later must be `mknod`'ed inside the container, or the
  container must be restarted.

## 2. Camera: Luxonis OAK-D Lite (RGB + stereo depth, Intel Movidius MyriadX VPU)

- USB ID `03e7:2485`, plugged straight into a Pi USB 2 port. Opened through depthai,
  not `/dev/video*`. The Pi has no CSI camera; `/dev/video19`-`35` are the Pi's
  built-in codec and image-processing devices, not cameras.
- Only one process can open the camera at a time.
- Can run neural-network blobs on the device (YOLOv8n ran at about 12.5 fps).
- Power caution: heavier on-device models made the device crash (`X_LINK_ERROR`), and
  the Pi logged USB over-current at the same time. A powered hub or Y-cable may be needed.

## 3. Motor controller: VESC

- STMicroelectronics ChibiOS virtual COM port, USB ID `0483:5740`.
- `/dev/ttyACM0`
  (by-id: `/dev/serial/by-id/usb-STMicroelectronics_ChibiOS_RT_Virtual_COM_Port_304-if00`).
- Drives the motor and steering servo for the car.

## 4. Lidar: LD06 (2D, 360°)

- **One plane only:** the LD06 measures distances in a single horizontal plane at its mounting
  height. It does not see obstacles entirely below or above that plane (curbs, low cones,
  steps down, overhangs). The software also uses the OAK-D Lite stereo depth for those
  (`scan/depth`, see README, Autonomy). Mount the lidar low and level.
- Connected through a Silicon Labs CP2102 USB-to-UART adapter, USB ID `10c4:ea60`,
  on the Genesys USB hub.
- by-id: `/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0`
  (currently `/dev/ttyUSB0`; it has also come up as `ttyUSB3`).
- Driver output verified: `/scan` at 10 Hz, frame `laser`.
  Helper script: `/home/pi/robocar_tools/lidar/show_lidar.sh`.
- `ld06.yaml` sets `serial_port: /dev/ttyUSB1`. That is wrong: `ttyUSB1` is the GNSS receiver.
- Don't run `stty` on this port unless `-echo` has already taken effect: echo sends
  the lidar data back out and can hang the port. Let the driver open it.

## 5. GPS: GNSS receiver behind a Silicon Labs CP2105 dual UART (not used)

**Not used by the software.** The receiver never got a fix where the car drives, so the
owner replaced GPS route following with following the track's yellow centre line (see
OBJECTIVES.md). It can stay plugged in: nothing opens its ports, and no udev rule or device
role names it any more. The notes below are kept for the hardware record.

- USB ID `10c4:ea70`, serial number `0129F02A`, on the Genesys USB hub. 460800 baud.
- Port 0: `/dev/serial/by-id/usb-Silicon_Labs_CP2105_Dual_USB_to_UART_Bridge_Controller_0129F02A-if00-port0`
  (currently `ttyUSB1`). Sends NMEA plus RTCM3 message 999 (Quectel proprietary).
- Port 1: `/dev/serial/by-id/usb-Silicon_Labs_CP2105_Dual_USB_to_UART_Bridge_Controller_0129F02A-if01-port0`
  (currently `ttyUSB2`). Sends NMEA only (GNRMC, GNGGA, GNGSA, GPGSV).
- Module is probably a Quectel GNSS board (likely an LG69T), but the model is not confirmed.
- Tested indoors on 2026-12-03: no fix and 0 satellites, so the antenna needs a view
  of the sky.

## 7. Teleop: Xbox Wireless Controller (Bluetooth)

- MAC `F4:6A:D7:C8:EE:AF`. Paired with the Pi; it was not connected on 2026-12-03.
- When connected, it should appear as `/dev/input/js*` / `/dev/input/event*`, for use
  with `joy` / `teleop_twist_joy`. Because the container's `/dev` is a snapshot, connect
  the controller before starting the container, or mknod the device inside it.

## USB topology

- Pi USB 2 port: OAK-D Lite (directly).
- Pi USB port through the Genesys Logic hubs (`05e3:0610` USB 2 / `05e3:0626` USB 3):
  CP2102 (lidar) and CP2105 (GNSS receiver, not used).
- Separate root bus: VESC (`ttyACM0`).
