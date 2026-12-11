---
type: decision
id: "0004"
title: "A plugged OBSBOT is a read-only, idle part built from its device address; no owner package"
package: driver_obsbot
status: accepted
date: 2026-12-11
decided_by: Zach ("why would we need a separate owner for these different things? That feels a bit verbose"; plug-in owners read only); agent (driver_obsbot lane) the idle-camera shape
supersedes:
superseded_by:
related: ["[[Decisions/robot_drivers/0006-the-component-launcher-is-robot-drivers-registry-driving|robot_drivers 0006]]", "[[Decisions/driver_moteus/0005-the-fdcanusb-owner-deployment-lives-in-driver-moteus|driver_moteus 0005]]", "[[Decisions/io-monitor/0012-robotdx-reaches-a-part-only-through-its-like|io-monitor 0012]]"]
tags: [decision]
---

# 0004 · A plugged OBSBOT is a read-only, idle part built from its device address; no owner package

## Context
Zach's goal (daily note 2026-12-11): plug in a moteus fdcanusb, a RealSense or an OBSBOT and see it CONNECTED in
RobotDx, all through like_keras. robot_drivers PEP 0006 runs one owner process per plugged device. A first pass here
mirrored driver_moteus 0005 with a `driver_obsbot_owner` package (builder, serve CLI, socket link; commit `d02950d`).
Zach, 2026-12-11 (relayed by the launcher session): "why would we need a separate owner for these different things?
That feels a bit verbose". The launcher now builds one generic deployment, `robot_drivers.component(part)`, for any
`[[driver.match]]` that declares `part = "<module>:<callable>"`, `callable(device: DeviceAddress) -> part`.

## Options
- **An owner package per driver (driver_moteus 0005's shape).** Lost: naming, serving, signals and stop are the same
  for every driver; the launcher's runner owns them once.
- **A streaming part.** Lost: PEP 0006's default (a plug-in owner never streams or commands on launch), and the
  OBSBOT's stream is often held by the dora node or the viewer.
- **An idle part whose read returns None.** Lost: the component's heartbeat sees no reading, so a connected camera
  reads `unknown / NoReading`, `initialization`.
- **An idle part whose read is an Image with no pixels (chosen).** The RealSense driver does the same
  (`header.meta["stream"] = "idle"`), so every idle camera reads alike.

## Decision
`driver_obsbot:from_device` (`src/driver_obsbot/layout.py`, = `ObsbotPart.from_device`) takes a robot_msgs
DeviceAddress (or the PEP 0006 name, a USB port, `/dev/videoN`, a serial, `"twin"`), finds the camera with
`layout()` (sysfs + VIDIOC_QUERYCAP, bounded) and returns `ObsbotPart(read_only=True)`, which opens nothing until first
used, then opens the V4L2 control plane only: no STREAMON, no image control written, no gimbal motion. Each read is
the pose the gimbal holds as a 0 x 0 bgr8 Image (`msgs.idle_image`, `meta["stream"] = "idle"`); configure and every
utility but `check_comms` are refused. The device name is `usb:3564:fef4@<port>` (the Tiny 4K reports no USB serial).
The `part =` line goes on the Tiny 4K and PIXY matches once robot-drivers check knows the field (the launcher lane).

## Consequences
- In the stock CameraComponent the part publishes current_state, current_config and diagnostics
  (tests/test_layout.py). The stock CameraDiagnostics rates an idle camera `warn` (frame_rate far below 30 fps): an
  idle plug-in part wants a heartbeat-only spec (`dx=Diagnostics()`, as the RealSense owner uses), which is the
  launcher's call when it builds the component.
- RobotDx reads it only once like_keras carries an Image's dtype and shape on the wire: on like_keras 7f7c62a / 21eb8a8
  every array crosses as flat float64 and the Image fails to decode (like_keras A76, in flight, fixes it; the test
  xfails with that reason until then).
- Frames through a plug-in owner: never on launch; a deliberate launch builds `ObsbotPart(read_only=False)`.
- The rig's OBSBOT sits on the arm mini PC behind obsbot-net: this is the USB path only; `eth::47911` has no part yet.
