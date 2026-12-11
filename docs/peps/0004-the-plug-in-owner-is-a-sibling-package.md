---
type: decision
id: "0004"
title: "The plug-in owner is a sibling package, read-only and idle, publishing no frame"
package: driver_obsbot
status: accepted
date: 2026-12-11
decided_by: Zach (one owner per device, RobotDx reaches parts only through like_keras, plug-in owners read only); agent (driver_obsbot owner lane) the idle-camera shape
supersedes:
superseded_by:
related: ["[[Decisions/robot_drivers/0006-the-component-launcher-is-robot-drivers-registry-driving|robot_drivers 0006]]", "[[Decisions/driver_moteus/0005-the-fdcanusb-owner-deployment-lives-in-driver-moteus|driver_moteus 0005]]", "[[Decisions/io-monitor/0012-robotdx-reaches-a-part-only-through-its-like|io-monitor 0012]]"]
tags: [decision]
---

# 0004 · The plug-in owner is a sibling package, read-only and idle, publishing no frame

## Context
Zach's goal (daily note 2026-12-11): plug in a moteus fdcanusb, a RealSense or an OBSBOT and see it CONNECTED in
RobotDx, all through like_keras. robot_drivers PEP 0006 (accepted that day) runs one owner process per plugged device;
the driver provides one builder `(device) -> lk.Deployment`, and "a plug-in owner reads only; never commands on
launch". driver_moteus 0005 put its owner in a sibling package (`driver_moteus_owner`), because the driver never
imports like_keras. A camera adds two questions a CAN adapter does not have: what does an owner that must not stream
publish as `current_state`, and how does RobotDx see it as alive.

## Options
- **Stream on launch, frames on `current_state`.** The stock CameraComponent as is. Lost: PEP 0006's default (never
  command or stream on launch), and the OBSBOT's stream is often held by another process (the dora node, the viewer),
  so the owner would fail or steal it. Also: like_keras' wire v0 (CONTRACT §7.1) carries every array as flat float64,
  so no bgr8 Image decodes on the far side today (found 2026-12-11, `codec.decode(codec.lkf(image), Image)` raises).
- **Read returns None.** Lost: the diagnostics heartbeat sees no reading, so the component sits at
  `unknown / NoMembers`, `initialization`: a connected camera looks dead.
- **Publish an Image with no pixels.** Lost: it tells a subscriber there is a picture, and it does not cross the wire
  either (the empty array arrives as float64).
- **Control plane only; the no-pixel idle reading feeds the heartbeat, the state port stays silent (chosen).**

## Decision
`driver_obsbot.layout(device) -> Layout` (`src/driver_obsbot/layout.py`) names the device by PEP 0006's name
(`usb:3564:fef4@1-3`: the Tiny 4K reports no USB serial, so it keeps its port; `usb:<vid>:<pid>:<serial>` when a
camera has one) and returns one row, `kind="camera"`, read by `camera_part` = `ObsbotPart(read_only=True)`: it opens
the V4L2 control plane alone (`open_controls`: no STREAMON, no image controls written), reads the gimbal's pose as an
Image of no pixels (`msgs.idle_image`), refuses configure and every utility but `check_comms`. `driver_obsbot_owner`
(`src/driver_obsbot_owner/`, same wheel) builds one System with `self` = `IdleCameraComponent` (a CameraComponent that
drops the idle reading from `current_state`) judged by `idle_diagnostics(hz)` (a heartbeat at the owner's rate, no frame
tasks), exposing `self__current_state` / `self__current_config` / `self__diagnostics`. `camera_deployment(device)` is
the launcher's builder; `python -m driver_obsbot_owner <device>` serves it, links
`$XDG_RUNTIME_DIR/like_keras/<device key>.sock`, refuses a second owner (exit 2) and stops on SIGINT / SIGTERM / SIGHUP.

## Consequences
- RobotDx's generic attach path (io-monitor `plugins/component_subscriber.py`, unchanged) reads the row as `ok`,
  `operational` (tests/test_owner.py). It also rates the silent `current_state` an error (`NoPortValue`) and so shows no
  settings reading: an idle sensor's state port is io-monitor's call, raised with that session, not patched here.
- Frames through an owner wait on like_keras carrying an Image's dtype and shape on the wire; then a streaming owner is
  `ObsbotPart(read_only=False)` in the stock CameraComponent, by deliberate launch, never on plug-in.
- The OBSBOT on the rig sits on the arm mini PC behind obsbot-net (LAN): this owner is the USB path only; the LAN
  gateway's `eth::47911` match has no owner yet.
