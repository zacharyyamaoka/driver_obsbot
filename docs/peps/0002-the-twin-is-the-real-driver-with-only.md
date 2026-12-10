---
type: decision
id: "0002"
title: "The twin is the real driver with only its ioctl seam replaced by an emulated uvcvideo device"
package: driver_obsbot
status: accepted
date: 2026-12-10
decided_by: agent (driver_obsbot lane, 2026-12-10); Zach set the goal
supersedes:
superseded_by:
related: ["[[Decisions/robotparts/0008-part-model-driver|robotparts 0008]]"]
tags: [decision]
---

# 0002 · The twin is the real driver with only its ioctl seam replaced by an emulated uvcvideo device

## Context
Zach, 2026-12-10 (the dispatch for this package): every driver has "the real thing and a simulated version that
behaves the same, including setting config and having it accept/reject/update internally as the device does".
The bam_ws twin (`twin.py` @ 0ef98e963) re-implemented PTZ itself: its own clamp, Python `round` for the steps
(banker's rounding, where the kernel rounds half up), no pan sign, no image controls, no mount, and no way to set
any other control.

## Options
- **Keep a parallel twin class and add a conf table to it.** Two implementations of clamping, sign, mount and
  config; each fix must be made twice, and the conformance suite is the only thing keeping them together.
- **A fake `V4l2ControlPlane` with its own `set` / `describe`.** Smaller, but it re-implements the driver's own
  rules (the pre-clamp, the writable check, the error messages, the menu walk).
- **Replace only the kernel seam (chosen).** `V4l2ControlPlane` gets one `_ioctl` method; `TwinControlPlane`
  overrides it plus `open`/`close` and answers `VIDIOC_QUERYCTRL` / `G_CTRL` / `S_CTRL` / `QUERYMENU` with the
  packed structs uvcvideo returns, from the table in `controls.py`. The twin camera borrows `ObsbotPtzCamera`'s
  PTZ, image-control and conf methods by descriptor.

## Decision
`src/driver_obsbot/controls.py` (`TwinControlPlane`, `kernel_write_value`, `TINY_4K`) emulates uvcvideo +
the Tiny 4K; `src/driver_obsbot/twin.py` (`ObsbotPtzCameraTwin`) uses the real driver's own code above the ioctl.

## Consequences
- The two backends can differ only in what the device answers, which is the table: the real half of
  `tests/test_conformance.py` (`DRIVER_OBSBOT_REAL=1`) checks the table row by row against the camera.
- Small visible changes from the bam_ws twin: steps round half up as the kernel does (tilt 1 deg -> 2 deg, was 0),
  the twin's constructor defaults now equal the real ones (`image_controls` neutral, `warmup_frames` 10), and a
  stream refused because another object holds it closes that object's control plane, as the real `open()` does.
- The twin is now Linux-only at import (it imports `v4l2.py`, which imports `fcntl`); the stdlib-only network half
  (`driver_obsbot.net`) is unaffected.
- `ObsbotPtzCameraTwin` borrowing methods by descriptor ties it to `ObsbotPtzCamera`'s private helpers
  (`_require_controls`, `_device_ptz`, `_device_limits`, `_as_device_controls`); a rename there must rename here.
