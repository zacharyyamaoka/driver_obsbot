# One API, two backends

Moved here from the README (Zach, 2026-12-11: "really slim it down... most of the stuff should be in the documentation").

The layers, outside in. The driver above the firmware twin never sees a model; the model never sees the twin's
firmware. Zach (2026-12-10): "just like there is the contract between the outside world and the model there is a
contract between the driver and the physics model. That allows us to just switch in and out the model and the driver
doesn't care".

```mermaid
flowchart TB
  user([your code / like_keras / RobotDx]) --> outer{{"OUTSIDE contract: robot_models CAMERA_RGB<br/>ObsbotPart: read() Image, configure(CameraSettings)"}}
  outer --> driver["driver: ObsbotPtzCamera API<br/>(PTZ, conf_*, image controls; V4l2ControlPlane)"]
  driver -- real --> device[(OBSBOT Tiny 4K<br/>uvcvideo ioctl, /dev/videoN)]
  driver -- twin --> firmware["firmware twin: a copy of the device's software<br/>pure step over the control table; gimbal slew + position loop;<br/>digital zoom; auto exposure; float -> BGR read-out"]
  firmware --> joint{{"INNER contract: JOINT_MODEL (x2: pan, tilt)<br/>command JointCommand effort -> read JointState"}}
  firmware --> optics{{"INNER contract: CAMERA_MODEL<br/>command CameraCommand(exposure, pose) -> read RgbdFrame;<br/>configure CameraInfo (the zoomed optics)"}}
  joint --> jointmodel["physics model: RigidJointModel (default),<br/>a servo rung, a MujocoJointModel"]
  optics --> cameramodel["physics model: PinholeCameraModel + Scene<br/>(IdealScene default, MujocoScene)"]
```

| | real `ObsbotPtzCamera` | firmware twin `FirmwareTwin` |
|---|---|---|
| device | `/dev/videoN`, found by USB vendor | `twin:<name>`, one simulated device per name |
| control plane | `V4l2ControlPlane` (ioctl) | `TwinControlPlane`: the **same class** with only `_ioctl`/`open`/`close` replaced; each ioctl is decoded into a frozen command and answered by the pure `firmware_twin.step` from `controls.TINY_4K` |
| PTZ, image controls, `conf_*`, `apply_controls`, `from_config` | camera.py | the same functions, borrowed (decision 0002) |
| frames | OpenCV, MJPG/YUYV | through `CAMERA_MODEL`: the firmware commands its exposure and the gimbal's pose, the part renders the plugged `Scene` through the plugged `PinholeCameraModel` (the digital zoom configured in as optics), and the firmware quantises the float frame to BGR bytes; the gimbal's axes are `JOINT_MODEL` parts over robot_models `JointModel`s, ticked every 1 ms by the firmware's slewing (120 deg/s) position loop and read back as `JointState`s |

`conf_set(name, value)` takes raw V4L2 units (`v4l2-ctl` units: pan/tilt in device arc-seconds, sign as the
device has it) and returns what the device holds afterwards. On both backends:

| you write | the camera |
|---|---|
| an integer outside its range | clamps it (`brightness` 140 -> 100) |
| an integer between steps | rounds to the nearest step from the minimum, half up (`pan_absolute` 1800 -> 3600) |
| a menu index it does not list | refuses: `V4l2ControlError`, `EINVAL` (`auto_exposure` 0 or 2) |
| a control whose automatic master is on | refuses: `ControlUnavailableError`, `EACCES` (`white_balance_temperature_k` under `white_balance_automatic=1`; `exposure_time_absolute` unless `auto_exposure=1`; `focus_absolute` under autofocus) |
| an unknown name | `KeyError` naming the known ones |

Values persist on the device across objects and opens (the firmware keeps them through unplug). `ObsbotConfig.controls`
are written on every `open()`, automatic masters first; a refused value fails the open and leaves it closed.

## The twin's control table: what is verified

`controls.TINY_4K` cites a source per row. **Verified** (every number read from the real camera, on disk in
`docs/log/Log.md`): `brightness`, `contrast`, `saturation`, `gain`, `pan_absolute`, `tilt_absolute`, `zoom_absolute`.

**Unverified against hardware** (`controls.UNVERIFIED`; each row's `gap` says what is missing): `hue`,
`white_balance_automatic`, `power_line_frequency`, `white_balance_temperature_k`, `sharpness`,
`backlight_compensation`, `auto_exposure`, `exposure_time_absolute`, `focus_absolute`,
`focus_automatic_continuous`. Their ranges, defaults and menus come from bam_ws's RobotDx test fixture and
`ImageControls.neutral()`; their steps are assumed 1; `focus_absolute` follows the kernel's inactive-under-autofocus
rule where that fixture showed it active. One run settles all of them: the real half of the conformance suite
(`test_control_table_matches_the_device`) prints every row that differs.

## The twin's frame time

**Without `GimbalJoints` (robot_models 0.9.0 @ 241e248, 2026-12-10).** The old tree (8e96c8d) and the new one, run on
the same robot_models 0.9.0 environment, alternated twice, `twin` rows, median of 15, CPU ms, load ~25:

| size | pose | old, round 1 / 2 | new, round 1 / 2 |
|---|---|---|---|
| 640x360 | home | 2.86 / 4.12 | 4.41 / 4.58 |
| 640x360 | panned | 2.96 / 3.79 | 3.55 / 4.04 |
| 1280x720 | home | 13.10 / 13.96 | 17.62 / 14.87 |
| 1280x720 | panned | 16.27 / 15.34 | 17.37 / 16.08 |
| 1920x1080 | home | 34.33 / 37.62 | 35.76 / 39.85 |
| 1920x1080 | panned | 39.19 / 42.73 | 44.67 / 46.85 |

The default path is unchanged (both axes on the `JOINT_MODEL` parts' fast path; the optics' command is now two ports
instead of a `CameraCommand`), so the spread is the machine's: a 64x36 frame, old / new alternated three times, read
476 / 549, 522 / 574, 558 / 521 us. A stepped gimbal (`SteppedRigidJoint` per axis) costs ~15 us CPU a 1 ms tick for
both axes against ~5 us on the default parts.

**Through the inner seams (robot_models 0.8.0 @ 3f119ae, 2026-12-10).** One `FirmwareTwin.read()` (`twin`: the gimbal
loop through `JOINT_MODEL`, the frame through `CAMERA_MODEL`) against the pre-seam frame (`direct`: the lens's
`render` called directly, float64 quantised, as 367fba1 did), read in turn in one process so load falls on both alike;
median of 31, CPU ms / wall ms, device-free sandbox, load average 50.5 -> 49.2:

| size | pose | twin (through the seams) | direct (pre-seam) |
|---|---|---|---|
| 640x360 | home | 3.49 / 3.49 | 3.48 / 3.48 |
| 640x360 | panned | 3.78 / 3.78 | 3.51 / 3.52 |
| 1280x720 | home | 15.59 / 15.59 | 14.57 / 14.58 |
| 1280x720 | panned | 17.21 / 17.22 | 16.20 / 16.20 |
| 1920x1080 | home | 42.97 / 43.13 | 38.69 / 38.84 |
| 1920x1080 | panned | 47.52 / 47.52 | 46.54 / 46.54 |

The seam costs 0-11 % of a frame: the part's float32 copy of colour and depth, less the read-out that now quantises in
float32 and flips the bytes after (`firmware_twin.bgr_bytes`). The same tool on the pre-seam tree (367fba1, robot_models
0.7.1) at load 28.6 gave 6.0 / 7.1, 19.8 / 20.9 and 39.8 / 44.8 ms CPU. The gimbal's loop is ~3.7 us CPU a 1 ms tick
for both axes while moving (a 30 fps frame: ~33 ticks, ~0.12 ms); a settled gimbal stops ticking at its fixed point,
so a one-hour idle gap with a 31.6 deg move in it costs 1.2 ms on the next frame.

Earlier, before the seams: one `FirmwareTwin.read()`, median of 15, CPU ms (`time.thread_time`) / wall ms, measured 2026-12-10 with
`tools/bench_twin_frame.py` in the device-free sandbox, CPU only, the two versions run back to back at load average
~52 (the machine shared with ~50 agent processes). Panned = pan 30 deg, tilt 15 deg.

| size | pose | robot_models 0.7.0 (85069a7) | robot_models 0.7.1 (a9261c6) |
|---|---|---|---|
| 640x360 | home | 10.2 / 10.2 | 7.1 / 7.1 |
| 640x360 | panned | 21.9 / 21.9 | 8.3 / 8.3 |
| 1280x720 | home | 27.0 / 27.0 | 23.1 / 23.2 |
| 1280x720 | panned | 73.8 / 74.0 | 25.8 / 25.9 |
| 1920x1080 | home | 52.3 / 52.3 | 54.0 / 54.3 |
| 1920x1080 | panned | 148.5 / 148.5 | 59.8 / 60.8 |

A second back-to-back pair at load ~48 gave 0.7.1 within 1-4 ms of these (0.7.0 panned 1080p: 193 ms). What is left at
full HD is the home frame's own cost: robot_models' render ~28 ms CPU and this twin turning the float picture into BGR
bytes ~19 ms (`firmware_twin.render_pixels`; split measured the same day, 15 frames each).

```bash
env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- uv run --project /home/bam/driver_obsbot python /home/bam/driver_obsbot/tools/bench_twin_frame.py
```
