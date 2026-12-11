# driver-obsbot

<!-- WHY this README is light (Zach, 2026-12-10): it is the repo's map of content — what it is, how to start, where
everything else lives. Its links go to the published docs pages, so they work on GitHub and on the docs home
alike. The depth lives in docs/ (single source of truth); the docs home includes the marked sections
below verbatim (pymdownx.snippets), so they are written once. Headings are the package standard: keep them. -->

<!-- --8<-- [start:overview] -->
**OBSBOT PTZ webcam driver: V4L2 controls and frames in, the same API on the real camera and its twin**

The OBSBOT Tiny 4K's real driver and its **firmware twin** behind one API: a generic conf_get/conf_set over the V4L2 controls that the twin accepts, rejects, clamps and quantises as the camera's firmware does (a pure `step` over frozen data; the physics under it is robot_models' models, reached only through robot_models' inner contracts: each gimbal axis's `JointModel` behind `JOINT_MODEL`, the `PinholeCameraModel` and its `Scene` behind `CAMERA_MODEL`), robot_models' CAMERA_RGB part outside (`ObsbotPart`), robot_msgs messages in and out, transport-agnostic discovery, its own RobotDx plugin, and the dora-rs wrapper (service, protocol obsbot-net/1, gateway, CLI, status) around it.

📖 **[Docs](https://zacharyyamaoka.github.io/driver_obsbot/)** · [Gallery](https://zacharyyamaoka.github.io/driver_obsbot/gallery/) · [Contract](https://zacharyyamaoka.github.io/driver_obsbot/explanation/contract/) · [Decisions](https://zacharyyamaoka.github.io/driver_obsbot/peps/)
<!-- --8<-- [end:overview] -->

## Install

<!-- --8<-- [start:install] -->
Not on GitHub yet; from this checkout (the extras: `hardware` = frames via OpenCV, `dora` = the network node). The
runtime dependencies are robot_msgs and robot_models (pinned git revisions in `pyproject.toml`; robot_models brings the
firmware twin's physics and the part outside, numpy + robot_msgs only):

```bash
uv pip install -e "/home/bam/driver_obsbot[hardware]"
```

The control plane (pan/tilt/zoom and every V4L2 control) needs nothing but the standard library: the camera's
"vendor SDK" is the kernel's uvcvideo driver, reached with `fcntl.ioctl`. robot_msgs and robot_models are imported only
where their types are used (`devices`, `msgs`, `firmware_twin`, `part`), so `import driver_obsbot` and the `obsbot-net`
CLI stay light.
<!-- --8<-- [end:install] -->

## Quick start

<!-- --8<-- [start:quickstart] -->
```python
from driver_obsbot import ObsbotConfig, make_camera

camera = make_camera(ObsbotConfig(mount=None), backend="firmware_twin")  # "real" for the camera
camera.open_controls()                                                   # control plane only, no stream

print(camera.move_to(pan_deg=33.4, tilt_deg=-11, zoom=250))              # clamped and stepped like the gimbal
print(camera.conf_set("brightness", 140))                                # clamped to the device's 0..100
try:
    camera.conf_set("white_balance_temperature_k", 4300)                 # inactive under auto white balance
except Exception as refused:
    print(type(refused).__name__)
camera.conf_set("white_balance_automatic", 0)
print(camera.conf_set("white_balance_temperature_k", 4300))
try:
    camera.conf_set("auto_exposure", 2)                                  # not in the device's menu
except Exception as refused:
    print(type(refused).__name__, refused.errno)
camera.close()
```

Its output (firmware twin, 2026-12-10):

```text
PtzState(pan_deg=33.0, tilt_deg=-10.0, zoom=100)
100
ControlUnavailableError
4300
V4l2ControlError 22
```
<!-- --8<-- [end:quickstart] -->

## Scope

<!-- --8<-- [start:scope] -->
**In scope:**

- The OBSBOT Tiny 4K (USB `3564:fef4`; the EMEET PIXY rides along through `models.py`): frames, pan/tilt/zoom in
  degrees, every V4L2 control by name (`conf_get` / `conf_set`), on the **real** camera (`ObsbotPtzCamera`) and its
  **firmware twin** (`FirmwareTwin`, earlier `ObsbotPtzCameraTwin`) with the same constructor, methods and errors.
- The contract as data: robot_msgs `CameraSettings` / `Image` (robot_models' `camera/rgb`) <-> V4L2 controls /
  `CameraFrame` (`msgs.py`); the firmware twin's frozen state, commands and replies (`firmware_twin.py`).
- robot_models' `CAMERA_RGB` outside over either backend (`part.ObsbotPart`) and this driver's `DriverSpec`
  (`spec.py`) for robot_models' shared driver rulers.
- `MATCHES` / `discover()` over robot_msgs `DeviceAddress`: USB and the obsbot-net gateway's Ethernet door.
- Its RobotDx plugin (`python -m driver_obsbot.diagnostics`), with "Open console (qv4l2)" as a Utility.
- `ObsbotConfig`, the driver's own config type (robotparts PEP 0008 §4); `make_camera(config, backend=...)`.
- The dora-rs wrapper (robotparts `docs/drivers.md`): `CameraService` (no dora) + the thin node, protocol
  `obsbot-net/1`, gateway, `obsbot-net` CLI with `status --json`, supervisor, RobotDx check.

**Out of scope, and where to look instead:**

- The viewer and its gimbal pad, `obsbot-agent`, the microphone and `obsbot-glow`: they stay in bam_ws
  `src/core/mdp/agent/sensors/obsbot_ptz_camera` (consumers of the driver, not the driver; [provenance](https://github.com/zacharyyamaoka/driver_obsbot/blob/main/docs/provenance.md)).
- The physics under the twin: robot_models' (Zach, 2026-12-10: "a twin copies software, a model approximates
  physics"; robot_models PEP 0008). The twin takes `model=` (a `PinholeCameraModel`, default the measured lens) and
  `scene=` (a `Scene`: `IdealScene` by default, a test card fixed in the world that the picture pans and tilts across
  since robot_models 0.7.0; `MujocoScene` for a modelled world), and pushes its position loop's torque into a
  `JointModel` per gimbal axis (`RigidJointModel` by default).
- The OBSBOT's AI auto-framing, gestures and tracking: UVC extension units of the vendor SDK, not V4L2.
- The part's specs and models: robotparts (`parts/…/part.py` builds an `ObsbotConfig`; this package never imports robotparts).
<!-- --8<-- [end:scope] -->

## Success ladder

Each rung's oracle is never this package's own code. Zach (2026-12-10): "Vendors Driver - Passes vendor only checks";
"So we build this first as robotdx builds ontop of that".

| Rung | What passes | Oracle | Where | Status (2026-12-10) |
|---|---|---|---|---|
| **D0** vendor only | the camera answers the vendor stack with no line of this package: list, read, write + restore a control, one frame | `v4l2-ctl`, OpenCV's V4L2 backend | [`examples/00_vendor_only.py`](examples/00_vendor_only.py) | written, not run on hardware |
| **D1** our driver | robot_msgs <-> vendor types and back (`CameraSettings` <-> controls, `Image` <-> `CameraFrame`; robot_models `camera/rgb`), and the real driver reads exactly what the vendor tool reads, every control | robot_msgs' unit rules; `v4l2-ctl --list-ctrls`, rows matched by V4L2 id | `msgs.py`, `vendor_tool.py`; `tests/test_msgs.py`, `tests/test_vendor_parity.py::test_real_driver_reads_match_v4l2_ctl` | types: green; real parity: written, gated on `DRIVER_OBSBOT_REAL=1`, not run |
| **D2** firmware twin | a recorded real session replays on the firmware twin with every accept / reject / clamp identical (physics not compared); robot_models' CAMERA_RGB conformance passes on the twin's part | the recording; robot_models' shared driver rulers (`DriverRulers`) | `replay.py`, `spec.py`, `tools/record_session.py`, `tests/test_driver_rulers.py`, `tests/test_replay.py` | green on what is recorded: the one real recording (8 requested gimbal moves, 2026-11-15, `docs/evidence/`) replays identically, accept-as-is only; the rulers' conformance (15 checks, 2 n/a), doctored-recording and ignoring-firmware mutants all pass; **no conf session recorded yet** (clamps, holes, inactive), so the control rules are proven against `controls.TINY_4K`, not a recording; physics plugs re-run on robot_models 0.7.1 (a9261c6): the default picture follows the gimbal (`tests/test_physics_plugs.py`, centre pixel vs the lens geometry at 4 pan/tilt poses), and a turned frame now costs about what a home frame does: 1920x1080 ~60 ms (was ~150 ms on 0.7.0), 1280x720 ~26 ms, so the twin keeps 30 fps up to 720p but not at full HD ([frame time](#the-twins-frame-time)) |
| **D2i** inner seams | the twin reaches its physics only through robot_models' inner contracts (robot_models PEP 0011): each gimbal axis is a `JOINT_MODEL` part (the firmware's torque in as effort, `JointState` out), the optics a `CAMERA_MODEL` part (`CameraCommand` in, `RgbdFrame` out); both pass robot_models' conformance suite as the twin builds them, a model made to ignore its commands is held red, and a model built outside the twin is switched in at the seam | robot_models' shared driver rulers (`test_inner_model_conformance`, `test_an_inner_model_that_ignores_commands_fails_conformance`) | `firmware_twin.py` (`axis_part`, `optics_part`, `_Device.gimbal_axes` / `render`), `spec.py` (`SPEC.inner`, `GIMBAL_SPEC`), `tests/test_inner_seams.py`, `tests/test_driver_rulers.py` | green on robot_models 0.8.0 (3f119ae), 2026-12-10: CAMERA_MODEL and JOINT_MODEL 14 checks pass each, 3 n/a each (camera_info, identify, zero offset); both ignoring-model mutants fail conformance as they must; frame time kept (within 0-11 % of the pre-seam render, read in turn, [frame time](#the-twins-frame-time)). **Amended 2026-12-10 (robot_models 0.9.0 @ 241e248, robot_msgs 0.34.0 @ c55e861, PEP 0013 step 2):** no `GimbalJoints` type: the gimbal is two ordinary joint models plugged by axis (`set_gimbal_joints(pan=..., tilt=...)`; a `JointModel`, a `JOINT_MODEL` part or a stepped `joint_model` callable such as `SteppedRigidJoint`) plus the kinematics `lens_pose(home, pan_rad, tilt_rad)`; the optics take `CameraSettings` and the lens `Pose` as two ports (`FrameCommand`, no `CameraCommand`); a stepped gimbal's picture matches the default one pixel for pixel; frame time within run-to-run spread of the old tree (A/B, same env); a free-running joint is refused with the reason (`tests/test_gimbal_joint_models.py`) |
| **D3** like_keras component | the part, wrapped by like_keras, reads a frame on its `read` port and takes a setting on its `configure` port, alone and wired in a Deployment | like_keras' own `part_component` (its CAMERA_RGB class) | [`examples/plot_02_like_keras_component.py`](examples/plot_02_like_keras_component.py), `tests/test_d3_like_keras.py` | green on the firmware twin (2026-12-10, like_keras c0a75ad): a 320x180 bgr8 frame read, manual exposure set through `configure` and read back on `settings`; not run on the real camera; robotparts PEP 0010's full gate list not run |
| **D4** RobotDx | plug it in and every tab fills: State, Config, Log, Utilities (+ Command) | io-diagnostics' contract (`contract/record.py`) | `diagnostics.py`; `tests/test_diagnostics.py::test_d4_the_robotdx_page_fills_from_the_firmware_twin` | on fixtures + the firmware twin's control plane: State, Config, Utilities green; Log = its events; Command tab not built; io-diagnostics plugins.d runs it since ba04407 (not seen live: the camera is on the arm mini PC) |

## API: state, configuration, logs, utilities

Zach (2026-12-10): "each thing will have a state, and configuration, and logs and utilities".

### State

- `camera.ptz` (`PtzState`, degrees, positive pan aims right), `camera.limits`, `camera.observe()` / `read()`
  (`CameraFrame`; `msgs.image_from_frame` -> robot_msgs `Image`).
- Firmware twin: `firmware_twin.FirmwareState` (every control raw) and `step(state, command, dt) -> (state, reply)`;
  where the gimbal is, `firmware_twin.GimbalPose` (its two joints' positions and the digital zoom); where the lens
  looks, `firmware_twin.lens_pose(home, pan_rad, tilt_rad)`.
- The part outside: `ObsbotPart.read()` (robot_msgs `Image`, bgr8), `settings()`, `camera_info()` (the lens now,
  through the digital zoom), `status()` / `diagnostics()`.
- Devices: `driver_obsbot.MATCHES`, `driver_obsbot.discover()` (passive: sysfs + `~/.config/obsbot-net/where`).

### Configuration

- `ObsbotConfig` (frozen) -> `make_camera(config, backend="real" | "firmware_twin")`.
- `conf_get` / `conf_set` / `conf_table` / `conf_describe` / `conf_menu` by V4L2 name, raw units;
  `msgs.settings_from_controls` / `controls_from_settings` <-> robot_msgs `CameraSettings`.
- `ObsbotPart.configure(CameraSettings)`: refuses (ValueError, nothing written) what the camera would clamp, round or
  refuse as inactive, so what reads back is what was asked.
- The twin's physics plugs: `FirmwareTwin(model=..., scene=...)`, `firmware_twin.set_model` / `set_scene` /
  `set_gimbal_joints(pan=..., tilt=...)` (each a joint model; `GimbalJoints` is deprecated).

### Logs

- The network node's move log (`~/.local/share/obsbot-net/moves.jsonl`: every move, who, before/after) and its
  `status --json`; a recorded control session (`replay.Exchange` JSON lines) is the replayable log.
- RobotDx events (`ActionRefused`, `ActionCompleted`, `DeviceNotFound`) from the plugin.

### Utilities

- RobotDx plugin: `python -m driver_obsbot.diagnostics describe | diagnose | act` (console script
  `driver-obsbot-diagnostics`). Its `open_console` opens the standard V4L2 debugging window, `qv4l2 -d /dev/videoN`
  (else `guvcview`): OBSBOT ships no Linux app. It runs only behind RobotDx's `camera_free` gate and refuses
  `BusyHeldBy` while anything else holds the camera.
- `obsbot-net` (status, conf, moves), `tools/record_session.py` (D2 recordings).

## One API, two backends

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

### The twin's control table: what is verified

`controls.TINY_4K` cites a source per row. **Verified** (every number read from the real camera, on disk in
`docs/log/Log.md`): `brightness`, `contrast`, `saturation`, `gain`, `pan_absolute`, `tilt_absolute`, `zoom_absolute`.

**Unverified against hardware** (`controls.UNVERIFIED`; each row's `gap` says what is missing): `hue`,
`white_balance_automatic`, `power_line_frequency`, `white_balance_temperature_k`, `sharpness`,
`backlight_compensation`, `auto_exposure`, `exposure_time_absolute`, `focus_absolute`,
`focus_automatic_continuous`. Their ranges, defaults and menus come from bam_ws's RobotDx test fixture and
`ImageControls.neutral()`; their steps are assumed 1; `focus_absolute` follows the kernel's inactive-under-autofocus
rule where that fixture showed it active. One run settles all of them: the real half of the conformance suite
(`test_control_table_matches_the_device`) prints every row that differs.

### The twin's frame time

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

## The network device (dora-rs)

`dora_node.py` is the thin node around `CameraService` (no dora in it); `driver_obsbot.net` is the stdlib-only
protocol (`obsbot-net/1`, extended additively with `conf_list` / `conf_get` / `conf_set`), gateway and CLI;
`dora/` holds the dataflows, the exec wrappers, the supervisor and its unit, `robotdx/` the RobotDx check and the
device plugin's declaration (`robotdx/obsbot_ptz_camera.toml`, to copy over io-diagnostics' `plugins.d`). The live
`obsbot-dataflow.service` still runs bam_ws's copy: switching it to this package is a later step.

```bash
/home/bam/driver_obsbot/dora/bin/obsbot-net status --json
```

```bash
/home/bam/driver_obsbot/dora/bin/obsbot-net conf set brightness 50
```

## Tests

The firmware-twin half always runs; the real half only with `DRIVER_OBSBOT_REAL=1` (it writes controls and moves
the gimbal, restoring both). Run inside the device-free sandbox for the twin:

```bash
env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- uv run --project /home/bam/driver_obsbot --group dev pytest -q /home/bam/driver_obsbot/tests
```

## Docs

<!-- --8<-- [start:docs-map] -->
| | |
|---|---|
| [Tutorial](https://zacharyyamaoka.github.io/driver_obsbot/tutorial/) | learn it by doing, simple → complex (the gallery, in order) |
| [How-to](https://zacharyyamaoka.github.io/driver_obsbot/how-to/) | recipes for one goal each |
| [Reference](https://zacharyyamaoka.github.io/driver_obsbot/reference/) | the API, generated from the code |
| [Explanation](https://zacharyyamaoka.github.io/driver_obsbot/explanation/) | why: the [contract](https://zacharyyamaoka.github.io/driver_obsbot/explanation/contract/), the [decisions](https://zacharyyamaoka.github.io/driver_obsbot/peps/) |

| [DATASHEET.md](https://github.com/zacharyyamaoka/driver_obsbot/blob/main/DATASHEET.md) | the camera's measured behaviour: sign convention, lens, latency, concurrency |
| [docs/provenance.md](https://github.com/zacharyyamaoka/driver_obsbot/blob/main/docs/provenance.md) | which file came from where in bam_ws, at which commit, and what stayed behind |
| [docs/log/Log.md](https://github.com/zacharyyamaoka/driver_obsbot/blob/main/docs/log/Log.md) | how each hardware fact was established (lifted from bam_ws) |
<!-- --8<-- [end:docs-map] -->

## Decisions

One record per real decision, in [`docs/peps/`](docs/peps/) (newest first; all of them on the
[docs site](https://zacharyyamaoka.github.io/driver_obsbot/peps/)).

<!-- package-graph:decisions — generated from docs/peps frontmatter by tools/package_graph.py -->
- [0005 · A read-only OBSBOT streams only for identify: one snapshot on a viewer's ask, the gimbal untouched](docs/peps/0005-a-read-only-obsbot-streams-only-for-identify.md) — accepted, 2026-12-11
- [0004 · A plugged OBSBOT is a read-only, idle part built from its device address; no owner package](docs/peps/0004-a-plugged-obsbot-is-a-read-only-idle-part.md) — accepted, 2026-12-11
- [0003 · The twin is a firmware twin: a pure step over frozen data, physics behind a plug, the contract is data types](docs/peps/0003-firmware-twin-pure-step-plant-plug.md) — accepted, 2026-12-10
<!-- /package-graph:decisions -->

## Built on

<!-- --8<-- [start:built-on] -->
<!-- package-graph:built-on — generated from package.toml by tools/package_graph.py; edit package.toml -->
| Part | Kind | Used for |
|---|---|---|
| [uvcvideo (Linux V4L2)](https://www.kernel.org/doc/html/latest/userspace-api/media/v4l/vidioc-queryctrl.html) | stock | the camera's control plane, through fcntl.ioctl |
| [opencv-python](https://github.com/opencv/opencv-python) | stock | frames (V4L2 capture) and JPEG encoding |
| [dora-rs](https://github.com/dora-rs/dora) | stock | the always-on network node (0.5.0 exactly) |
| [robot-msgs](https://github.com/zacharyyamaoka/robot_msgs) | ours | DeviceAddress (discovery), CameraSettings and Image (the camera/rgb contract's messages) |
| [robot-models-lib](https://github.com/zacharyyamaoka/robot_models) | ours | the firmware twin's physics (PinholeCameraModel, Scene, JointModel), the CAMERA_RGB outside and the shared driver rulers |
| [like_keras](https://github.com/zacharyyamaoka/like_keras) | ours | rung D3 (dev/docs only): the OBSBOT part as a like_keras component |
| [v4l-utils (v4l2-ctl, qv4l2)](https://git.linuxtv.org/v4l-utils.git) | stock | the vendor-only checks (D0, D1) and the RobotDx console window |
<!-- /package-graph:built-on -->
<!-- --8<-- [end:built-on] -->

## Used by

<!-- --8<-- [start:used-by] -->
<!-- package-graph:used-by — generated from the other packages' built_on by tools/package_graph.py; never hand-edit -->
_No package under the scanned roots lists this one in its `built_on` yet._
<!-- /package-graph:used-by -->
<!-- --8<-- [end:used-by] -->

## License

MIT
