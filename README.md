# driver-obsbot

<!-- WHY this README is light (Zach, 2026-12-10): it is the repo's map of content — what it is, how to start, where
everything else lives. Its links go to the published docs pages, so they work on GitHub and on the docs home
alike. The depth lives in docs/ (single source of truth); the docs home includes the marked sections
below verbatim (pymdownx.snippets), so they are written once. Headings are the package standard: keep them. -->

<!-- --8<-- [start:overview] -->
**OBSBOT PTZ webcam driver: V4L2 controls and frames in, the same API on the real camera and its twin**

The OBSBOT Tiny 4K's real driver and its **firmware twin** behind one API: a generic conf_get/conf_set over the V4L2 controls that the twin accepts, rejects, clamps and quantises as the camera's firmware does (a pure `step` over frozen data; the gimbal's physics is a plug), robot_msgs messages in and out, transport-agnostic discovery, its own RobotDx plugin, and the dora-rs wrapper (service, protocol obsbot-net/1, gateway, CLI, status) around it.

📖 **[Docs](https://zacharyyamaoka.github.io/driver-obsbot/)** · [Gallery](https://zacharyyamaoka.github.io/driver-obsbot/gallery/) · [Contract](https://zacharyyamaoka.github.io/driver-obsbot/explanation/contract/) · [Decisions](https://zacharyyamaoka.github.io/driver-obsbot/peps/)
<!-- --8<-- [end:overview] -->

## Install

<!-- --8<-- [start:install] -->
Not on GitHub yet; from this checkout (the extras: `hardware` = frames via OpenCV, `dora` = the network node). The one
runtime dependency is robot_msgs (a path dependency on `/home/bam/robot_msgs`):

```bash
uv pip install -e "/home/bam/driver_obsbot[hardware]"
```

The control plane (pan/tilt/zoom and every V4L2 control) needs nothing but the standard library: the camera's
"vendor SDK" is the kernel's uvcvideo driver, reached with `fcntl.ioctl`. robot_msgs is imported only where its
types are used (`devices`, `msgs`), so `import driver_obsbot` and the `obsbot-net` CLI stay light.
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
- `MATCHES` / `discover()` over robot_msgs `DeviceAddress`: USB and the obsbot-net gateway's Ethernet door.
- Its RobotDx plugin (`python -m driver_obsbot.diagnostics`), with "Open console (qv4l2)" as a Utility.
- `ObsbotConfig`, the driver's own config type (robotparts PEP 0008 §4); `make_camera(config, backend=...)`.
- The dora-rs wrapper (robotparts `docs/drivers.md`): `CameraService` (no dora) + the thin node, protocol
  `obsbot-net/1`, gateway, `obsbot-net` CLI with `status --json`, supervisor, RobotDx check.

**Out of scope, and where to look instead:**

- The viewer and its gimbal pad, `obsbot-agent`, the microphone and `obsbot-glow`: they stay in bam_ws
  `src/core/mdp/agent/sensors/obsbot_ptz_camera` (consumers of the driver, not the driver; [provenance](https://github.com/zacharyyamaoka/driver_obsbot/blob/main/docs/provenance.md)).
- The gimbal's physics and the synthetic scene: robot_models' (Zach, 2026-12-10). Until it has them, two
  stand-ins sit behind the plug in `plant.py`, marked "moves to robot_models".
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
| **D2** firmware twin | a recorded real session replays on the firmware twin with every accept / reject / clamp identical (physics not compared) | the recording | `replay.py`, `tools/record_session.py`, `tests/test_replay.py` | harness ready; the one real recording on disk (8 requested gimbal moves, 2026-11-15, `docs/evidence/`) replays identically, accept-as-is only; **no conf session recorded yet** (clamps, holes, inactive) |
| **D3** like_keras component | robotparts PEP 0010's component gates | like_keras' component suite | like_keras (builds one component per contract) | not started here: no component in this package by design |
| **D4** RobotDx | plug it in and every tab fills: State, Config, Log, Utilities (+ Command) | io-diagnostics' contract (`contract/record.py`) | `diagnostics.py`; `tests/test_diagnostics.py::test_d4_the_robotdx_page_fills_from_the_firmware_twin` | on fixtures + the firmware twin's control plane: State, Config, Utilities green; Log = its events; Command tab not built; io-diagnostics plugins.d runs it since ba04407 (not seen live: the camera is on the arm mini PC) |

## API: state, configuration, logs, utilities

Zach (2026-12-10): "each thing will have a state, and configuration, and logs and utilities".

### State

- `camera.ptz` (`PtzState`, degrees, positive pan aims right), `camera.limits`, `camera.observe()` / `read()`
  (`CameraFrame`; `msgs.image_from_frame` -> robot_msgs `Image`).
- Firmware twin: `firmware_twin.FirmwareState` (every control raw) and `step(state, command, dt) -> (state, reply)`;
  the plant's pose `plant.GimbalPose`.
- Devices: `driver_obsbot.MATCHES`, `driver_obsbot.discover()` (passive: sysfs + `~/.config/obsbot-net/where`).

### Configuration

- `ObsbotConfig` (frozen) -> `make_camera(config, backend="real" | "firmware_twin")`.
- `conf_get` / `conf_set` / `conf_table` / `conf_describe` / `conf_menu` by V4L2 name, raw units;
  `msgs.settings_from_controls` / `controls_from_settings` <-> robot_msgs `CameraSettings`.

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

| | real `ObsbotPtzCamera` | firmware twin `FirmwareTwin` |
|---|---|---|
| device | `/dev/videoN`, found by USB vendor | `twin:<name>`, one simulated device per name |
| control plane | `V4l2ControlPlane` (ioctl) | `TwinControlPlane`: the **same class** with only `_ioctl`/`open`/`close` replaced; each ioctl is decoded into a frozen command and answered by the pure `firmware_twin.step` from `controls.TINY_4K` |
| PTZ, image controls, `conf_*`, `apply_controls`, `from_config` | camera.py | the same functions, borrowed (decision 0002) |
| frames | OpenCV, MJPG/YUYV | the plug (`plant.py`): `SceneRenderer` from the `GimbalPlant`'s pose; stand-ins `TiledScene` and `SlewingGimbal` (120 deg/s), both moving to robot_models |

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
| [Tutorial](https://zacharyyamaoka.github.io/driver-obsbot/tutorial/) | learn it by doing, simple → complex (the gallery, in order) |
| [How-to](https://zacharyyamaoka.github.io/driver-obsbot/how-to/) | recipes for one goal each |
| [Reference](https://zacharyyamaoka.github.io/driver-obsbot/reference/) | the API, generated from the code |
| [Explanation](https://zacharyyamaoka.github.io/driver-obsbot/explanation/) | why: the [contract](https://zacharyyamaoka.github.io/driver-obsbot/explanation/contract/), the [decisions](https://zacharyyamaoka.github.io/driver-obsbot/peps/) |

| [DATASHEET.md](https://github.com/zacharyyamaoka/driver_obsbot/blob/main/DATASHEET.md) | the camera's measured behaviour: sign convention, lens, latency, concurrency |
| [docs/provenance.md](https://github.com/zacharyyamaoka/driver_obsbot/blob/main/docs/provenance.md) | which file came from where in bam_ws, at which commit, and what stayed behind |
| [docs/log/Log.md](https://github.com/zacharyyamaoka/driver_obsbot/blob/main/docs/log/Log.md) | how each hardware fact was established (lifted from bam_ws) |
<!-- --8<-- [end:docs-map] -->

## Decisions

One record per real decision, in [`docs/peps/`](docs/peps/) (newest first; all of them on the
[docs site](https://zacharyyamaoka.github.io/driver-obsbot/peps/)).

<!-- package-graph:decisions — generated from docs/peps frontmatter by tools/package_graph.py -->
- [0003 · The twin is a firmware twin: a pure step over frozen data, physics behind a plug, the contract is data types](docs/peps/0003-firmware-twin-pure-step-plant-plug.md) — accepted, 2026-12-10
- [0002 · The twin is the real driver with only its ioctl seam replaced by an emulated uvcvideo device](docs/peps/0002-the-twin-is-the-real-driver-with-only.md) — accepted, 2026-12-10
- [0001 · driver-obsbot follows the package standard (package_template)](docs/peps/0001-adopt-the-package-standard.md) — accepted, 2026-12-10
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
