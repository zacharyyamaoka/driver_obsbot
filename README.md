# driver-obsbot

<!-- WHY this README is light (Zach, 2026-12-10): it is the repo's map of content — what it is, how to start, where
everything else lives. Its links go to the published docs pages, so they work on GitHub and on the docs home
alike. The depth lives in docs/ (single source of truth); the docs home includes the marked sections
below verbatim (pymdownx.snippets), so they are written once. Headings are the package standard: keep them. -->

<!-- --8<-- [start:overview] -->
**OBSBOT PTZ webcam driver: V4L2 controls and frames in, the same API on the real camera and its twin**

The OBSBOT Tiny 4K's real driver and its twin behind one API, with a generic conf_get/conf_set over the V4L2 controls that the twin accepts, rejects, clamps and quantises as the UVC device does, and the dora-rs wrapper (service, protocol obsbot-net/1, gateway, CLI, status) around it.

📖 **[Docs](https://zacharyyamaoka.github.io/driver-obsbot/)** · [Gallery](https://zacharyyamaoka.github.io/driver-obsbot/gallery/) · [Contract](https://zacharyyamaoka.github.io/driver-obsbot/explanation/contract/) · [Decisions](https://zacharyyamaoka.github.io/driver-obsbot/peps/)
<!-- --8<-- [end:overview] -->

## Install

<!-- --8<-- [start:install] -->
Not on GitHub yet; from this checkout (the extras: `hardware` = frames via OpenCV, `dora` = the network node):

```bash
uv pip install -e "/home/bam/driver_obsbot[hardware]"
```

The control plane (pan/tilt/zoom and every V4L2 control) needs nothing but the standard library: the camera's
"vendor SDK" is the kernel's uvcvideo driver, reached with `fcntl.ioctl`.
<!-- --8<-- [end:install] -->

## Quick start

<!-- --8<-- [start:quickstart] -->
```python
from driver_obsbot import ObsbotConfig, make_camera

camera = make_camera(ObsbotConfig(mount=None), backend="twin")  # backend="real" for the camera
camera.open_controls()                                           # control plane only, no stream

print(camera.move_to(pan_deg=33.4, tilt_deg=-11, zoom=250))      # clamped and stepped like the gimbal
print(camera.conf_set("brightness", 140))                        # clamped to the device's 0..100
try:
    camera.conf_set("white_balance_temperature_k", 4300)         # inactive under auto white balance
except Exception as refused:
    print(type(refused).__name__)
camera.conf_set("white_balance_automatic", 0)
print(camera.conf_set("white_balance_temperature_k", 4300))
try:
    camera.conf_set("auto_exposure", 2)                          # not in the device's menu
except Exception as refused:
    print(type(refused).__name__, refused.errno)
camera.close()
```

Its output (twin, 2026-12-10):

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
  **twin** (`ObsbotPtzCameraTwin`) with the same constructor, methods and errors.
- `ObsbotConfig`, the driver's own config type (robotparts PEP 0008 §4); `make_camera(config, backend=...)`.
- The dora-rs wrapper (robotparts `docs/drivers.md`): `CameraService` (no dora) + the thin node, protocol
  `obsbot-net/1`, gateway, `obsbot-net` CLI with `status --json`, supervisor, RobotDx check.

**Out of scope, and where to look instead:**

- The viewer, `obsbot-agent`, the microphone, `obsbot-glow` and the RobotDx device plugin: they stay in bam_ws
  `src/core/mdp/agent/sensors/obsbot_ptz_camera` (consumers of the driver, not the driver; [provenance](docs/provenance.md)).
- The OBSBOT's AI auto-framing, gestures and tracking: UVC extension units of the vendor SDK, not V4L2.
- The part's specs and models: robotparts (`parts/…/part.py` builds an `ObsbotConfig`; this package never imports robotparts).
<!-- --8<-- [end:scope] -->

## One API, two backends

| | real `ObsbotPtzCamera` | twin `ObsbotPtzCameraTwin` |
|---|---|---|
| device | `/dev/videoN`, found by USB vendor | `twin:<name>`, one simulated device per name |
| control plane | `V4l2ControlPlane` (ioctl) | `TwinControlPlane`: the **same class** with only `_ioctl`/`open`/`close` replaced; it answers the uvcvideo structs from `controls.TINY_4K` |
| PTZ, image controls, `conf_*`, `apply_controls`, `from_config` | camera.py | the same functions, borrowed (twin.py says why) |
| frames | OpenCV, MJPG/YUYV | a synthetic scene that shifts with pan/tilt and zooms; the gimbal slews at 120 deg/s |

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
`dora/` holds the dataflows, the exec wrappers, the supervisor and its unit, `robotdx/` the RobotDx check. The live
`obsbot-dataflow.service` still runs bam_ws's copy: switching it to this package is a later step.

```bash
/home/bam/driver_obsbot/dora/bin/obsbot-net status --json
```

```bash
/home/bam/driver_obsbot/dora/bin/obsbot-net conf set brightness 50
```

## Tests

The twin half always runs; the real half only with `DRIVER_OBSBOT_REAL=1` (it writes controls and moves the
gimbal, restoring both). Run inside the device-free sandbox for the twin:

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

| [DATASHEET.md](DATASHEET.md) | the camera's measured behaviour: sign convention, lens, latency, concurrency |
| [docs/provenance.md](docs/provenance.md) | which file came from where in bam_ws, at which commit, and what stayed behind |
| [docs/log/Log.md](docs/log/Log.md) | how each hardware fact was established (lifted from bam_ws) |
<!-- --8<-- [end:docs-map] -->

## Decisions

One record per real decision, in [`docs/peps/`](docs/peps/) (newest first; all of them on the
[docs site](https://zacharyyamaoka.github.io/driver-obsbot/peps/)).

<!-- package-graph:decisions — generated from docs/peps frontmatter by tools/package_graph.py -->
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
