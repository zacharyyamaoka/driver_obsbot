# DATASHEET — `obsbot_ptz_camera`

**One OBSBOT webcam, two independent planes.** Control (pan/tilt/zoom, image
pipeline) rides UVC control transfers and needs nothing but the standard
library. Capture rides the streaming interface and needs OpenCV. They do not
contend, so a robot can hold the video while something else steers the gimbal.

| | |
|---|---|
| Distribution | `obsbot-ptz-camera` 0.1.0 |
| Import | `from obsbot_ptz_camera import ObsbotPtzCamera, ImageControls, V4l2ControlPlane` |
| Source root | `src/obsbot_ptz_camera/` |
| Python | ≥ 3.10 |
| Runtime deps | **none** (control plane) |
| Optional `[hardware]` / `[test]` | `opencv-python`, `numpy`, pytest |
| Optional `[viewer]` | `opencv-python`, `numpy`, `dearpygui>=2.1` |
| Boundary units | **degrees** (pan/tilt), **seconds** (timestamps), native 0–100 (zoom, image controls) |
| Console scripts | `obsbot-agent`, `obsbot-ptz-gui`, `obsbot-viewer` |
| Verified hardware | OBSBOT Tiny 4K, USB `3564:fef4`, firmware 1.2.5.4 |

```text
                 ┌──────────────── ObsbotPtzCamera ────────────────┐
   your code ───▶│  move_to / move_by / center        read/observe │───▶ CameraFrame
                 │         │                                │      │
                 │  V4l2ControlPlane (stdlib)     OpenCV VideoCapture
                 └─────────┼────────────────────────────────┼──────┘
                           │ UVC control transfers          │ isochronous video
                           └──────────► /dev/videoN ◄───────┘
                              shared, non-contending      exclusive to one process
```

---

## 1. Sign convention — the thing to get right

**Pan is inverted at the UVC layer on this hardware.** Writing a positive
`pan_absolute` aims the gimbal *left*. This package negates it, so:

| API | Positive means | Scene content then moves |
|---|---|---|
| `pan_deg` | camera aims **right** | left |
| `tilt_deg` | camera aims **up** | down |
| `zoom` | tighter (0 = widest, 100 = tightest) | — |

Measured by phase correlation between frames before and after a commanded move
(2026-07-28, Tiny 4K):

| commanded (raw UVC) | image shift @720p | image shift @1080p | ⇒ camera aimed |
|---|---|---|---|
| `pan_absolute` +20° | +281 px right | +426 px right | left |
| `pan_absolute` −20° | −275 px left | −412 px left | right |
| `tilt_absolute` +15° | +224 px down | +335 px down | up |
| `tilt_absolute` −15° | −192 px up | −287 px up | down |

Encoded as `camera.PAN_SIGN = -1`, `camera.TILT_SIGN = +1`, and pinned by
`test_hardware.py::test_positive_pan_aims_right_measured_optically`.

> A camera rotating right makes the scene slide left. Both statements in the
> table above are the same fact; "the image goes right" and "the camera looks
> right" are opposite directions, which is exactly why this needed measuring
> rather than assuming.

---

## 2. Inputs / Outputs

### `ObsbotPtzCamera` — the object

| Method | In → Out |
|---|---|
| `ObsbotPtzCamera(device_path=None, *, width, height, pixel_format, rate_hz, image_controls, warmup_frames)` | `device_path=None` discovers by USB vendor at open time |
| `.open()` / `.close()` / context manager | resolve → apply image controls → stream |
| `.read(*, with_pose=False)` | → `CameraFrame`; **raises** on failure |
| `.observe(*, with_pose=False)` | → `CameraObservation`; **never raises** on device failure |
| `.move_to(*, pan_deg, tilt_deg, zoom)` | absolute aim → `PtzState` actually reached |
| `.move_by(*, pan_deg, tilt_deg, zoom)` | relative nudge → `PtzState` |
| `.center()` | → pan 0, tilt 0, widest zoom |
| `.ptz` | → `PtzState` |
| `.limits` | → `PtzLimits`, read from the device |
| `.apply_image_controls(controls)` | → `dict[str, int]` of what the driver accepted |
| `.read_image_controls()` | → `ImageControls` currently in firmware |

### `CameraFrame` — one image

| Field / property | Type | Unit | Meaning |
|---|---|---|---|
| `pixels` | `ndarray` | uint8 | `(height, width, 3)` **BGR**, copied and marked read-only |
| `width`, `height` | int | px | validated against `pixels.shape` |
| `sample_time_s` | float | s | `time.monotonic()` at capture |
| `pixel_format` | `"MJPG"` / `"YUYV"` | — | negotiated format |
| `ptz` | `PtzState \| None` | — | populated only with `with_pose=True` |
| `.rgb()` | `ndarray` | — | RGB view (channel-reversed) |
| `.mean_intensity` | float | 0–255 | exposure sanity check |
| `.clipped_fraction` | float | 0–1 | subpixels ≥ 250; blown-highlight detector |

### `PtzState` / `PtzLimits`

`PtzState(pan_deg, tilt_deg, zoom)`. Non-finite angles raise.

`PtzLimits(pan_min_deg, pan_max_deg, pan_step_deg, tilt_*, zoom_min, zoom_max)`
plus `.clamp(pan, tilt, zoom)`, which **saturates rather than raising** so a
visual-servo loop can drive into a stop safely. On the Tiny 4K: pan ±130° in 1°
steps, tilt ±90° in 2° steps, zoom 0–100.

### `ImageControls`

`None` on any field means "leave it alone". `.neutral()` returns the driver
defaults (`brightness=50, contrast=50, saturation=50, gain=1, sharpness=50,
backlight_compensation=9, white_balance_automatic=True`).
`.merged_with(other)` overlays only the non-`None` fields.

### `CameraObservation` — failure as data

`status ∈ {"ok", "unsupported", "error"}`, plus `frame`, `reason`,
`device_path`, and `.ok`. `"ok"` without a frame, or a non-ok status without a
reason, raises at construction — the record cannot be malformed.

### `V4l2ControlPlane` — stdlib control plane

| Method | In → Out |
|---|---|
| `.open()` / `.close()` / context manager | `O_RDWR \| O_NONBLOCK`, never starts streaming |
| `.get(name)` | → int |
| `.set(name, value)` | clamps to the driver range → value actually reached |
| `.describe(name)` | → `ControlDescriptor(minimum, maximum, step, default, flags)` |
| `.snapshot(names=None)` | → `dict[str, int]`, skipping unsupported controls |

`ControlDescriptor.writable` is false when the control is disabled, read-only,
or **inactive**. Inactive is normal, not broken: `white_balance_temperature_k`
is inactive while automatic white balance is on, and `exposure_time_absolute`
is inactive while auto-exposure is on. Writing one raises
`ControlUnavailableError`.

Verified ioctl request codes: `VIDIOC_G_CTRL` `0xC008561B`, `VIDIOC_S_CTRL`
`0xC008561C`, `VIDIOC_QUERYCTRL` `0xC0445624`.

### `discovery`

`find_obsbot_cameras() -> tuple[DeviceInfo, ...]` — matches USB vendor `3564`
(Remo Tech), filters to real capture nodes via `VIDIOC_QUERYCAP`, sorts
numerically. `resolve_device_path(path=None)` raises rather than substituting a
different camera.

---

## 3. Measured behaviour

### Lens model — where a pixel points (`optics.py`, 2026-11-12)

Pan and tilt commanded by 4°, image shift read by phase correlation at
1280×720, at five zoom settings:

| zoom | pan shift | tilt shift | magnification (fit) | horizontal FOV |
|---|---|---|---|---|
| 0 | −55.3 px | +53.4 px | ×1.00 | 78° |
| 25 | −93.3 px | +98.1 px | ×1.72 | 50° |
| 50 | −133.4 px | +137.7 px | ×2.44 | 37° |
| 75 | −171.4 px | +177.1 px | ×3.16 | 29° |
| 100 | −212.1 px | +215.8 px | ×3.88 | 23° |

Pixels per degree grow linearly with `zoom` (a digital crop of the 4K sensor).
Least squares: focal length **790.7 px at zoom 0 for a 1280-px frame**,
magnification **1 + 0.02883·zoom**. That is an 85.8° diagonal FOV; OBSBOT's spec
sheet says 86°. Worst single residual 3.5 % (pan and tilt at one zoom disagree
by up to 5 %). `aim_offset_deg(x, y, ...)` turns a pixel into the pan/tilt
change that centres it; checked on hardware at zoom 40 (not a fitted zoom) by
optical flow, within 8 %, and mutation-tested red with a 15 % focal error.


### Control latency vs video load — bandwidth starvation refuted

The Tiny 4K is USB 2.0 (480 Mbps, `bcdUSB 2.10`), so control starvation was the
obvious hypothesis for "controls stop working at high frame rate". It is wrong.
25 pan round trips per mode:

| capture mode | achieved fps | succeeded | failed | median | p95 | max |
|---|---|---|---|---|---|---|
| no stream | — | 25/25 | 0 | 4.0 ms | 6.0 | 7.0 |
| 640×360@30 | 32.0 | 25/25 | 0 | 4.0 ms | 4.0 | 6.0 |
| 1280×720@30 | 32.5 | 25/25 | 0 | 4.0 ms | 8.0 | 14.0 |
| 1920×1080@30 | 32.0 | 25/25 | 0 | 6.0 ms | 8.0 | 9.0 |
| 1920×1080@60 | 62.0 | 25/25 | 0 | 6.0 ms | 10.0 | 12.0 |
| 3840×2160@30 | 31.5 | 25/25 | 0 | 6.0 ms | 13.0 | 18.0 |

### Stream health — no degradation at 4K

3-second capture per mode, zero duplicated frames and zero decode failures
throughout:

| mode | frames | duplicates | fps | decode failures |
|---|---|---|---|---|
| 720p30 | 90 | 0 | 30.0 | 0 |
| 1080p30 | 90 | 0 | 30.0 | 0 |
| 1080p60 | 180 | 0 | 59.7 | 0 |
| 4K30 | 90 | 0 | 30.0 | 0 |

### Gimbal obeys at 4K30

Commanded −30° / 0° / +30° at 3840×2160@30; every commanded angle was reached
and the view visibly changed. Reproduce with
`examples/measure_optical_motion.py`.

> **Therefore:** a report of "PTZ stops working at high frame rate" is not
> reproducible through this V4L2 path. Suspect the vendor SDK path, or the
> camera's own AI auto-framing re-aiming the gimbal and fighting manual
> commands. `obsbot-cli` disables tracking with `cameraSetMediaModeU 0`.

### Concurrency

| combination | result |
|---|---|
| control + video (different processes) | ✅ works; 25/25 commands landed while streaming at 32.5 fps |
| video + video | ❌ exclusive — the second `open()` fails; check with `lsof /dev/videoN` |

---

## 4. Tests

```bash
cd ~/bam_ws/src/core/mdp/agent/sensors/obsbot_ptz_camera
unset VIRTUAL_ENV
uv run --isolated --with-editable '.[viewer]' --with 'pytest>=8' pytest -q
```

Real-device tests are opt-in (`OBSBOT_HARDWARE_TESTS=1`, `tests/conftest.py`): the OBSBOT is a shared rig
camera, and a plain run must never open its stream. 2026-11-13: 112 passed and 31 skipped without the flag; with
it and the camera free, 138 of 139 passed (the miss was scene motion, since guarded).

**Measured 2026-11-12: 68 passed** with the camera attached and free, Xvfb and xdotool installed
(2026-07-28: 39).

| Test file | Proves |
|---|---|
| `test_types.py` (13) | degrees are the boundary unit; `clamp` saturates instead of raising; `neutral()` is the driver default; `None` means leave-alone; frames whose shape disagrees with declared geometry are rejected; `ok` requires a frame and failure requires a reason |
| `test_v4l2.py` (8) | ioctl request codes and struct sizes match values verified on hardware; control IDs match the UVC ABI; a closed plane raises rather than silently no-opping; inactive ≠ disabled |
| `test_discovery.py` (7) | the metadata sibling node is filtered out; other vendors' cameras are never returned; numeric not lexicographic ordering; missing hardware is `()` not an exception; `resolve_device_path` refuses to substitute another camera |
| `test_hardware.py` (14) | PTZ writes round-trip through the real gimbal; writes clamp to range; inactive controls are reported; **positive pan aims right, confirmed optically**; `move_by` is relative; open applies image controls; captured frames are owned and read-only; a neutrally-configured frame is not blown out |

| `test_optics.py` (15) | the lens model reproduces each measured shift within 4 %; diagonal FOV matches OBSBOT's 86° spec; zoom 100 ≈ ×4; signs follow the camera convention; resolution-invariant; pixel ↔ offset round-trips |
| `test_click_to_aim_hardware.py` (1) | at an unfitted zoom (40), aiming at a model-predicted pixel shifts the scene by that pixel's offset (optical flow, within 8 %); red under a 15 % focal-length mutation |
| `test_viewer_layout.py` (6) | letterboxing never stretches; pane ↔ frame and pad ↔ aim mappings; stream-mode keys; remembered state round-trips and survives junk |
| `test_viewer_xvfb.py` (4) | the real viewer on a private Xvfb with real X input: a collapsed or folded pad never steers the camera, an open one does; Image controls reach the camera and Reset to neutral restores gain 1; the panel edge drags and its width is remembered |

Hardware tests skip cleanly with no camera attached; capture tests skip when
another process holds the streaming interface.

---

## 5. Examples and entry points

| Command | What it does |
|---|---|
| `obsbot-ptz-gui` | Live preview with a HUD; arrows/WASD pan-tilt, `+`/`-` zoom, `c` centre, `r` reset controls, space snapshot. Shows measured optical shift beside commanded aim so the direction convention is verifiable by eye. `--headless-frames N --screenshot PATH` for automated checks |
| `obsbot-agent <cmd>` | Text-driven control for AI agents; every command prints JSON and writes an image. See §6 |
| `examples/measure_control_under_load.py` | Sweeps capture modes, times control round trips, reports latency/failures |
| `examples/measure_optical_motion.py` | Commands a known angle and measures the resulting image translation by phase correlation |

---

## 5b. Viewer (`obsbot-viewer`)

`viewer.py`, behind the `[viewer]` extra; RealSense Viewer layout (Add Source,
one card per camera with Snapshot · Home · Info · More, Preset, and switchable
RGB Camera / Pan · Tilt · Zoom / Microphone modules; streams tiled; ⚙ Settings).

- **Several cameras.** `CameraView` per camera, keyed by USB serial or, when the
  camera reports none (a Tiny 4K does not), by USB port — named like
  RealSense's platform cameras: `OBSBOT Tiny 4K (USB2.1) S/N 1-1`. Scanned
  every 2 s: added when plugged in, dropped when unplugged; `--device` limits
  the start set.
- **Threads.** Per camera, capture only reads frames and control only sends
  V4L2 controls, coalesced latest-wins. When the stream is off or held by
  another process (named from `/proc/*/fd`), the session falls back to
  `ObsbotPtzCamera.open_controls()` — control plane only — so PTZ and image
  controls keep working. Callbacks run on the main thread
  (`manual_callback_management`); shortcuts are polled from ImGui's per-frame
  key state.
- **Aim feedback.** A commanded aim stays the *target* until the camera reports
  it within one gimbal step (`target_reached`, 8 s timeout); meanwhile the
  sliders show the target and the pad draws it as an outline over the filled
  "now" box.
- **Mouse.** Drag on a stream → `drag_to_aim()` (pixels → degrees through the
  focal length, so the scene tracks the hand); 3 px threshold keeps double-click
  aim. Settings: wheel direction, drag direction.
- **Microphone** (`audio.py`, stdlib): paired to its camera by sysfs (same USB
  device), captured with `pw-record` from the PipeWire node so other apps keep
  it, levels at 20 Hz in pure Python (1.4 % of a core + 0.5 % `pw-record`),
  Listen through `pw-play` (~150 ms), gain = PipeWire's volume for that source
  (software; the ALSA capture control sits at its −3 dB maximum). No speaker on
  the Tiny 4K: it exposes a capture device only.
- **Image controls** come from the device (`control_type`, `menu_items`);
  inactive ones are greyed, off-menu values shown as-is (anti-flicker `3`).

Measured on the Tiny 4K at 1920×1080 MJPG with real X input on Xvfb and the pose
read back through `v4l2-ctl`: 29–30 fps; hold-to-jog 30°/s; pad click exact,
pad drag within ≈0.8°; double-click at zoom 40 → +9° / +4° against +9.06° /
+3.91° modelled. `docs/record_viewer_journey.py` re-records the flow;
`tests/test_viewer_xvfb.py` clicks controls by name via `OBSBOT_VIEWER_LAYOUT_DUMP`.

## 5c. Mount, shared frames, Robot DX

- **Mount** (`mount.py`): `CameraMount(picture_rotation_deg, controls)`; controls is
  a signed-permutation matrix M with view = M·device for (pan, tilt).
  `ObsbotPtzCamera(mount="auto")` loads it by `camera_key` (`serial:<usb serial>`
  or `port:<usb port>`) from `$XDG_CONFIG_HOME/obsbot-ptz-camera/mounts.json`
  (missing/broken → identity, never fatal; atomic writes). Frames come out turned;
  `ptz`, `limits`, `move_to` work in the view frame; `control_plane` stays raw;
  `width/height` are the device mode, `frame_size` the delivered picture.
  `controls_from_shifts()` turns two measured image shifts into M (Detect: 4°
  nudge, response ≥ 0.05, shift ≥ 8 px). Optics take `focal_width` (device width)
  so a 90°-turned picture aims correctly. Measured 2026-11-13 upside down on the
  rig: +6° pan → +83 px (right), +6° tilt → −85 px (up) → controls ((−1,0),(0,−1)).
  Presets are saved in view degrees: re-save them after changing the controls.
- **Tap** (`tap.py`, `obsbot-tap`): the Data Recorder's jpeg-file tap. ≤10 Hz,
  ≤960 px, q85, JPEG then sidecar, atomic, on tmpfs, only while the recorder's
  `~/.cache/data-recorder/rerun.json` is fresh. 2026-11-13: 575 frames in 70 s,
  381 rows logged by the recorder. `obsbot-agent snapshot` falls back to a shared
  frame ≤ 2 s old when the stream is held.
- **Robot DX** (`diagnostics.py`, io-diagnostics `plugins.d/obsbot_ptz_camera.toml`):
  identity, USB link, image controls, pan/tilt/zoom, stream holder; `open_console`
  launches `obsbot-viewer --device`. Read-only diagnose (0.8 s).

## 6. Agent interface

Every command prints JSON to stdout with `"ok"`, and every command that changes
the view writes a snapshot whose path is in `"image"`. Exit status is non-zero
on failure. Each invocation opens and closes the camera, so no session state is
held and the streaming interface is never left occupied. When another process
holds the stream (a person's `obsbot-viewer`), the aiming commands fall back to
the control plane alone and return `"image": null` with `"stream_held_by"`;
`snapshot`, `scan` and `compare` refuse with a sentence naming the holder. The
`obsbot-camera` skill (`~/zach_brain/Settings/Skills/obsbot-camera`) teaches
agents the loop: snapshot → read the image → `center-on` → zoom.

| Command | Purpose |
|---|---|
| `obsbot-agent list` | every attached OBSBOT and who holds its stream (pick one with `--device`) |
| `obsbot-agent status` | pose, limits, image controls, exposure health |
| `obsbot-agent look {left,right,up,down} [--degrees N]` | relative turn + snapshot; `at_limit` flags a stop |
| `obsbot-agent goto --pan X --tilt Y --zoom Z` | absolute aim + snapshot |
| `obsbot-agent center` | recentre + snapshot |
| `obsbot-agent center-on --x X --y Y` | aim so pixel (X, Y) of a saved image is in the middle (lens model) + snapshot |
| `obsbot-agent zoom {in,out,N}` | zoom + snapshot |
| `obsbot-agent snapshot [--out PATH]` | capture without moving |
| `obsbot-agent scan [--steps N] [--span DEG]` | pan sweep, one image per step |
| `obsbot-agent compare [--seconds N]` | capture, wait, capture, diff — **"did the robot arm move?"**; returns `changed`, `changed_fraction` and a `change_centroid` in frame fractions |

---

## 7. Boundaries

**Covered:** device discovery by USB vendor; pan/tilt/zoom in degrees with
measured sign correction; the V4L2 image pipeline; MJPG/YUYV capture with owned
read-only frames; failure-as-data observations; exposure diagnostics.

**Not covered:** OBSBOT AI auto-framing, gesture control, target tracking and
beauty/HDR modes — those live in the vendor SDK's UVC extension units, not in
standard V4L2, and are unavailable on the Tiny 4K anyway. No depth, no
calibration/intrinsics, no multi-camera sync, no `v4l2loopback` fan-out. Frame
timestamps come from the host at `read()` time, not from a hardware capture
clock, so they carry USB and buffering latency and are unsuitable as a
precision sync source.
