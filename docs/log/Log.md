# Log — `obsbot_ptz_camera`

How each claim in [DATASHEET.md](https://github.com/zacharyyamaoka/driver_obsbot/blob/main/DATASHEET.md) was established. Every number
here came from running something against the hardware, not from a datasheet or
a search result.

---

## 2026-07-28 — Package created

Hardware: OBSBOT Tiny 4K, USB `3564:fef4` (Remo Tech Co., Ltd.), serial
`RMOWTHF8091LRU`, firmware 1.2.5.4, on Ubuntu 24.04.3 / kernel 6.8.

### Why not the vendor SDK

The starting point was [aaronsb/obsbot-camera-control](https://github.com/aaronsb/obsbot-camera-control),
a Qt6 GUI wrapping OBSBOT's C++ SDK. It builds and runs (see the vault daily log
for 2026-07-28), and it does control the Tiny 4K despite upstream listing that
model as only partially supported.

But `v4l2-ctl --list-ctrls` showed the camera already exposes `pan_absolute`,
`tilt_absolute` and `zoom_absolute` as **standard V4L2 controls**. That makes
the whole PTZ surface reachable with `fcntl.ioctl` and no third-party code at
all — no C++ SDK, no Qt, no 25 MB `libdev.so`, no RPATH pinned to a clone
directory. Hence this package.

The vendor SDK still owns things V4L2 does not expose: AI auto-framing, gesture
control, target tracking, beauty/HDR modes. Those are UVC extension units.

### ioctl codes and struct layouts

Derived with the kernel's `_IOC` macro, then checked against the device:

| request | code | struct | size |
|---|---|---|---|
| `VIDIOC_G_CTRL` | `0xC008561B` | `v4l2_control` | 8 |
| `VIDIOC_S_CTRL` | `0xC008561C` | `v4l2_control` | 8 |
| `VIDIOC_QUERYCTRL` | `0xC0445624` | `v4l2_queryctrl` | 68 |
| `VIDIOC_QUERYCAP` | computed | `v4l2_capability` | 104 |

A write round-trip confirmed the codes do real work: `pan_absolute` −122400 →
−118800 → restored.

### Ranges read from the device

```text
brightness     value=100  min=0       max=100     step=1     default=50
contrast       value=100  min=0       max=100     step=1     default=50
saturation     value=100  min=0       max=100     step=1     default=50
gain           value=12   min=1       max=48      step=1     default=1
pan_absolute   value=...  min=-468000 max=468000  step=3600  default=0
tilt_absolute  value=...  min=-324000 max=324000  step=7200  default=0
zoom_absolute  value=43   min=0       max=100     step=1     default=0
```

Pan/tilt are arc-seconds: 3600 arc-seconds = 1°, so ±468000 = ±130° pan in 1°
steps and ±324000 = ±90° tilt in 2° steps. Degrees became the boundary unit;
the arc-second encoding stays inside `v4l2.py`.

### Finding 1 — the camera was shipping blown-out frames

Note the first three values above: **brightness, contrast and saturation all
railed at 100** against defaults of 50. Captured frames were violently
over-saturated with crushed texture.

The state lived in the **camera's own firmware**. No
`~/.config/obsbot-control/settings.conf` existed, so nothing on disk recorded
it and nothing on disk could reset it. It therefore affected every application
on the machine, and predated any software installed that day.

Reset with `v4l2-ctl --set-ctrl=brightness=50,contrast=50,saturation=50,gain=1`.
The before/after is dramatic. Since it survives unplug, `ObsbotPtzCamera.open()`
writes `ImageControls.neutral()` on **every** open rather than trusting the
camera's memory, and `CameraFrame.clipped_fraction` exists as the cheap
detector if it drifts again.

### Finding 2 — two nodes, one camera

`/dev/video2` and `/dev/video3` both report `"OBSBOT Tiny 4K: OBSBOT Tiny 4K"`.
Only `video2` is a capture node. Name matching alone picks the wrong one half
the time, so discovery asks `VIDIOC_QUERYCAP` and checks
`V4L2_CAP_VIDEO_CAPTURE` on `device_caps`. Confirmed: `video2` → capture,
`video3` → not.

Device numbering is not stable either — this machine also carries a Logitech
C920e (`video0/1`) and an Intel RealSense (`video4`–`video9`), so an unplug or
reboot renumbers things. Discovery is by USB vendor at open time.

### Finding 3 — control and video do not contend

Held `/dev/video2` open in OpenCV at 1920×1080 MJPG while running `obsbot-cli`.
All four control commands succeeded and the stream continued: **65 frames in
2.0 s = 32.5 fps**. Control rides UVC control transfers; video rides the
isochronous endpoint.

The converse is not true: **only one process may stream**. Later in the session
an `obsbot-gui` instance on display `:1` held the streaming interface and
`ObsbotPtzCamera.open()` correctly failed with a message naming `lsof`.

### Finding 4 — pan is inverted; tilt is not

Reported symptom: "when I go left it goes right."

Measured by phase correlation between frames captured before and after a
commanded move, repeated at two resolutions:

| commanded (raw UVC) | shift @720p | shift @1080p | response | ⇒ aimed |
|---|---|---|---|---|
| `pan_absolute` +20° | +281 px right | +426 px right | 0.109 / 0.08 | left |
| `pan_absolute` −20° | −275 px left | −412 px left | 0.102 / 0.047 | right |
| `tilt_absolute` +15° | +224 px down | +335 px down | 0.221 / 0.13 | up |
| `tilt_absolute` −15° | −192 px up | −287 px up | 0.195 / 0.14 | down |

A camera rotating left makes scene content slide right. So positive raw pan is
a **leftward** aim — backwards from intuition, and the reason OBSBOT's own
application ships an "Invert controls" checkbox. Tilt needed no correction.

Encoded as `PAN_SIGN = -1` / `TILT_SIGN = +1`, and confirmed visually: at
3840×2160@30, commanding −30° / 0° / +30° produced left / centre / right views.

### Finding 5 — "PTZ stops working at high frame rate" did not reproduce

Reported symptom: controls stop working when streaming at higher frame rates.
The device is USB 2.0 (480 Mbps, `bcdUSB 2.10`), so bandwidth starvation of
endpoint-0 control transfers was the obvious hypothesis.

**It is wrong.** 25 pan round trips per capture mode:

| mode | fps | ok | failed | median | max |
|---|---|---|---|---|---|
| no stream | — | 25/25 | 0 | 4.0 ms | 7 ms |
| 640×360@30 | 32.0 | 25/25 | 0 | 4.0 ms | 6 ms |
| 1280×720@30 | 32.5 | 25/25 | 0 | 4.0 ms | 14 ms |
| 1920×1080@30 | 32.0 | 25/25 | 0 | 6.0 ms | 9 ms |
| 1920×1080@60 | 62.0 | 25/25 | 0 | 6.0 ms | 12 ms |
| 3840×2160@30 | 31.5 | 25/25 | 0 | 6.0 ms | 18 ms |

Stream health was also clean everywhere — 3 s per mode, **zero duplicated
frames, zero decode failures**, 4K30 at 30.0 fps and 1080p60 at 59.7 fps. A 4K
frame inspected directly was sharp and correctly exposed. `journalctl -k` showed
no `uvcvideo` errors for bus `1-3`.

Optical-motion phase correlation *did* return low confidence at 1080p60 and
4K30 (response 0.001–0.07 vs 0.10–0.22 at 720p), but the direct visual check at
4K30 showed the gimbal reaching every commanded angle with the view plainly
changing. The low response is a measurement artifact of very large pixel shifts,
not a control failure.

**Conclusion:** not reproducible through the V4L2 path. Remaining suspects are
the vendor SDK path, or the camera's AI auto-framing re-aiming the gimbal and
fighting manual commands (`obsbot-cli` disables it via `cameraSetMediaModeU 0`).
Left open — needs a repro through whichever path showed the symptom.

### Verification

- Suite: **39 passed** before the sign change; re-run after.
- GUI driven on an isolated Xvfb `:99` display and screenshotted; never touched
  the live `:1` session.
- Agent interface exercised: `status`, `look right --degrees 30`, `zoom in`,
  `compare --seconds 3`, `center` — all returned `ok: true` with images.

---

## 2026-11-12 — Live viewer (`obsbot-viewer`) and the lens model

Asked for "a little RealSense-like viewer where I can see the stream and control
the zoom and PTZ with a little widget". Built on Dear PyGui (Dear ImGui, the
RealSense Viewer's own toolkit) behind a new `[viewer]` extra; the control plane
gained `menu_items()` (`VIDIOC_QUERYMENU`, matches `v4l2-ctl -L`) and
`ControlDescriptor.control_type`; the camera gained a public `control_plane`.

### Lens model

Phase correlation of ±4° moves at zoom 0/25/50/75/100 (1280×720): pixels per
degree are linear in zoom. Fit: f = 790.7 px at zoom 0 (1280 wide), magnification
1 + 0.02883·zoom → 85.8° diagonal, against OBSBOT's 86°. Pan and tilt at one
zoom disagree by up to 5 % (93.3 vs 98.1 px at zoom 25), so the per-axis
tolerance is 4 %. Click-to-aim verified at zoom 40 by optical flow; a 15 %
focal error turns that test red.

### Bugs found by driving the real window (all fixed, each with a red-first test)

1. **A hidden pad still steered the camera.** With the PTZ section collapsed,
   a click on the Image header landed on the pad's stale rect and aimed to
   pan −63°, tilt +72°. Cause: `is_item_shown` is the config flag; the hit test
   now uses `is_item_visible` (rendered last frame). Same path covered the folded
   panel over the stream.
2. **The Image controls killed the control thread.** Dear PyGui passes as many
   positional args as a callback declares, so `lambda _s, value, n=name` got
   `user_data=None` as `n`; `set(None, …)` raised `KeyError`, the uncaught
   exception ended the control thread, and every later PTZ command was dropped
   while the UI looked alive. Now `user_data=name`, and the thread catches and
   reports everything.
3. **Callbacks raced the frame loop.** Dear PyGui runs callbacks on its own
   thread by default; the jog measured half its set speed (30° in 2 s at 30°/s).
   `manual_callback_management` runs them on the main thread → 60° in 2 s.
4. **Ctrl+B / Ctrl+Q missed.** A key-press callback runs a frame late, after a
   quick Ctrl has been released. Shortcuts are now polled from Dear ImGui's
   per-frame state, which replays fast chords one change per frame. xdotool's
   instantaneous `key ctrl+b` still misses ~1 in 6 on Xvfb; human-style held
   chords 9/9, so the tests hold modifiers.

### Unexplained: zoom jumped to 100 twice

Twice the camera reported `zoom_absolute = 100` with no zoom input — once
between two viewer runs, once within 7 s of a fresh launch. With every viewer
zoom call traced, four repeats stayed at 0 and the viewer issued no zoom. No
other process held the device at the time. Suspects: another process on the
shared control plane, or the camera's own gesture/AI behaviour. The viewer
polls the pose, so it always shows the truth either way.

### Verification

- Suite: **68 passed** (camera attached, Xvfb + xdotool).
- `docs/record_viewer_journey.py`: real X input on a private Xvfb, pose read
  back through `v4l2-ctl` at every step; captures in
  `~/bam_ws/reports/media/obsbot-viewer-2026-11-12/`.

## 2026-11-13 — RealSense layout, several cameras, microphone, Robot DX

Zach's asks in one session: sliders that follow a pad drag and a target-vs-now
box; a settings page with the zoom direction; "copy the layout of real sense
almost exactly" with several OBSBOTs at once; `H` for home (0, 0, 0); the mic
if the camera has one; click-and-drag the picture to pan/tilt with its
direction a setting; and Robot DX detecting the camera and offering the viewer.

- **Layout** copied from his RealSense Viewer screenshots: Add Source (N
  available) with the `Name (USBx.y) S/N …` list, a card per camera (Snapshot ·
  Home · Info · More, Preset, switchable modules), tiled streams, ⚙ Settings.
  The Preset row holds saved pan/tilt/zoom views: V4L2 exposes no visual presets.
- **Camera identity.** The Tiny 4K reports no USB serial (sysfs `serial` is
  empty), so a camera is keyed by its USB port, exactly as RealSense names its
  platform cameras ("S/N 1-1-6").
- **Microphone, no speaker.** ALSA card `O4K` is capture-only; PipeWire node
  `alsa_input.usb-Remo_Tech_Co.__Ltd._OBSBOT_Tiny_4K-02.analog-stereo`, stereo
  48 kHz. Room level −28…−33 dBFS RMS. `wpctl` volume is software-only here.
- **PTZ without the stream.** While Zach's own viewer held `/dev/video14`, a
  second instance could not stream and therefore could not steer at all.
  `ObsbotPtzCamera.open_controls()` now opens the control plane alone, the
  session falls back to it, and the holder is named ("obsbot-viewer (pid …)").
- **Target model.** The old 0.4 s "pause slider sync" snapped the sliders back
  before a long move finished; a commanded aim is now a target until the camera
  is within one gimbal step of it (whole-step slack: the driver may round a
  fractional target either way).

### Dear PyGui facts found the hard way

- A button placed over a drawlist with `pos=` never receives the click (the
  drawlist claims it); the toolbar is now its own strip.
- Child windows report neither `visible` nor `rect_min`; `is_item_visible()`
  raises `KeyError` on them. Hit tests use their `hovered` state instead.

### Verification

See the 2026-11-13 section of the report; tests click controls by name through
`OBSBOT_VIEWER_LAYOUT_DUMP`.

## 2026-11-13 (later) — the "mystery" zoom jumps, mount, recorder tap

- **Root cause of zoom → 100:** `dpg.mvKey_Plus` is the legacy key code 61, which
  Dear PyGui 2.x answers from uninitialised state — a probe read it "pressed and
  held" from frame 0 with no key touched. The viewer's "+" shortcut fired every
  frame. Fixed with ImGuiKey_Equal (602); a test rejects any key outside 512..666.
  Tracing hid it (timing), and a camera at zoom 100 before the run made it repeat.
- **Upside down on the rig:** the Tiny 4K flips its own picture but not its gimbal
  axes: +6° pan slid the picture right (+83 px), +6° tilt up (−85 px). The mount
  is two parts (picture turn, controls matrix) for that reason; Detect measures it.
- **Shared camera:** the rig session takes snapshots with `obsbot-agent`; real
  tests are now opt-in, and frames are shared through the recorder's tap.

## 2026-12-03 — EMEET PIXY in the same viewer

Zach plugged in an EMEET PIXY and asked for both cameras in one RealSense-style
viewer. It is plain UVC: `pan_absolute` ±540000 (±150°, 1° steps), `tilt_absolute`
±324000 (±90°), `zoom_absolute` 100–150, MJPG up to 3840x2160@30, a USB serial
(`A260306000500384`), and a microphone the existing pairing finds.

### Measured (1280x720, phase correlation, responses 0.36–0.77)

| zoom | pan px/deg | tilt px/deg |
|---|---|---|
| 100 | 16.45 | 20.0 |
| 125 | 19.75 | 23.95 |
| 150 | 24.5 | 29.9 |

- **Pan sign:** raw +3° slid the picture +49 px right → raw positive aims LEFT,
  same as the OBSBOT (`pan_sign = -1`). Tilt raw + aims up.
- **Per-axis scale:** tilt/pan = 1.22 at every zoom, so it is the gimbal's
  degree scale per axis, not the optics. The lens model now carries `fx`, `fy`.
- **Zoom:** ×1.20 at 125, ×1.49 at 150; one slope through (100, 1) = 0.00944/step.
- **Through the API:** `move_to(pan_deg=+8)` slid the scene −129 px (aimed right);
  the lens model reads that back as +7.8°.

### Changes

`models.py` (registry: OBSBOT, EMEET PIXY); `find_ptz_cameras()` for the viewer
while `find_obsbot_cameras()` stays OBSBOT-only (the dora node, agent and
recorder tap take its first entry); per-model signs in the driver; neutral image
controls = the camera's own driver defaults (OBSBOT unchanged); optics take a
`lens`; viewer title "PTZ Camera Viewer", `ptz-viewer` alias, Home = widest zoom.

### Bugs found by driving the real window

1. **Scroll zoom did nothing on the PIXY.** `step_zoom` clamped to a fixed 0..100
   and the idle target zoom stayed 0 while the card's pad was off screen (the
   PIXY card sits below the fold), so six notches computed 30 → clamped to 100.
   Now percent-of-range steps clamped to the driver's limits, and the idle
   target follows the camera even when the pad is hidden. Red-first test:
   `test_scroll_zoom_moves_a_pixy_whose_zoom_starts_at_100` (red: 100 ≠ 115).

### Verification

- Suite 214 passed (the Xvfb window suite was not run: it drives the OBSBOT, and
  the rig's lift-drop experiment was recording it every ~8 min).
- Real viewer on a private Xvfb, pose read back with `v4l2-ctl`: PIXY
  double-click right/up → +17°/+9° (lens predicts 17.2°/8.9°); PIXY scroll ×6
  → zoom 112; OBSBOT hold ← → −46°; H homes both.

## Open threads

- **Reproduce Finding 5** through the path that showed it, and check whether AI
  auto-framing is the cause.
- **`v4l2loopback` fan-out** would let a robotics consumer and a human preview
  share one stream. Needs `sudo apt install v4l2loopback-dkms`.
- **No intrinsics.** Pan/tilt degrees are open-loop gimbal readings, not a
  calibrated camera pose. Anything doing visual servoing or hand-eye work needs
  a calibration step this package does not provide.
- **Timestamps are host-side.** `sample_time_s` is taken at `read()` and carries
  USB and buffering latency; unsuitable as a precision sync source.
