# driver-obsbot

<!-- WHY a card (Zach, 2026-12-11: "really slim it down... most of the stuff should be in the documentation"; picked
proposal "A · Card"): the README is the cover page — hero, what it is, quick start, built on, used by. Everything else
(scope, docs map, decisions) lives in docs/. The hero is the first gallery example's first figure,
copied to docs/assets/hero.png on every docs build (tools/mkdocs_hooks/hero.py). The docs home includes the marked
sections verbatim (pymdownx.snippets), so they are written once. Headings are the package standard: keep them. -->

![driver-obsbot: the first gallery example's result](docs/assets/hero.png)

<!-- --8<-- [start:overview] -->
**OBSBOT PTZ webcam driver: V4L2 controls and frames in, the same API on the real camera and its twin**

The OBSBOT Tiny 4K's real driver and its **firmware twin** behind one API: a generic conf_get/conf_set over the V4L2 controls that the twin accepts, rejects, clamps and quantises as the camera's firmware does (a pure `step` over frozen data; the physics under it is robot_models' models, reached only through robot_models' inner contracts: each gimbal axis's `JointModel` behind `JOINT_MODEL`, the `PinholeCameraModel` and its `Scene` behind `CAMERA_MODEL`), robot_models' CAMERA_RGB part outside (`ObsbotPart`), robot_msgs messages in and out, transport-agnostic discovery, its own RobotDx plugin, and the dora-rs wrapper (service, protocol obsbot-net/1, gateway, CLI, status) around it.

📖 **[Docs](https://zacharyyamaoka.github.io/driver_obsbot/)** · [Gallery](https://zacharyyamaoka.github.io/driver_obsbot/gallery/) · [API](https://zacharyyamaoka.github.io/driver_obsbot/reference/) · [Decisions](https://zacharyyamaoka.github.io/driver_obsbot/peps/)
<!-- --8<-- [end:overview] -->

## Quick start

<!-- --8<-- [start:quickstart] -->
```bash
pip install "driver-obsbot @ git+https://github.com/zacharyyamaoka/driver_obsbot"
```

No hardware needed: the firmware twin answers as the camera's firmware does.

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

## Built on

<!-- --8<-- [start:built-on] -->
<!-- package-graph:built-on — generated from package.toml by tools/package_graph.py; edit package.toml -->
| Part | Kind | Used for |
|---|---|---|
| [uvcvideo (Linux V4L2)](https://www.kernel.org/doc/html/latest/userspace-api/media/v4l/vidioc-queryctrl.html) | stock | the camera's control plane, through fcntl.ioctl |
| [opencv-python](https://github.com/opencv/opencv-python) | stock | frames (V4L2 capture) and JPEG encoding |
| [dora-rs](https://github.com/dora-rs/dora) | stock | the always-on network node (0.5.0 exactly) |
| [robot-msgs](https://github.com/zacharyyamaoka/robot_msgs) | ours | DeviceAddress (discovery), CameraSettings and Image (the camera/rgb contract's messages) |
| [robot-models-lib](https://github.com/zacharyyamaoka/robot_models) | ours | the firmware twin's physics (PinholeCameraModel, Scene, JointModel) behind its inner contracts |
| [like_keras](https://github.com/zacharyyamaoka/like_keras) | ours | rung D3 (dev/docs only): the OBSBOT part as a like_keras component |
| [v4l-utils (v4l2-ctl, qv4l2)](https://git.linuxtv.org/v4l-utils.git) | stock | the vendor-only checks (D0, D1) and the RobotDx console window |
| [robot-drivers](https://github.com/zacharyyamaoka/robot_drivers) | ours | the part outsides (CAMERA_RGB) and the shared driver contract, since robot_models PEP 0014 |
| [robot-components](https://github.com/zacharyyamaoka/robot_components) | ours | rung D3 (dev/docs only): the part inside its typed component on the standard robot ports |
<!-- /package-graph:built-on -->
<!-- --8<-- [end:built-on] -->

## Used by

<!-- --8<-- [start:used-by] -->
<!-- package-graph:used-by — generated from the other packages' built_on and pyproject dependencies by tools/package_graph.py; never hand-edit -->
_No package under the scanned roots depends on this one yet._
<!-- /package-graph:used-by -->
<!-- --8<-- [end:used-by] -->

MIT
