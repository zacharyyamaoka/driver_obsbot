# API: state, configuration, logs, utilities

Moved here from the README (Zach, 2026-12-11: "really slim it down... most of the stuff should be in the documentation"). The generated reference is on the [Reference](index.md) page.

Zach (2026-12-10): "each thing will have a state, and configuration, and logs and utilities".

## State

- `camera.ptz` (`PtzState`, degrees, positive pan aims right), `camera.limits`, `camera.observe()` / `read()`
  (`CameraFrame`; `msgs.image_from_frame` -> robot_msgs `Image`).
- Firmware twin: `firmware_twin.FirmwareState` (every control raw) and `step(state, command, dt) -> (state, reply)`;
  where the gimbal is, `firmware_twin.GimbalPose` (its two joints' positions and the digital zoom); where the lens
  looks, `firmware_twin.lens_pose(home, pan_rad, tilt_rad)`.
- The part outside: `ObsbotPart.read()` (robot_msgs `Image`, bgr8), `settings()`, `camera_info()` (the lens now,
  through the digital zoom), `status()` / `diagnostics()`.
- Devices: `driver_obsbot.MATCHES`, `driver_obsbot.discover()` (passive: sysfs + `~/.config/obsbot-net/where`).

## Configuration

- `ObsbotConfig` (frozen) -> `make_camera(config, backend="real" | "firmware_twin")`.
- `conf_get` / `conf_set` / `conf_table` / `conf_describe` / `conf_menu` by V4L2 name, raw units;
  `msgs.settings_from_controls` / `controls_from_settings` <-> robot_msgs `CameraSettings`.
- `ObsbotPart.configure(CameraSettings)`: refuses (ValueError, nothing written) what the camera would clamp, round or
  refuse as inactive, so what reads back is what was asked.
- The twin's physics plugs: `FirmwareTwin(model=..., scene=...)`, `firmware_twin.set_model` / `set_scene` /
  `set_gimbal_joints(pan=..., tilt=...)` (each a joint model; `GimbalJoints` is deprecated).

## Logs

- The network node's move log (`~/.local/share/obsbot-net/moves.jsonl`: every move, who, before/after) and its
  `status --json`; a recorded control session (`replay.Exchange` JSON lines) is the replayable log.
- RobotDx events (`ActionRefused`, `ActionCompleted`, `DeviceNotFound`) from the plugin.

## Utilities

- RobotDx plugin: `python -m driver_obsbot.diagnostics describe | diagnose | act` (console script
  `driver-obsbot-diagnostics`). Its `open_console` opens the standard V4L2 debugging window, `qv4l2 -d /dev/videoN`
  (else `guvcview`): OBSBOT ships no Linux app. It runs only behind RobotDx's `camera_free` gate and refuses
  `BusyHeldBy` while anything else holds the camera.
- `obsbot-net` (status, conf, moves), `tools/record_session.py` (D2 recordings).
