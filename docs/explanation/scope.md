# Scope

What this package does, and what it leaves to others. Moved here from the README (Zach, 2026-12-11: "really slim it
down... most of the stuff should be in the documentation"); the docs home includes the marked section.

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
