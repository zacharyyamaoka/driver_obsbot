---
type: decision
id: "0003"
title: "The twin is a firmware twin: a pure step over frozen data, physics behind a plug, the contract is data types"
package: driver_obsbot
status: accepted
date: 2026-12-10
decided_by: Zach (the names, the plug's owner, functional style); agent (driver_obsbot lane) the shape
supersedes:
superseded_by:
related: ["[[0002-the-twin-is-the-real-driver-with-only|0002]]", "[[Decisions/robotparts/0008-part-model-driver|robotparts 0008]]", "[[Decisions/robot_models/0008-a-twin-copies-software-a-model-approximates-physics|robot_models 0008]]", "[[Decisions/robot_models/0011-the-inner-seam-between-a-firmware-twin-and|robot_models 0011]]"]
tags: [decision]
---

# 0003 · The twin is a firmware twin: a pure step over frozen data, physics behind a plug, the contract is data types

## Context
Zach, 2026-12-10: "agreed its a firmware twin thats the precise name for this"; the physics behind a twin
"belongs to robot models not sim2real"; "we want to follow like functional programming so really the contract
than is just like the data types that the driver needs to accept and produce?" (yes). After 0002 the twin answered
ioctls by mutating a shared device object, with the gimbal's slew and the synthetic scene inside the same class.

## Options
- **Keep the mutable device, rename only.** Cheapest; the twin's rules stay untestable without the ioctl structs
  and the physics stays tangled with the firmware.
- **Move the slew/scene into robot_models now.** Right home, but robot_models has no gimbal or camera-scene model
  and this lane may not write there (only the moteus lane does, this pass).
- **Pure core + plug (chosen).** `firmware_twin.step(FirmwareState, Command, dt) -> (FirmwareState, Reply)` over
  frozen dataclasses (`QueryControl` / `GetControl` / `SetControl` / `QueryMenu` -> `ControlInfo` / `ControlValue` /
  `MenuEntry` / `Fault`); `TwinControlPlane._ioctl` only decodes, steps and encodes (0002 still holds above it);
  the plug was `plant.GimbalPlant` / `plant.SceneRenderer` with `SlewingGimbal` / `TiledScene` as stand-ins
  marked "moves to robot_models" (until the amendment below: the plug is now robot_models' models).

## Decision
`src/driver_obsbot/firmware_twin.py` (core, seam, `FirmwareTwin` camera); the physics under it is robot_models'
(amendment below; `plant.py` is gone). The camera/rgb contract's messages are robot_msgs' (`CameraSettings`, `Image`; `msgs.py` converts, pure);
devices are robot_msgs `DeviceAddress` (`devices.py`). Backend `"firmware_twin"`; `"twin"`, `ObsbotPtzCameraTwin`
and `driver_obsbot.twin` stay as aliases.

## Consequences
- The firmware's rules are testable as data in, data out (`tests/test_firmware_twin.py`), and a recorded real
  session replays through the same `step` (`replay.py`, D2), physics not compared.
- PTZ values are stored raw (device arc-seconds, device sign); degrees exist only at `commanded_pose` and above.
- robot_msgs is now a runtime dependency (and with it numpy, Python >= 3.11); `import driver_obsbot` and
  `driver_obsbot.net` stay light (lazy).
- ~~When robot_models grows a gimbal plant and a scene, they plug in with `set_plant` / `set_scene` and the
  stand-ins go.~~ Done 2026-12-10, below.

## Amendment 2026-12-10: plant -> model (robot_models PEP 0008)

Zach, 2026-12-10: "a twin copies software, a model approximates physics." robot_models 0.6.0 (88a7931) has the models,
so the plug is theirs and the word "plant" goes:

- **Optics: `model=`**, a robot_models `PinholeCameraModel` (`FirmwareTwin(model=...)`, `set_model`). Default: the
  family's measured lens (`optics.pinhole_model`: f = 790.7 px at 1280 wide). `optics.py` keeps only what is the
  OBSBOT's own: the measured focal length and the digital zoom, which is a crop the firmware makes
  (`optics.zoomed`), so the twin applies it to the model it was given.
- **What is in front of the lens: `scene=`**, a robot_models `Scene` (`set_scene`). Default `IdealScene` (the test card;
  fixed in the world since robot_models 0.7.0, so the picture pans and tilts across it; it was fixed to the lens on
  0.6.0); `MujocoScene(world, camera)` sees a world, and the gimbal's pose aims it
  (`firmware_twin.gimbal_camera_pose`: pan about the optical y axis, then tilt about x). The MJCF camera is the
  OBSBOT's home optical frame.
- **The gimbal's axes: robot_models `JointModel`s** (`GimbalJoints(pan, tilt)`, `set_gimbal_joints`; default
  `RigidJointModel`). What was `SlewingGimbal` splits along the rule: the slewing setpoint (`slew_toward`, 120 deg/s)
  and the position loop (`position_loop_torque`, a deadbeat law tuned for `LOOP_INERTIA_KG_M2` = robot_models' default
  inertia; the Tiny 4K's loop is not measured) are firmware; the axis they push torque into is a model. On the default
  rigid joint the gimbal moves exactly as before; a frictional or heavier joint shows its lag.
- **Exposure:** the twin develops the model's ideal pixels with the exposure the firmware integrates with
  (`sensor_settings`: manual `exposure_time_absolute`, or an auto-exposure stand-in at the model's full scale; gain 0 dB,
  the device's 1..48 gain has no measured dB scale).
- **`models.py` -> `families.py`** (`PtzModel` -> `CameraFamily`, `MODELS` -> `FAMILIES`, `model_for` -> `family_for`,
  `model_of_device` -> `family_of_device`): "model" now means a physics model; the OBSBOT Tiny 4K and the EMEET PIXY
  are product families. The old module and names still import. The camera's `model` property (the family) keeps its
  name: it is the real driver's public API, borrowed by the twin, so the twin's plugged optics are `camera_model`.
- ~~Lost and said: with the default `IdealScene` the picture no longer moves with the gimbal (the old `TiledScene` did);
  a scene that moves needs `MujocoScene` (or a pose-aware synthetic scene in robot_models, not here by the rule).
  A frame costs ~40 ms at 1920x1080 on the twin (robot_models' render; was ~18 ms), ~2 ms at 640x360.~~ True on
  robot_models 0.6.0 only; see the current state below.

### Current state (2026-12-10, robot_models 0.7.1 @ a9261c6)

- The plugs are as above: `model=` (`PinholeCameraModel`), `scene=` (`Scene`), a `JointModel` per gimbal axis.
- robot_models 0.7.0 (85069a7) made `IdealScene` world-fixed, so the default twin picture follows the gimbal again
  (`tests/test_physics_plugs.py` checks the centre pixel against the lens geometry at 4 pan / tilt poses); a turned
  card cost up to 3x a home one there (1920x1080 ~150 ms vs ~52 ms).
- robot_models 0.7.1 (a9261c6) builds the turned card from one vector per row and column and caches the ray grid; a
  twin frame (`tools/bench_twin_frame.py`, CPU ms, load ~52) is now 7 / 8 ms at 640x360 home / panned, 23 / 26 ms at
  1280x720 and 54 / 60 ms at 1920x1080. The twin keeps 30 fps up to 720p, not at full HD; at 1080p ~28 ms is the
  render and ~19 ms this twin's float -> BGR bytes (`render_pixels`). Full table: README, "The twin's frame time".

## Amendment 2026-12-10 (later): the plugs are reached through inner contracts (robot_models PEP 0011)

Zach, 2026-12-10: "can you please show be the interface between the firmware twin and the robot models? I feel that is
basically should just be standard robot_msgs and like another control. just like there is the contract between the
outside world and the model there is a contract between the driver and the physics model. That allows us to just
switch in and out the model and the driver doesn't care". robot_models 0.8.0 (3f119ae) made that seam two robot_msgs
`Contract`s; the twin now holds its plugs only through them (driver_obsbot on robot_models 0.8.0, robot_msgs 0.32.0):

- **Each gimbal axis is a `JOINT_MODEL` part** (`firmware_twin.axis_part` = `joint_model_part(joint, name="pan" |
  "tilt")`; the plugs `GimbalJoints` / `set_gimbal_joints` are unchanged and also take a part built outside the twin,
  used as is). The firmware's loop now runs in **fixed ticks of the part's `period_s`** (1 ms by default, a MuJoCo
  joint's world timestep), each tick the slew plus one effort push per axis; time short of a tick waits for the next
  frame. It was one step of whatever gap passed between two frames. Both axes must share one clock (one loop), else
  `ValueError`. The pose is read back as robot_msgs `JointState`s once a frame (`_Device.pose`, `gimbal_state()`).
  WHY the part's float fast path (`part.step`) inside the tick loop and not `command` + `read`: the same tick without
  two messages (~8.5 us each, robot_models' bench), the path PEP 0011 names for twin loops. A gimbal at an exact fixed
  point stops ticking early (not on a MuJoCo joint, whose ticks step the shared world).
- **The optics are a `CAMERA_MODEL` part** (`firmware_twin.optics_part` = `camera_model_part(optics, scene,
  name="obsbot")`; `set_model` / `set_scene` unchanged). Each frame the firmware commands a `CameraCommand` (the
  exposure `sensor_settings` picks, the gimbal's optical-frame pose) and reads an `RgbdFrame`; the digital zoom reaches
  the model as new optics (`configure(CameraInfo)`, only when the zoomed lens changes); the firmware quantises the
  32FC3 colour to BGR bytes in float32 (`bgr_bytes`), which reads robot_models' ramp back byte for byte.
- **Both seams are declared to robot_models' rulers:** `SPEC.inner` (CAMERA_MODEL, with a named refusal: an
  equidistant lens) and `GIMBAL_SPEC` (the same driver, `inner` = one axis on JOINT_MODEL), because a `DriverSpec`
  names one inner seam and this twin pushes on two. Conformance and the ignoring-model mutants are green on both.
- Lost and said: the auto-exposure stand-in still reads the plugged optics' `exposure_response` (physics knowledge the
  firmware would measure from the picture on a real camera); a frame costs 0-11 % more than the pre-seam render
  (README, "The twin's frame time"); a gimbal whose model keeps moving at rest (gravity, an oscillating rung) ticks
  every 1 ms of an idle gap on the next frame.

## Amendment 2026-12-10 (latest): no gimbal type; the optics take two ports (robot_models PEP 0013 step 2)

Zach, 2026-12-10, on the inner contract: "a plain function or callable, something going in and something coming out",
stepped (we drive `dt`) or free-running (its own clock). robot_models 0.9.0 (241e248) read `JOINT_MODEL` and
`CAMERA_MODEL` off two signatures, `joint_model(command, /, *, dt_s, physics) -> JointState` and
`camera_model(settings, pose, /, *, dt_s, optics) -> RgbdFrame`, and deprecated robot_msgs `CameraCommand` (robot_msgs
0.34.0, c55e861). PEP 0013 step 2 says what that means here: "a PTZ camera is two ordinary joint models plus a
kinematics function to the lens Pose". driver_obsbot on robot_models 0.9.0, robot_msgs 0.34.0:

- **`GimbalJoints` goes.** The device holds two joint models, `pan_joint` and `tilt_joint`, plugged by axis:
  `set_gimbal_joints(pan=..., tilt=...)` (an axis left out keeps what is plugged). Each is a robot_models `JointModel`,
  a `JOINT_MODEL` part, or a stepped callable with the `joint_model` signature (`SteppedRigidJoint`, or any class that
  `conforms`), which the loop pushes through robot_models' `InnerModel` (`firmware_twin.SteppedJointAxis`: one effort
  `JointCommand` in, the `JointState` it returns read back, every 1 ms tick). `GimbalJoints(...)`,
  `set_gimbal_joints(GimbalJoints(...))` and `device.joints` still work with a `DeprecationWarning`.
- **The kinematics is a function**: `firmware_twin.lens_pose(home, pan_rad, tilt_rad) -> Pose | None` (pan about the
  optical y axis, then tilt about the turned x); `gimbal_camera_pose(home, GimbalPose)` is it with degrees.
- **The optics get two ports**: `frame_command` returns `FrameCommand(settings, pose)` (a named pair, `CameraSettings`
  and the lens `Pose` or None) and the twin calls `part.command(settings, pose)`; no `CameraCommand` anywhere (the
  network protocol's `net.protocol.CameraCommand` is a different class, its JSON, unchanged).
- **A free-running joint is refused** (`TypeError`, with the reason): the gimbal's position loop is the firmware's,
  closed once a tick on the joint's state; a joint on its own clock would hold one torque across ticks the loop never
  saw. Plug the stepped model it runs instead.
- Kept: the default axes are still `JOINT_MODEL` parts over `RigidJointModel` on the float fast path (`part.step`), so
  the frame time holds (A/B of the old and new tree on the same robot_models 0.9.0 env, two rounds, load ~25: within the
  run-to-run spread, 640x360 2.9-4.6 ms, 1280x720 13-18 ms, 1920x1080 34-47 ms CPU; README, "The twin's frame time").
  A stepped axis costs ~15 us CPU a tick for both axes, ~5 us on the default parts (two messages a tick); the pictures
  match pixel for pixel (`tests/test_gimbal_joint_models.py`).
