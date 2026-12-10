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
related: ["[[0002-the-twin-is-the-real-driver-with-only|0002]]", "[[Decisions/robotparts/0008-part-model-driver|robotparts 0008]]"]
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
  `plant.GimbalPlant` / `plant.SceneRenderer` are the plug, with `SlewingGimbal` / `TiledScene` as stand-ins
  marked "moves to robot_models".

## Decision
`src/driver_obsbot/firmware_twin.py` (core, seam, `FirmwareTwin` camera) and `src/driver_obsbot/plant.py` (the
plug). The camera/rgb contract's messages are robot_msgs' (`CameraSettings`, `Image`; `msgs.py` converts, pure);
devices are robot_msgs `DeviceAddress` (`devices.py`). Backend `"firmware_twin"`; `"twin"`, `ObsbotPtzCameraTwin`
and `driver_obsbot.twin` stay as aliases.

## Consequences
- The firmware's rules are testable as data in, data out (`tests/test_firmware_twin.py`), and a recorded real
  session replays through the same `step` (`replay.py`, D2), physics not compared.
- PTZ values are stored raw (device arc-seconds, device sign); degrees exist only at `commanded_pose` and above.
- robot_msgs is now a runtime dependency (and with it numpy, Python >= 3.11); `import driver_obsbot` and
  `driver_obsbot.net` stay light (lazy).
- When robot_models grows a gimbal plant and a scene, they plug in with `set_plant` / `set_scene` and the
  stand-ins go.
