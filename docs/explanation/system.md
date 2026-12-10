# System

The parts and how data flows through them, at a glance. Drawn by hand: replace the placeholder below with this
package's real parts (what comes in, each stage, what comes out, and the packages it hands off to).

<!-- --8<-- [start:diagram] -->
```mermaid
flowchart LR
  cfg([ObsbotConfig]) --> cam[ObsbotPtzCamera / ObsbotPtzCameraTwin]
  cam --> plane[V4l2ControlPlane]
  plane -- real --> kernel[(uvcvideo ioctl, /dev/videoN)]
  plane -- twin --> table[(TwinControlPlane: controls.TINY_4K)]
  cam --> frames([CameraFrame])
  cam --> service[CameraService] --> node[dora obsbot_node] --> gw[obsbot_gateway] --> cli([obsbot-net CLI, LAN])
  part[(robotparts part.py: driver_config)] -.-> cfg
  table -- "JOINT_MODEL x2 (pan, tilt)" --> joints[(robot_models JointModel)]
  table -- "CAMERA_MODEL" --> optics[(robot_models PinholeCameraModel + Scene)]
  optics --> frames
```
<!-- --8<-- [end:diagram] -->

## The parts

| Part | Job | Code |
|---|---|---|
| control plane | every V4L2 control by name; the one ioctl seam | `src/driver_obsbot/v4l2.py` |
| control table + twin plane | the Tiny 4K's controls and the emulated uvcvideo device | `src/driver_obsbot/controls.py` |
| real camera | frames (OpenCV) + PTZ in degrees + conf | `src/driver_obsbot/camera.py` |
| twin camera | the same API on a simulated device | `src/driver_obsbot/twin.py` |
| config | `ObsbotConfig`, `make_camera` | `src/driver_obsbot/config.py` |
| service + dora node | `CameraService` (no dora), the thin node | `src/driver_obsbot/dora_node.py` |
| protocol, gateway, CLI | `obsbot-net/1`, stdlib only | `src/driver_obsbot/net/` |
| supervisor, dataflows | keep the dataflow running, never stop it | `dora/` |
