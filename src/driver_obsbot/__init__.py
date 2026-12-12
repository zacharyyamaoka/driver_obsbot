"""driver_obsbot: the OBSBOT PTZ webcam's driver, real and twin behind one API, plus its dora-rs wrapper.

robotparts PEP 0008 §3: one package per driver, the vendor stack pinned (here: the kernel's uvcvideo
V4L2 controls, OpenCV for frames), registered under the ``robotparts.drivers`` entry point as ``obsbot``.

Two planes that do not depend on each other:

* **Control** (:mod:`driver_obsbot.v4l2`) — standard library only.  Pan, tilt, zoom and the image
  pipeline over V4L2 ioctls; ``conf_get`` / ``conf_set`` reach every control by name.
* **Capture** (:mod:`driver_obsbot.camera`) — OpenCV, behind the ``[hardware]`` extra.

They are independent on the wire too: control commands land while another process streams video,
verified on a Tiny 4K at 1920x1080 MJPG / 32.5 fps.

``import driver_obsbot`` is standard-library only and imports nothing else until a name is used
(PEP 562). WHY lazy: :mod:`driver_obsbot.net` (protocol, gateway, CLI) must import on a machine with
no V4L2 (the Windows camera box, ``python -m driver_obsbot.net``), and the eager imports of the bam_ws
package needed ``fcntl``; there they were split into a second top-level package (obsbot_net) instead.
"""

from __future__ import annotations

import importlib
from typing import Any

__version__ = "0.1.0"

#: public name -> the module that defines it
_EXPORTS: dict[str, str] = {
    "ObsbotConfig": "config",
    "make_camera": "config",
    "BACKENDS": "config",
    "DEFAULT_WARMUP_FRAMES": "camera",
    "ObsbotPtzCamera": "camera",
    "OpenCvDependencyError": "camera",
    "BACKEND_ALIASES": "config",
    "FirmwareTwin": "firmware_twin",
    "ObsbotPtzCameraTwin": "firmware_twin",
    "reset_twins": "firmware_twin",
    "FirmwareState": "firmware_twin",
    "step": "firmware_twin",
    "power_up": "firmware_twin",
    "GimbalPose": "firmware_twin",
    "GimbalJoints": "firmware_twin",
    "ObsbotPart": "part",
    "from_device": "layout",
    "CameraFamily": "families",
    "MATCHES": "devices",
    "discover": "devices",
    "TINY_4K": "controls",
    "UNVERIFIED": "controls",
    "OBSBOT_VENDOR_ID": "discovery",
    "camera_key": "discovery",
    "find_obsbot_cameras": "discovery",
    "is_capture_node": "discovery",
    "resolve_device_path": "discovery",
    "CameraMount": "mount",
    "controls_from_shifts": "mount",
    "load_mounts": "mount",
    "mount_for": "mount",
    "save_mount": "mount",
    "ARCSECONDS_PER_DEGREE": "types",
    "CameraFrame": "types",
    "EncodedFrame": "types",
    "CameraObservation": "types",
    "CameraStatus": "types",
    "DeviceInfo": "types",
    "ImageControls": "types",
    "PixelFormat": "types",
    "PtzLimits": "types",
    "PtzState": "types",
    "CONTROL_IDS": "v4l2",
    "ControlDescriptor": "v4l2",
    "ControlUnavailableError": "v4l2",
    "V4l2ControlError": "v4l2",
    "V4l2ControlPlane": "v4l2",
}

__all__ = sorted(_EXPORTS)


def __getattr__(name: str) -> Any:
    module = _EXPORTS.get(name)
    if module is None:
        raise AttributeError(f"module 'driver_obsbot' has no attribute {name!r}")
    value = getattr(importlib.import_module(f".{module}", __name__), name)
    globals()[name] = value
    return value


def __dir__() -> list[str]:
    return sorted(set(globals()) | set(_EXPORTS))
