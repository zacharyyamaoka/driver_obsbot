"""The earlier module name of the OBSBOT's twin; everything here is :mod:`driver_obsbot.firmware_twin`.

Zach (2026-12-10): it is a *firmware twin* (it copies what runs on the camera), so the code moved to
``firmware_twin.py``. ``from driver_obsbot.twin import ObsbotPtzCameraTwin, reset_twins, twin_device, LIMITS`` keeps
working, for bam_ws, robotparts and the tests that predate the rename.
"""

from __future__ import annotations

from .firmware_twin import (  # noqa: F401 - re-exported under the earlier module name
    LIMITS,
    SLEW_DEG_PER_S,
    TWIN_DEVICE,
    ZOOM_PER_S,
    FirmwareTwin,
    ObsbotPtzCameraTwin,
    TwinControlPlane,
    _Device,
    reset_twins,
    set_gimbal_joints,
    set_model,
    set_scene,
    twin_device,
)

__all__ = ["LIMITS", "SLEW_DEG_PER_S", "TWIN_DEVICE", "ZOOM_PER_S", "FirmwareTwin", "ObsbotPtzCameraTwin",
           "TwinControlPlane", "reset_twins", "set_gimbal_joints", "set_model", "set_scene", "twin_device"]
