"""The OBSBOT's vendor types <-> robot_msgs, as pure functions: the camera/rgb contract's standard messages.

Zach (2026-12-10): "the contract than is just like the data types that the driver needs to accept and produce".
robot_models' ``CAMERA_RGB`` contract names them (this package does not redefine them): settings are robot_msgs
``CameraSettings``, a read is a robot_msgs ``Image``. The vendor side is the V4L2 control values by name (raw device
units, ``conf_get`` / ``conf_set``) and the driver's :class:`~driver_obsbot.types.CameraFrame`.

Unit rules (robot_msgs ``CameraSettings``' docstring and the V4L2 spec):

- ``exposure_time`` s <-> ``exposure_time_absolute`` in 100 us units;
- ``auto_exposure`` True <-> menu 3 (aperture priority), False <-> 1 (manual): the two entries the Tiny 4K lists;
- ``auto_white_balance`` <-> ``white_balance_automatic``; ``white_balance`` K <-> ``white_balance_temperature_k``;
- ``focus`` <-> ``focus_absolute`` (unitless, camera specific); ``auto focus`` has no field: it rides in meta;
- ``gain`` stays None: the Tiny 4K's gain is 1..48 in device units with no measured dB scale. Every raw control
  value also rides in ``header.meta`` as ``v4l2.<name>`` (robot_msgs: "vendor knobs without a field here ride in
  header.meta"), so nothing is lost on the way out.

Needs robot_msgs (and numpy, through it).
"""

from __future__ import annotations

import time
from collections.abc import Mapping
from typing import Any

from robot_msgs.sensor import CameraSettings, Image
from robot_msgs.std import Header

from .types import CameraFrame, PtzState

#: robot_models.interfaces.CONTRACTS key of the contract this driver serves.
CONTRACT_KEY = "camera/rgb"
EXPOSURE_UNIT_S = 100e-6  # V4L2 exposure_time_absolute: 100 us per count
AUTO_EXPOSURE_ON, AUTO_EXPOSURE_OFF = 3, 1  # the Tiny 4K's menu: 1 Manual Mode, 3 Aperture Priority Mode


def settings_from_controls(controls: Mapping[str, int], *, frame_rate: float | None = None,
                           stamp: float = 0.0, frame_id: str = "") -> CameraSettings:
    """The robot_msgs settings for these raw control values (``conf_get`` names and units)."""

    def flag(name: str, on: int = 1) -> bool | None:
        return None if name not in controls else controls[name] == on

    exposure = controls.get("exposure_time_absolute")
    white_balance = controls.get("white_balance_temperature_k")
    focus = controls.get("focus_absolute")
    meta = {f"v4l2.{name}": str(int(value)) for name, value in sorted(controls.items())}
    return CameraSettings(
        exposure_time=None if exposure is None else exposure * EXPOSURE_UNIT_S,
        white_balance=None if white_balance is None else float(white_balance),
        auto_exposure=flag("auto_exposure", AUTO_EXPOSURE_ON),
        auto_white_balance=flag("white_balance_automatic"),
        focus=None if focus is None else float(focus),
        frame_rate=frame_rate,
        header=Header(stamp=stamp, frame_id=frame_id, meta=meta),
    )


def controls_from_settings(settings: CameraSettings) -> dict[str, int]:
    """The raw control writes for every field ``settings`` sets (None = leave alone). Pass the result to
    ``apply_controls`` / ``ObsbotConfig.controls``: masters are written first there, values are the device's call.

    ``focus_automatic_continuous`` is taken from ``header.meta`` (``v4l2.focus_automatic_continuous``) when present,
    since robot_msgs has no auto-focus field; other ``v4l2.*`` meta entries are descriptive and not written back."""

    controls: dict[str, int] = {}
    if settings.auto_exposure is not None:
        controls["auto_exposure"] = AUTO_EXPOSURE_ON if settings.auto_exposure else AUTO_EXPOSURE_OFF
    if settings.exposure_time is not None:
        controls["exposure_time_absolute"] = round(settings.exposure_time / EXPOSURE_UNIT_S)
    if settings.auto_white_balance is not None:
        controls["white_balance_automatic"] = int(settings.auto_white_balance)
    if settings.white_balance is not None:
        controls["white_balance_temperature_k"] = round(settings.white_balance)
    autofocus = settings.header.meta.get("v4l2.focus_automatic_continuous")
    if autofocus is not None:
        controls["focus_automatic_continuous"] = int(autofocus)
    if settings.focus is not None:
        controls["focus_absolute"] = round(settings.focus)
    return controls


def image_from_frame(frame: CameraFrame, *, frame_id: str = "") -> Image:
    """The frame as a robot_msgs ``bgr8`` Image. ``header.stamp`` is the frame's ``sample_time_s`` on the monotonic
    clock (``meta["clock"] = "monotonic"``: robot_msgs stamps are epoch or sim time, so the clock is named rather
    than silently relabelled); the pose the camera held rides in meta as ``ptz.*``."""

    meta = {"clock": "monotonic", "pixel_format": frame.pixel_format}
    if frame.ptz is not None:
        meta |= {"ptz.pan_deg": repr(float(frame.ptz.pan_deg)), "ptz.tilt_deg": repr(float(frame.ptz.tilt_deg)),
                 "ptz.zoom": str(int(frame.ptz.zoom))}
    return Image(data=frame.pixels, encoding="bgr8",
                 header=Header(stamp=frame.sample_time_s, frame_id=frame_id, meta=meta))


IDLE = "read-only: the control plane answered; no stream was started, so no pixels"


def idle_image(ptz: Any, *, frame_id: str = "") -> Image:
    """What a read-only, idle camera reads (ObsbotPart(read_only=True)): an Image with NO pixels (0 x 0 bgr8), stamped
    now (epoch), carrying the pose the gimbal holds as ``ptz.*`` like a real frame and ``meta["idle"]`` saying why.
    WHY an empty Image, not None: the component's heartbeat and RobotDx's state port see a camera that answers, and
    nobody mistakes it for a picture (it has no pixels)."""

    import numpy  # WHY here: this module imports without numpy (the codec's callers)

    # WHY "stream": "idle": the RealSense driver's idle frame says the same (one convention for every idle camera)
    meta = {"stream": "idle", "idle": IDLE, "ptz.pan_deg": repr(float(ptz.pan_deg)), "ptz.tilt_deg": repr(float(ptz.tilt_deg)),
            "ptz.zoom": str(int(ptz.zoom))}
    return Image(data=numpy.zeros((0, 0, 3), numpy.uint8), encoding="bgr8",
                 header=Header(stamp=time.time(), frame_id=frame_id, meta=meta))


def frame_from_image(image: Image) -> CameraFrame:
    """Back: a ``bgr8`` Image (as :func:`image_from_frame` writes it) as the driver's frame."""

    if image.encoding != "bgr8":
        raise ValueError(f"the OBSBOT's frames are bgr8, got {image.encoding}")
    meta = image.header.meta
    ptz = None
    if "ptz.pan_deg" in meta:
        ptz = PtzState(pan_deg=float(meta["ptz.pan_deg"]), tilt_deg=float(meta["ptz.tilt_deg"]),
                       zoom=int(meta["ptz.zoom"]))
    return CameraFrame(pixels=image.data, width=image.width, height=image.height,
                       sample_time_s=image.header.stamp, pixel_format=meta.get("pixel_format", "MJPG"), ptz=ptz)


__all__ = ["CONTRACT_KEY", "controls_from_settings", "frame_from_image", "image_from_frame",
           "settings_from_controls"]
