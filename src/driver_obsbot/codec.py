"""The OBSBOT's D1 message codec: robot_msgs <-> the vendor's own shapes and back, exactly, or a ValueError.

    from driver_obsbot.codec import CODEC, from_vendor, to_vendor
    vendor = to_vendor(CODEC.samples[1])          # {"controls": {...V4L2 names and units...}, "timeperframe": (1, 30)}
    back = from_vendor(vendor, type(CODEC.samples[1]))

robot_drivers' D1 rung (``ladder.MessageCodec``) holds every sample to ``from_vendor(to_vendor(msg), type(msg)) ==
msg``. This module only assembles the conversions the driver already has and refuses what they would lose:

==================  ===================================================  ==========================================
robot_msgs          vendor shape (plain data, the driver's real path)     conversions called
==================  ===================================================  ==========================================
``Image`` (bgr8)    :class:`~driver_obsbot.types.CameraFrame`: BGR uint8   ``msgs.frame_from_image`` /
                    (H, W, 3), what OpenCV's V4L2 capture hands the        ``msgs.image_from_frame``
                    driver after decoding the camera's MJPG / YUYV
``CameraSettings``  ``{"controls": {v4l2 name: int}, "timeperframe":     ``msgs.controls_from_settings`` /
                    (1, fps) | None}``: V4L2 control values in their      ``msgs.settings_from_controls``; ranges,
                    own units (exposure_time_absolute in 100 us,          steps and menus from ``controls.BY_NAME``
                    white_balance_temperature_k in K, focus_absolute)     (``kernel_write_value``)
``CameraInfo``      robot_models ``PinholeCameraModel``, what             ``PinholeCameraModel.from_camera_info`` /
                    ``optics.pinhole_model`` stores                        ``.camera_info``
==================  ===================================================  ==========================================

Refused (ValueError), never silently dropped:

- an ``Image`` that is not ``bgr8``. WHY: the camera's wire formats are lossy from here: MJPG is JPEG-compressed and
  YUYV is 4:2:2 chroma-subsampled, so bgr8 -> MJPG/YUYV bytes -> bgr8 would not come back equal. The driver never
  holds those bytes either (OpenCV decodes them inside ``VideoCapture.read``), so the codec's frame is the decoded one.
- a ``CameraSettings`` value outside its V4L2 control's min/max, off its step or off its menu (the rows of
  ``controls.TINY_4K``); an exposure time that is not a whole number of 100 us counts; ``gain`` (the Tiny 4K's gain is
  1..48 device units with no measured dB scale, so ``msgs`` leaves it None) and ``gamma`` (no such control);
  a ``frame_rate`` that is not a whole number of frames per second (OpenCV's V4L2 backend writes ``timeperframe`` as
  ``1 / (u32)fps``, cap_v4l.cpp, so 7.5 Hz would become 7).
- a ``CameraInfo`` the pinhole cannot hold: a distortion model other than plumb_bob, ``d`` of a length other than 0 or
  5 (or 5 zeros: the model writes no distortion back as ``d = []``), skew or a non-[0 0 1] last row in ``k``, a
  rectification ``r`` other than identity, or a projection ``p`` other than ``[k | 0]``.

Headers are not part of D1 (a stamp is the driver's to set): ``header.meta`` entries other than
``v4l2.focus_automatic_continuous`` are descriptive and not carried. Pure functions, no I/O, no device library.
"""

from __future__ import annotations

import errno
import math
from collections.abc import Mapping
from typing import TYPE_CHECKING, Any

import numpy as np
from robot_msgs.sensor import CameraInfo, CameraSettings, Image
from robot_msgs.std import Header

from .controls import BY_NAME, kernel_write_value
from .msgs import EXPOSURE_UNIT_S, controls_from_settings, frame_from_image, image_from_frame, settings_from_controls
from .optics import pinhole_model
from .types import CameraFrame, PtzState

if TYPE_CHECKING:  # WHY: robot_drivers is the rulers' package (private), not a runtime dependency of this public driver
    from robot_drivers.ladder import MessageCodec

#: The one image encoding that round-trips: what OpenCV decodes the camera's MJPG / YUYV into.
FRAME_ENCODING = "bgr8"


# --- CameraSettings <-> V4L2 controls --------------------------------------------------------------------------------


def _check_control(name: str, value: int) -> int:
    """``value`` if the Tiny 4K's control ``name`` holds it exactly, else ValueError (out of range, off step, off menu)."""

    spec = BY_NAME.get(name)
    if spec is None:
        raise ValueError(f"{name!r} is not a Tiny 4K V4L2 control (controls.TINY_4K)")
    if not spec.minimum <= value <= spec.maximum:
        raise ValueError(f"{name} = {value} is outside the control's range {spec.minimum}..{spec.maximum}")
    try:
        held = kernel_write_value(spec, value)
    except OSError as error:
        if error.errno == errno.EINVAL:
            raise ValueError(f"{name} = {value} is not on the control's menu {spec.menu_items}") from error
        raise ValueError(f"{name} = {value} refused by the control: {error}") from error
    if held != value:
        raise ValueError(f"{name} = {value} is off the control's step {spec.step}: the camera would hold {held}")
    return value


def _whole(name: str, value: float, unit: str) -> int:
    """``value`` as an integer count, or ValueError when it is not one (rounding would lose it)."""

    count = round(value)
    if not math.isclose(count, value, rel_tol=1e-9, abs_tol=1e-12):
        raise ValueError(f"{name} = {value!r} {unit} is not a whole number of {unit}: the camera would round it")
    return count


def settings_to_vendor(settings: CameraSettings) -> dict[str, Any]:
    """``{"controls": {...}, "timeperframe": (1, fps) | None}`` for ``settings``, or ValueError for what would be lost."""

    if settings.gain is not None:
        raise ValueError("CameraSettings.gain (dB) has no Tiny 4K control: its gain is 1..48 device units, no dB scale")
    if settings.gamma is not None:
        raise ValueError("CameraSettings.gamma has no Tiny 4K control")
    if settings.exposure_time is not None:
        _whole("exposure_time", settings.exposure_time / EXPOSURE_UNIT_S, "100-us counts")
    if settings.white_balance is not None:
        _whole("white_balance", settings.white_balance, "K")
    if settings.focus is not None:
        _whole("focus", settings.focus, "focus_absolute steps")
    controls = controls_from_settings(settings)
    for name, value in controls.items():
        _check_control(name, value)
    timeperframe = None
    if settings.frame_rate is not None:
        timeperframe = (1, _whole("frame_rate", settings.frame_rate, "Hz"))
    return {"controls": controls, "timeperframe": timeperframe}


def settings_from_vendor(vendor: Mapping[str, Any]) -> CameraSettings:
    """Back: the V4L2 control values (and frame interval) as robot_msgs ``CameraSettings``."""

    controls = {}
    for name, value in vendor["controls"].items():
        if isinstance(value, bool) or int(value) != value:
            raise ValueError(f"{name} = {value!r}: V4L2 control values are integers")
        controls[name] = _check_control(name, int(value))
    timeperframe = vendor.get("timeperframe")
    frame_rate = None
    if timeperframe is not None:
        numerator, denominator = timeperframe
        if numerator <= 0 or denominator <= 0:
            raise ValueError(f"timeperframe {timeperframe} must be positive")
        frame_rate = denominator / numerator
    return settings_from_controls(controls, frame_rate=frame_rate)


# --- CameraInfo <-> PinholeCameraModel -------------------------------------------------------------------------------


def info_to_vendor(info: CameraInfo) -> Any:
    """robot_models' ``PinholeCameraModel`` for ``info``, or ValueError for anything the pinhole cannot hold."""

    from robot_models.sensors.camera_model import PinholeCameraModel

    if info.distortion_model != "plumb_bob":
        raise ValueError(f"the OBSBOT's pinhole holds plumb_bob distortion only, got {info.distortion_model!r}")
    if len(info.d) not in (0, 5):
        raise ValueError(f"d must be [] or (k1, k2, p1, p2, k3), got {len(info.d)} coefficients")
    if len(info.d) == 5 and not np.any(info.d):
        raise ValueError("d is five zeros: write d = [] for no distortion (the pinhole writes it back as [])")
    k = np.asarray(info.k, dtype=float)
    if k[0, 1] != 0.0 or k[1, 0] != 0.0 or not np.array_equal(k[2], [0.0, 0.0, 1.0]):
        raise ValueError(f"k must be [[fx 0 cx] [0 fy cy] [0 0 1]] (no skew), got {k.tolist()}")
    if not np.array_equal(info.r, np.eye(3)):
        raise ValueError("r must be identity: the pinhole holds no rectification")
    if not np.array_equal(info.p, np.hstack([k, np.zeros((3, 1))])):
        raise ValueError("p must be [k | 0]: the pinhole holds no separate projection")
    return PinholeCameraModel.from_camera_info(info)


def info_from_vendor(model: Any) -> CameraInfo:
    """Back: the pinhole as robot_msgs ``CameraInfo``."""

    return model.camera_info()


# --- Image <-> CameraFrame -------------------------------------------------------------------------------------------


def image_to_vendor(image: Image) -> CameraFrame:
    """The driver's ``CameraFrame`` for a ``bgr8`` image, or ValueError (see the module docstring for why only bgr8)."""

    if image.encoding != FRAME_ENCODING:
        raise ValueError(f"the OBSBOT's frames are {FRAME_ENCODING} (decoded MJPG/YUYV), got {image.encoding}: "
                         "converting would not come back equal")
    return frame_from_image(image)


# --- the codec -------------------------------------------------------------------------------------------------------


def to_vendor(message: Any) -> Any:
    """One robot_msgs message to its vendor shape (table in the module docstring)."""

    if isinstance(message, Image):
        return image_to_vendor(message)
    if isinstance(message, CameraSettings):
        return settings_to_vendor(message)
    if isinstance(message, CameraInfo):
        return info_to_vendor(message)
    raise ValueError(f"the OBSBOT codec does not convert {type(message).__name__}")


def from_vendor(vendor: Any, kind: type) -> Any:
    """A vendor value back to the robot_msgs type ``kind``."""

    if kind is Image:
        return image_from_frame(vendor)
    if kind is CameraSettings:
        return settings_from_vendor(vendor)
    if kind is CameraInfo:
        return info_from_vendor(vendor)
    raise ValueError(f"the OBSBOT codec does not convert to {kind.__name__}")


def _sample_image() -> Image:
    """A small bgr8 frame with a gradient in every channel and the pose the camera held."""

    rows, cols = np.mgrid[0:6, 0:8]
    pixels = np.stack([rows * 40, cols * 30, (rows + cols) * 17], axis=2).astype(np.uint8)
    frame = CameraFrame(pixels=pixels, width=8, height=6, sample_time_s=12.5, pixel_format="MJPG",
                        ptz=PtzState(pan_deg=10.0, tilt_deg=-5.0, zoom=20))
    return image_from_frame(frame, frame_id="obsbot_optical")


def samples() -> tuple[Any, ...]:
    """At least one of every CAMERA_RGB standard message: a frame, manual and automatic settings, two lenses."""

    lens = pinhole_model(1280, 720)
    return (
        _sample_image(),
        CameraSettings(auto_exposure=False, exposure_time=0.008, auto_white_balance=False, white_balance=4500.0,
                       focus=30.0, frame_rate=30.0, header=Header(meta={"v4l2.focus_automatic_continuous": "0"})),
        CameraSettings(auto_exposure=True, auto_white_balance=True, frame_rate=60.0),
        CameraSettings(),
        lens.camera_info(frame_id="obsbot_optical"),
        CameraInfo.from_intrinsics(fx=1200.0, fy=1195.5, cx=955.25, cy=541.0, width=1920, height=1080,
                                   d=[-0.12, 0.03, 0.001, -0.0005, 0.002]),
    )


def codec() -> MessageCodec:
    """This driver's D1 codec as a robot_drivers ``ladder.MessageCodec`` (``DriverSpec.messages``).

    WHY imported here: robot_drivers is the rulers' package, not a runtime dependency of this driver (as driver_realsense's
    ``codec.codec()``)."""

    from robot_drivers.ladder import MessageCodec

    return MessageCodec(samples=samples(), to_vendor=to_vendor, from_vendor=from_vendor)


def __getattr__(name: str) -> Any:
    """``CODEC``, built on first use (PEP 562), so ``from driver_obsbot.codec import CODEC`` still works where robot_drivers
    is installed while this module imports without it."""

    if name == "CODEC":
        globals()["CODEC"] = built = codec()
        return built
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")

__all__ = ["CODEC", "FRAME_ENCODING", "codec", "from_vendor", "image_to_vendor", "info_from_vendor", "info_to_vendor",
           "samples", "settings_from_vendor", "settings_to_vendor", "to_vendor"]
