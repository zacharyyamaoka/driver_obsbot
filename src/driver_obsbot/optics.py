"""Where a pixel points: the measured lens model behind click-to-aim.

Standard library only, like the control plane.

Measured on a Tiny 4K on 2026-11-12 (see ``docs/Log.md``): the gimbal was
panned and tilted by 4 degrees at five zoom settings and the image shift read
by phase correlation at 1280x720.

====  =================  ==================
zoom  pan shift (px)     tilt shift (px)
====  =================  ==================
0     -55.3              +53.4
25    -93.3              +98.1
50    -133.4             +137.7
75    -171.4             +177.1
100   -212.1             +215.8
====  =================  ==================

Pixels per degree grow **linearly** with the zoom value: the "zoom" control is
a digital crop of the 4K sensor, from x1 at 0 to about x3.9 at 100.  A least
squares line through the means gives a focal length of 790.7 px at zoom 0 for a
1280-px-wide frame, which is an 85.8 degree diagonal field of view; OBSBOT's
spec sheet says 86 degrees.  The per-zoom means are reproduced within 1.6 %
and every single measurement within 3.5 % (pan and tilt at one zoom disagree
with each other by up to 5 %, which bounds how well any one scale can fit).

Pan and tilt are treated as independent rotations about the optical centre,
which is exact at the image centre and good to a few percent at the edges --
plenty for "aim where I clicked", not a calibration for visual servoing.

The pinhole itself is robot_models' (:func:`pinhole_model` returns a ``PinholeCameraModel``): this module keeps only
what is the OBSBOT's own, the measured focal length and how the digital zoom scales it. WHY (robot_models PEP 0008,
"a twin copies software, a model approximates physics"): the optics are a model and live in robot_models; the zoom is
a crop the camera's firmware makes (:func:`zoomed`), so the firmware twin applies it to the model it was given.
"""

from __future__ import annotations

import math
from dataclasses import replace
from typing import TYPE_CHECKING

from .families import OBSBOT, REFERENCE_WIDTH_PX, LensModel  # noqa: F401 (re-exported)

if TYPE_CHECKING:  # robot_models is imported where a pinhole is built, so ``import driver_obsbot.optics`` stays stdlib
    from robot_models.sensors.camera_model import PinholeCameraModel

#: The Tiny 4K numbers above, kept as names for existing callers; the source of
#: truth per camera is :data:`driver_obsbot.families.FAMILIES`.
FOCAL_PX_AT_ZOOM_0 = OBSBOT.lens.focal_x_px
MAGNIFICATION_PER_ZOOM_STEP = OBSBOT.lens.magnification_per_zoom_step


def magnification(zoom: float, *, lens: LensModel = OBSBOT.lens) -> float:
    """Zoom magnification for a ``zoom_absolute`` value (x1 at the widest zoom)."""

    return lens.magnification(zoom)


def focal_lengths_px(
    zoom: float, frame_width: int, *, focal_width: int | None = None,
    lens: LensModel = OBSBOT.lens,
) -> tuple[float, float]:
    """``(fx, fy)`` in pixels per commanded gimbal degree's tangent, per axis.

    ``focal_width`` is the width of the *device* (sensor) frame the focal length
    scales from, when it differs from the picture's: a picture turned 90 deg by
    the mount (:mod:`.mount`) is as wide as the device frame is tall, but its
    pixels are the same size. Default: ``frame_width``. Pass ``lens`` already
    :meth:`~driver_obsbot.families.LensModel.turned` for such a picture.
    """

    return lens.focal_lengths_px(zoom, frame_width, focal_width=focal_width)


def focal_length_px(
    zoom: float, frame_width: int, *, focal_width: int | None = None,
    lens: LensModel = OBSBOT.lens,
) -> float:
    """Horizontal focal length in pixels (see :func:`focal_lengths_px`)."""

    return focal_lengths_px(zoom, frame_width, focal_width=focal_width, lens=lens)[0]


def field_of_view_deg(
    zoom: float, frame_width: int, frame_height: int, *, focal_width: int | None = None,
    lens: LensModel = OBSBOT.lens,
) -> tuple[float, float]:
    """Horizontal and vertical field of view of the picture, in commanded degrees."""

    focal_x, focal_y = focal_lengths_px(zoom, frame_width, focal_width=focal_width, lens=lens)
    return (
        2.0 * math.degrees(math.atan(frame_width / 2.0 / focal_x)),
        2.0 * math.degrees(math.atan(frame_height / 2.0 / focal_y)),
    )


def aim_offset_deg(
    x_px: float,
    y_px: float,
    *,
    frame_width: int,
    frame_height: int,
    zoom: float,
    focal_width: int | None = None,
    lens: LensModel = OBSBOT.lens,
) -> tuple[float, float]:
    """The pan and tilt change that brings pixel ``(x_px, y_px)`` to the centre.

    Same convention as :class:`~driver_obsbot.ObsbotPtzCamera` (the view
    frame of its mount): positive pan aims right, positive tilt aims up.  Image
    ``y`` grows downward, so a pixel above the centre needs a positive tilt.
    """

    focal_x, focal_y = focal_lengths_px(zoom, frame_width, focal_width=focal_width, lens=lens)
    pan_deg = math.degrees(math.atan((x_px - frame_width / 2.0) / focal_x))
    tilt_deg = -math.degrees(math.atan((y_px - frame_height / 2.0) / focal_y))
    return pan_deg, tilt_deg


def pixel_for_offset_deg(
    pan_deg: float,
    tilt_deg: float,
    *,
    frame_width: int,
    frame_height: int,
    zoom: float,
    focal_width: int | None = None,
    lens: LensModel = OBSBOT.lens,
) -> tuple[float, float]:
    """Inverse of :func:`aim_offset_deg`: where a direction lands in the frame."""

    focal_x, focal_y = focal_lengths_px(zoom, frame_width, focal_width=focal_width, lens=lens)
    return (
        frame_width / 2.0 + focal_x * math.tan(math.radians(pan_deg)),
        frame_height / 2.0 - focal_y * math.tan(math.radians(tilt_deg)),
    )


def pinhole_model(width: int, height: int, *, zoom: float = 0.0, lens: LensModel = OBSBOT.lens) -> PinholeCameraModel:
    """robot_models' ``PinholeCameraModel`` of a ``width`` x ``height`` picture at ``zoom``: the measured focal
    lengths (:meth:`LensModel.focal_lengths_px`), the principal point at the centre, no distortion (none measured).

    >>> pinhole_model(1280, 720).fx
    790.7
    """

    from robot_models.sensors.camera_model import PinholeCameraModel

    focal_x, focal_y = lens.focal_lengths_px(zoom, width)
    return PinholeCameraModel(width=int(width), height=int(height), fx=focal_x, fy=focal_y, cx=width / 2.0,
                              cy=height / 2.0)


def at_size(model: PinholeCameraModel, width: int, height: int) -> PinholeCameraModel:
    """``model`` resampled to a ``width`` x ``height`` stream mode: every mode is the same sensor area resampled
    (:data:`REFERENCE_WIDTH_PX`), so the intrinsics scale with the size, per axis."""

    if (model.width, model.height) == (width, height):
        return model
    scale_x, scale_y = width / model.width, height / model.height
    return replace(model, width=int(width), height=int(height), fx=model.fx * scale_x, fy=model.fy * scale_y,
                   cx=model.cx * scale_x, cy=model.cy * scale_y)


def zoomed(model: PinholeCameraModel, zoom: float, *, lens: LensModel = OBSBOT.lens) -> PinholeCameraModel:
    """``model`` (the lens at the widest zoom) through the camera's digital zoom: a centred crop of the sensor scaled
    back to the frame, so the focal lengths grow by :meth:`LensModel.magnification` and the centre stays put."""

    magnify = lens.magnification(zoom)
    if magnify == 1.0:
        return model
    return replace(model, fx=model.fx * magnify, fy=model.fy * magnify,
                   cx=model.width / 2.0 + (model.cx - model.width / 2.0) * magnify,
                   cy=model.height / 2.0 + (model.cy - model.height / 2.0) * magnify)
