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
"""

from __future__ import annotations

import math

from .models import OBSBOT, REFERENCE_WIDTH_PX, LensModel  # noqa: F401 (re-exported)

#: The Tiny 4K numbers above, kept as names for existing callers; the source of
#: truth per camera is :data:`driver_obsbot.models.MODELS`.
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
    :meth:`~driver_obsbot.models.LensModel.turned` for such a picture.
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
