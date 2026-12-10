"""Which PTZ webcams the driver knows, and the per-model facts V4L2 cannot report.

Every supported camera speaks plain UVC pan/tilt/zoom, so the control and
video planes are shared. What differs per model is what the driver cannot read
back and had to be *measured*:

* the sign of ``pan_absolute`` / ``tilt_absolute`` against the picture,
* the lens: pixels per commanded degree on each axis and how ``zoom_absolute``
  magnifies.

Adding a camera is one :class:`PtzModel` entry in :data:`MODELS`, measured with
``examples/measure_optical_motion.py`` (sign) and a pixels-per-degree sweep at
two or three zooms (lens). Range, steps and zoom scale are always read from the
driver (:class:`~driver_obsbot.types.PtzLimits`), never written here.

WHY a registry and not a generic "any UVC camera with pan_absolute": an
unmeasured camera would steer backwards and click-to-aim would miss, silently
(Zach, 2026-12-03: one viewer for the OBSBOT and the EMEET PIXY "similar to
RealSense viewer").
"""

from __future__ import annotations

import os
from dataclasses import dataclass, replace
from pathlib import Path

#: Frame width the lens constants are stated at. Focal length in pixels scales
#: with the frame width: every stream mode is the same sensor area resampled.
REFERENCE_WIDTH_PX = 1280


@dataclass(frozen=True)
class LensModel:
    """Pixels per commanded degree, per axis, and how zoom magnifies.

    ``focal_x_px`` / ``focal_y_px``: focal length in pixels of a
    :data:`REFERENCE_WIDTH_PX`-wide frame at the widest zoom, *in commanded
    gimbal degrees*: pan moves the picture ``focal_x * tan(deg)`` pixels
    sideways, tilt ``focal_y * tan(deg)`` vertically. The two differ on a
    camera whose gimbal axes are scaled differently (the PIXY: 22 %).

    Magnification is ``1 + per_step * (zoom - zoom_origin)``, floored at 1.
    """

    focal_x_px: float
    focal_y_px: float
    zoom_origin: float
    magnification_per_zoom_step: float

    def magnification(self, zoom: float) -> float:
        return 1.0 + self.magnification_per_zoom_step * max(0.0, float(zoom) - self.zoom_origin)

    def focal_lengths_px(
        self, zoom: float, frame_width: int, *, focal_width: int | None = None
    ) -> tuple[float, float]:
        """``(fx, fy)`` in pixels of a ``frame_width``-wide picture at ``zoom``."""

        name, width = ("frame_width", frame_width) if focal_width is None else (
            "focal_width", focal_width)
        if width <= 0:
            raise ValueError(f"{name} must be > 0, got {width}")
        scale = (width / REFERENCE_WIDTH_PX) * self.magnification(zoom)
        return self.focal_x_px * scale, self.focal_y_px * scale

    def turned(self, rotation_deg: int) -> LensModel:
        """This lens as seen in a picture turned by ``rotation_deg`` (a mount).

        A quarter turn puts the gimbal's pan axis on the picture's vertical, so
        the per-axis focal lengths swap.
        """

        if rotation_deg % 180 == 90:
            return replace(self, focal_x_px=self.focal_y_px, focal_y_px=self.focal_x_px)
        return self


@dataclass(frozen=True)
class PtzModel:
    """One supported camera family."""

    key: str
    display_name: str
    vendor_ids: tuple[str, ...]
    card_keywords: tuple[str, ...]
    #: Multiply the raw driver value by this to get "positive aims right" (pan)
    #: and "positive aims up" (tilt).
    pan_sign: int
    tilt_sign: int
    lens: LensModel

    def matches(self, vendor_id: str | None, card_name: str) -> bool:
        if vendor_id is not None and vendor_id.lower() in self.vendor_ids:
            return True
        lowered = card_name.lower()
        return any(keyword in lowered for keyword in self.card_keywords)


#: OBSBOT Tiny 4K (Remo Tech, USB 3564). Pan raw +20 deg slid the picture
#: +281 px right at 720p (aims LEFT, hence -1); tilt raw + slid it down (aims
#: up). Lens: phase correlation of +/-4 deg moves at zoom 0..100, 2026-11-12:
#: f = 790.7 px at zoom 0, x(1 + 0.02883 zoom); pan and tilt agree within 5 %.
OBSBOT = PtzModel(
    key="obsbot",
    display_name="OBSBOT",
    vendor_ids=("3564",),
    card_keywords=("obsbot",),
    pan_sign=-1,
    tilt_sign=+1,
    lens=LensModel(focal_x_px=790.7, focal_y_px=790.7, zoom_origin=0.0,
                   magnification_per_zoom_step=0.02883),
)

#: EMEET PIXY (USB 328f:00c0). Measured 2026-12-03 on Zach's unit at 1280x720,
#: phase correlation of +/-3 and +/-5 deg moves at zoom 100/125/150 (all
#: responses 0.36-0.77): raw pan +3 deg slid the picture +49 px right (aims
#: LEFT, -1, same as the OBSBOT); raw tilt + slid it down (aims up, +1).
#: Pixels per degree at zoom 100: pan 16.45, tilt 20.0 (a steady 1.22 ratio at
#: every zoom, so the gimbal axes are scaled differently, not the optics):
#: fx = 16.45 * 180/pi = 942.5, fy = 20.0 * 180/pi = 1145.9.
#: Magnification 1.20 at 125, 1.49 at 150: least squares through (100, 1)
#: gives 0.00944 per step (worst residual 3 %).
EMEET_PIXY = PtzModel(
    key="emeet-pixy",
    display_name="EMEET PIXY",
    vendor_ids=("328f",),
    card_keywords=("emeet pixy",),
    pan_sign=-1,
    tilt_sign=+1,
    lens=LensModel(focal_x_px=942.5, focal_y_px=1145.9, zoom_origin=100.0,
                   magnification_per_zoom_step=0.00944),
)

MODELS: tuple[PtzModel, ...] = (OBSBOT, EMEET_PIXY)


def model_for(vendor_id: str | None, card_name: str = "") -> PtzModel | None:
    """The registered model a USB vendor / V4L2 card name belongs to, else ``None``."""

    for model in MODELS:
        if model.matches(vendor_id, card_name):
            return model
    return None


def model_of_device(device_path: str, sysfs: Path = Path("/sys")) -> PtzModel:
    """The model behind ``/dev/videoN``; the OBSBOT when it cannot be told.

    WHY default to the OBSBOT: it was the only model before the registry, so
    an explicit ``--device`` on an unidentifiable node keeps its old behaviour.
    """

    node = Path(os.path.realpath(device_path)).name
    base = sysfs / "class" / "video4linux" / node

    def read(path: Path) -> str | None:
        try:
            return path.read_text().strip()
        except OSError:
            return None

    vendor = read(base / "device" / ".." / "idVendor")
    return model_for(vendor, read(base / "name") or "") or OBSBOT

