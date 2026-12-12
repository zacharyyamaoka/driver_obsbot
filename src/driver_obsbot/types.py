"""Public data contracts for an OBSBOT PTZ webcam.

The boundary speaks **degrees** for pan and tilt, even though UVC carries them
as arc-seconds, because every caller upstream reasons in degrees.  The
arc-second encoding is an implementation detail of :mod:`driver_obsbot.v4l2`.

Image controls are exposed on the driver's native 0-100 scale rather than being
renormalised, so a value read here is the value you would see in ``v4l2-ctl``
and in OBSBOT's own applications.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Any, Literal

ARCSECONDS_PER_DEGREE = 3600.0

#: ``"ok"`` carries a frame; the other two carry a ``reason`` and no frame.
CameraStatus = Literal["ok", "unsupported", "error"]

PixelFormat = Literal["MJPG", "YUYV"]


def _positive_int(name: str, value: Any) -> int:
    result = int(value)
    if result <= 0:
        raise ValueError(f"{name} must be > 0, got {result}")
    return result


def _finite(name: str, value: Any) -> float:
    result = float(value)
    if result != result or result in (float("inf"), float("-inf")):
        raise ValueError(f"{name} must be finite, got {value!r}")
    return result


@dataclass(frozen=True)
class DeviceInfo:
    """One discovered V4L2 capture node belonging to a supported PTZ camera.

    ``device_path`` is deliberately not cached anywhere: ``/dev/video*`` numbers
    are assigned in enumeration order and move when other cameras are plugged in
    or the machine reboots.  Resolve by :func:`~driver_obsbot.discovery.find_obsbot_cameras`
    at open time, never by a hardcoded index.
    """

    device_path: str
    model_name: str
    vendor_id: str
    product_id: str
    serial: str | None = None
    #: :attr:`driver_obsbot.families.CameraFamily.key` of the camera family.
    model_key: str = "obsbot"

    @property
    def usb_id(self) -> str:
        """``"3564:fef4"`` — the form ``lsusb`` prints."""

        return f"{self.vendor_id}:{self.product_id}"


@dataclass(frozen=True)
class PtzLimits:
    """Travel limits reported by the camera itself via ``VIDIOC_QUERYCTRL``.

    Never hardcode these.  The Tiny 4K reports +/-130 deg pan in 1 deg steps and
    +/-90 deg tilt in 2 deg steps, but other OBSBOT models differ.
    """

    pan_min_deg: float
    pan_max_deg: float
    pan_step_deg: float
    tilt_min_deg: float
    tilt_max_deg: float
    tilt_step_deg: float
    zoom_min: int
    zoom_max: int

    def clamp(self, pan_deg: float, tilt_deg: float, zoom: int) -> tuple[float, float, int]:
        """Clamp a requested pose into the reachable range.

        Clamping rather than raising is deliberate: a visual-servo loop that
        drives the camera to its stop should saturate, not crash.
        """

        return (
            min(max(pan_deg, self.pan_min_deg), self.pan_max_deg),
            min(max(tilt_deg, self.tilt_min_deg), self.tilt_max_deg),
            min(max(int(zoom), self.zoom_min), self.zoom_max),
        )


@dataclass(frozen=True)
class PtzState:
    """Where the camera is pointing, in degrees, with zoom on its native scale."""

    pan_deg: float
    tilt_deg: float
    zoom: int

    def __post_init__(self) -> None:
        object.__setattr__(self, "pan_deg", _finite("pan_deg", self.pan_deg))
        object.__setattr__(self, "tilt_deg", _finite("tilt_deg", self.tilt_deg))
        object.__setattr__(self, "zoom", int(self.zoom))


@dataclass(frozen=True)
class ImageControls:
    """Image-pipeline settings on the driver's native scale.

    **These live in the camera's own firmware, not in a config file, and they do
    not reset when the camera is unplugged.**  A Tiny 4K was found in the field
    with brightness, contrast and saturation all railed at 100 (defaults 50),
    producing clipped, wildly over-saturated frames for *every* application on
    the machine.  Nothing on disk recorded that state.  This is why
    :meth:`ObsbotPtzCamera.open` applies controls on every open instead of
    trusting whatever the camera happens to remember.

    ``None`` means "leave this control alone".
    """

    brightness: int | None = None
    contrast: int | None = None
    saturation: int | None = None
    gain: int | None = None
    sharpness: int | None = None
    backlight_compensation: int | None = None
    white_balance_automatic: bool | None = None
    white_balance_temperature_k: int | None = None
    power_line_frequency: int | None = None

    @classmethod
    def neutral(cls) -> ImageControls:
        """The driver defaults — the correct starting point for perception.

        This is what un-does the railed-at-100 failure described above.  Use it
        as the baseline and override individual fields for a given scene.
        """

        return cls(
            brightness=50,
            contrast=50,
            saturation=50,
            gain=1,
            sharpness=50,
            backlight_compensation=9,
            white_balance_automatic=True,
        )

    def merged_with(self, overrides: ImageControls) -> ImageControls:
        """Overlay ``overrides``; its ``None`` fields keep this object's value."""

        changed = {
            name: value
            for name, value in vars(overrides).items()
            if value is not None
        }
        return replace(self, **changed)

    def as_requested_pairs(self) -> tuple[tuple[str, int], ...]:
        """The non-``None`` controls as ``(control_name, integer_value)``.

        Booleans become 0/1 because V4L2 carries every control as a signed int.
        """

        pairs: list[tuple[str, int]] = []
        for name, value in vars(self).items():
            if value is None:
                continue
            pairs.append((name, int(value)))
        return tuple(pairs)


@dataclass(frozen=True)
class EncodedFrame:
    """One frame still in the camera's own encoding: a UVC MJPEG frame is a whole JPEG (starts FF D8).

    ``data`` is the encoded bytes (a read-only 1-D ``uint8`` array, copied out of the capture buffer);
    ``sample_time_s`` is when it was captured on the ``time.monotonic()`` clock (the V4L2 buffer timestamp where the
    kernel gives one, else when the read returned); ``format`` is "jpeg".
    """

    data: Any
    sample_time_s: float
    format: str = "jpeg"

    def __post_init__(self) -> None:
        object.__setattr__(self, "sample_time_s", _finite("sample_time_s", self.sample_time_s))
        shape = getattr(self.data, "shape", None)
        if shape is None or len(shape) != 1 or not shape[0]:
            raise ValueError(f"data must be the encoded bytes (1-D, not empty), got shape {shape!r}")


@dataclass(frozen=True)
class CameraFrame:
    """One captured image plus the pose the camera held when it was taken.

    ``pixels`` is BGR ``uint8`` of shape ``(height, width, 3)`` — OpenCV's
    native channel order, kept rather than converted so that callers who hand
    the array straight back to OpenCV pay no conversion cost.  Use
    :meth:`rgb` when a consumer wants RGB.

    The array is copied out of the capture buffer and marked read-only, so a
    frame handed to a downstream node can never be mutated underneath it.
    """

    pixels: Any
    width: int
    height: int
    sample_time_s: float
    pixel_format: PixelFormat
    ptz: PtzState | None = None

    def __post_init__(self) -> None:
        object.__setattr__(self, "width", _positive_int("width", self.width))
        object.__setattr__(self, "height", _positive_int("height", self.height))
        object.__setattr__(self, "sample_time_s", _finite("sample_time_s", self.sample_time_s))

        shape = getattr(self.pixels, "shape", None)
        if shape is None or len(shape) != 3 or shape[2] != 3:
            raise ValueError(f"pixels must have shape (height, width, 3), got {shape!r}")
        if shape[0] != self.height or shape[1] != self.width:
            raise ValueError(
                f"pixels shape {shape[0]}x{shape[1]} disagrees with "
                f"declared {self.height}x{self.width}"
            )

    def rgb(self) -> Any:
        """An RGB view of the same pixels, for consumers that expect RGB."""

        return self.pixels[:, :, ::-1]

    @property
    def mean_intensity(self) -> float:
        """Mean over all channels — a cheap exposure sanity check.

        A value near 0 or near 255 means the frame is unusable for
        classification regardless of what the capture call reported.
        """

        return float(self.pixels.mean())

    @property
    def clipped_fraction(self) -> float:
        """Fraction of subpixels at or above 250, i.e. blown highlights.

        On the railed-controls failure this read 3.4% even after correction;
        before correction the image was visibly destroyed.  Treat a rising
        value as a signal to re-check :class:`ImageControls`.
        """

        return float((self.pixels >= 250).mean())


@dataclass(frozen=True)
class CameraObservation:
    """A capture attempt as *data* rather than an exception.

    A perception loop must not die because a USB camera hiccuped.  Programming
    errors (a bad pose request, a malformed configuration) still raise; an
    absent or misbehaving device arrives here as ``status`` plus ``reason``.
    """

    status: CameraStatus
    frame: CameraFrame | None = None
    reason: str | None = None
    device_path: str | None = None

    def __post_init__(self) -> None:
        if self.status == "ok" and self.frame is None:
            raise ValueError("status 'ok' requires a frame")
        if self.status != "ok" and self.reason is None:
            raise ValueError(f"status {self.status!r} requires a reason")

    @property
    def ok(self) -> bool:
        return self.status == "ok"
