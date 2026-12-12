"""The camera object: an optional OpenCV capture plane over the V4L2 control plane.

Capture is the only part that needs a third-party package, so OpenCV and NumPy
are imported lazily.  Pointing the camera and fixing its exposure work with the
standard library alone — see :mod:`driver_obsbot.v4l2`.
"""

from __future__ import annotations

import errno
import importlib
import time
from collections.abc import Mapping
from typing import TYPE_CHECKING, Any

from .discovery import camera_key, identity_of, resolve_device_path, usb_descriptor
from .families import OBSBOT, CameraFamily, family_of_device
from .mount import IDENTITY, CameraMount, mount_for
from .types import (
    ARCSECONDS_PER_DEGREE,
    CameraFrame,
    CameraObservation,
    EncodedFrame,
    ImageControls,
    PixelFormat,
    PtzLimits,
    PtzState,
)
from .v4l2 import CONTROL_IDS, ControlDescriptor, V4l2ControlError, V4l2ControlPlane

if TYPE_CHECKING:
    from .config import ObsbotConfig

#: Frames discarded after ``VIDIOC_STREAMON``.  A UVC camera delivers stale or
#: half-exposed buffers immediately after streaming starts, and auto-exposure
#: needs a moment to settle; handing those to a classifier produces confident
#: nonsense.
DEFAULT_WARMUP_FRAMES = 10

#: **Pan is inverted at the UVC layer on this hardware.**  Writing a *positive*
#: ``pan_absolute`` aims the gimbal LEFT, which is backwards from every other
#: convention in this codebase and is the cause of the "I go left and it goes
#: right" complaint.  OBSBOT's own desktop application ships an "Invert
#: controls" checkbox for the same reason.
#:
#: Measured on a Tiny 4K (2026-07-28) by phase correlation between frames
#: before and after a commanded move, at 1280x720 and 1920x1080:
#:
#: =================  =========================  ====================
#: commanded          image content translated   camera therefore aimed
#: =================  =========================  ====================
#: ``pan_absolute``   +281 px right (720p)       left
#:   +20 deg          +426 px right (1080p)
#: ``pan_absolute``   -275 px left (720p)        right
#:   -20 deg          -412 px left (1080p)
#: =================  =========================  ====================
#:
#: A camera rotating left makes scene content slide right, so positive raw pan
#: is a leftward aim.  The public API negates it: **positive ``pan_deg`` aims
#: the camera to its right.**
PAN_SIGN = OBSBOT.pan_sign

#: Tilt needs no correction.  Positive raw tilt moved content +224 px *down*,
#: which is an upward camera rotation, so positive already means "aim up".
TILT_SIGN = OBSBOT.tilt_sign

#: Shared default for :class:`ObsbotPtzCamera`'s ``image_controls`` argument.
#: A module-level singleton rather than a call in the signature's default --
#: ``ImageControls`` is frozen, so one instance is safely shared by every camera.
NEUTRAL_IMAGE_CONTROLS = ImageControls.neutral()


class OpenCvDependencyError(ImportError):
    """Raised when the capture plane is used without OpenCV installed."""


def _load_opencv() -> Any:
    try:
        return importlib.import_module("cv2")
    except ImportError as exc:
        raise OpenCvDependencyError(
            "the capture plane needs OpenCV; install `obsbot-ptz-camera[hardware]`. "
            "The V4L2 control plane (pan/tilt/zoom, image controls) works without it."
        ) from exc


class ObsbotPtzCamera:
    """One OBSBOT PTZ webcam: frames out, pose and image settings in.

    ``device_path=None`` resolves the first attached OBSBOT capture node at open
    time rather than trusting a remembered ``/dev/video*`` index.

    ``mount`` is how the camera is mounted (:mod:`driver_obsbot.mount`):
    ``"auto"`` (the default) loads this camera's entry from the shared mount
    config when it opens, ``None`` is the identity mount, a
    :class:`~driver_obsbot.mount.CameraMount` is used as given.  Frames come
    out already turned by it, and pan/tilt read and command in its view frame,
    so every consumer sees the same upright picture and the same controls.

    ``image_controls`` is applied on **every** open.  This is deliberate: the
    camera persists these in its own firmware across unplug and across reboots,
    so "I set it once" is not a durable state.  The default,
    :meth:`ImageControls.neutral`, is the driver default and the correct
    baseline for perception.

    Typical use::

        with ObsbotPtzCamera(width=1920, height=1080) as camera:
            camera.center()
            frame = camera.read()
            print(frame.width, frame.height, frame.mean_intensity)
    """

    def __init__(
        self,
        device_path: str | None = None,
        *,
        width: int = 1920,
        height: int = 1080,
        pixel_format: PixelFormat = "MJPG",
        rate_hz: float = 30.0,
        image_controls: ImageControls | None = NEUTRAL_IMAGE_CONTROLS,
        warmup_frames: int = DEFAULT_WARMUP_FRAMES,
        mount: CameraMount | None | str = "auto",
        controls: Mapping[str, int] | None = None,
    ):
        if width <= 0 or height <= 0:
            raise ValueError(f"width and height must be > 0, got {width}x{height}")
        if rate_hz <= 0:
            raise ValueError(f"rate_hz must be > 0, got {rate_hz}")
        if warmup_frames < 0:
            raise ValueError(f"warmup_frames must be >= 0, got {warmup_frames}")
        if isinstance(mount, str) and mount != "auto":
            raise ValueError(f'mount must be "auto", None or a CameraMount, got {mount!r}')
        if not isinstance(mount, (str, CameraMount)) and mount is not None:
            raise TypeError(f'mount must be "auto", None or a CameraMount, got {mount!r}')

        self.requested_device_path = device_path
        #: The negotiated *device* stream mode once open.  Delivered frames are
        #: :attr:`frame_size`, which differs when the mount turns the picture.
        self.width = int(width)
        self.height = int(height)
        self.pixel_format: PixelFormat = pixel_format
        self.rate_hz = float(rate_hz)
        self.image_controls = image_controls
        self.warmup_frames = int(warmup_frames)
        #: Raw V4L2 control values written on every :meth:`open` after the image controls
        #: (:meth:`apply_controls`); the device accepts, clamps, quantises or refuses each.
        self.controls: dict[str, int] = check_control_names(controls)

        self.device_path: str | None = None
        self._controls: V4l2ControlPlane | None = None
        self._capture: Any | None = None
        self._encoded = False  # the capture hands back the camera's own buffers (read_encoded), not decoded pixels
        self._auto_mount = mount == "auto"
        self._mount: CameraMount = mount if isinstance(mount, CameraMount) else IDENTITY
        #: Which camera family this is (signs, lens); known once the device resolves.
        self._model: CameraFamily = OBSBOT

    # ---------------------------------------------------------------- lifecycle

    def __enter__(self) -> ObsbotPtzCamera:
        self.open()
        return self

    def __exit__(self, *_exception_details: object) -> None:
        self.close()

    @property
    def is_open(self) -> bool:
        return self._capture is not None

    def open(self) -> None:
        """Resolve the device, apply image controls, then start streaming."""

        if self._capture is not None:
            return

        if self._controls is None:
            self.device_path = resolve_device_path(self.requested_device_path)
            self._controls = V4l2ControlPlane(self.device_path)
            self._controls.open()
            self._load_auto_mount()

        if self.image_controls is not None:
            self.apply_image_controls(self.image_controls)
        if self.controls:
            try:
                self.apply_controls(self.controls)
            except (V4l2ControlError, KeyError):
                # WHY close: a refused configuration must not leave a half-open camera behind.
                self._controls.close()
                self._controls = None
                raise

        opencv = _load_opencv()
        capture = opencv.VideoCapture(self.device_path, opencv.CAP_V4L2)
        # FOURCC must be set before the frame size, or the driver picks a mode
        # for the previous format and silently gives back a different size.
        capture.set(opencv.CAP_PROP_FOURCC, opencv.VideoWriter_fourcc(*self.pixel_format))
        capture.set(opencv.CAP_PROP_FRAME_WIDTH, self.width)
        capture.set(opencv.CAP_PROP_FRAME_HEIGHT, self.height)
        capture.set(opencv.CAP_PROP_FPS, self.rate_hz)

        if not capture.isOpened():
            capture.release()
            self._controls.close()
            self._controls = None
            raise RuntimeError(
                f"could not open {self.device_path} for capture. Another process may hold "
                f"the streaming interface — control commands share the device, but only one "
                f"process may stream at a time. Check with `lsof {self.device_path}`."
            )

        self._capture = capture

        # Negotiated geometry can differ from the request; trust the driver.
        self.width = int(capture.get(opencv.CAP_PROP_FRAME_WIDTH)) or self.width
        self.height = int(capture.get(opencv.CAP_PROP_FRAME_HEIGHT)) or self.height

        for _ in range(self.warmup_frames):
            capture.read()

    def open_controls(self) -> None:
        """Open only the control plane: aim and read the camera without streaming.

        WHY: control transfers do not contend with video (docs/Log.md, Finding
        3), so another process may hold the stream while this one steers. Image
        controls are deliberately NOT applied here: re-baselining them under
        another application's live picture would change it without asking.
        :meth:`open` later adds the stream to an object opened this way.
        """

        if self._controls is not None:
            return
        self.device_path = resolve_device_path(self.requested_device_path)
        self._controls = V4l2ControlPlane(self.device_path)
        self._controls.open()
        self._load_auto_mount()

    def close(self) -> None:
        if self._capture is not None:
            self._capture.release()
            self._capture = None
        self._encoded = False
        if self._controls is not None:
            self._controls.close()
            self._controls = None

    def identity(self) -> dict[str, Any]:
        """Who the opened camera says it is: its USB descriptor from sysfs (``discovery.identity_of``'s keys). Fields the
        device does not report read None, with the reason in ``unknown``. Passive: reads sysfs, sends nothing."""

        if self.device_path is None:
            raise RuntimeError("identity() needs an open camera (open() resolves which device it is)")
        return identity_of(usb_descriptor(self.device_path),
                           route=f"the USB descriptor of {self.device_path} in sysfs (idVendor, idProduct, "
                                 "manufacturer, product, serial, bcdDevice)")

    def _load_auto_mount(self) -> None:
        if self.device_path is not None:
            self._model = family_of_device(self.device_path)
        if self._auto_mount and self.device_path is not None:
            self._mount = mount_for(camera_key(self.device_path))

    @property
    def model(self) -> CameraFamily:
        """The camera family (:mod:`driver_obsbot.families`): pan/tilt signs and lens.

        A product line, not a physics model: the firmware twin's optics are its ``camera_model`` (robot_models'
        PinholeCameraModel, plugged with ``FirmwareTwin(model=...)``)."""

        return self._model

    @property
    def mount(self) -> CameraMount:
        """How the camera is mounted; set it to change that from the next frame and command.

        Assigning one also stops ``"auto"`` from reloading the saved mount at
        the next open.  ``None`` sets the identity mount.
        """

        return self._mount

    @mount.setter
    def mount(self, mount: CameraMount | None) -> None:
        if mount is not None and not isinstance(mount, CameraMount):
            raise TypeError(f"mount must be a CameraMount or None, got {mount!r}")
        self._auto_mount = False
        self._mount = IDENTITY if mount is None else mount

    @property
    def frame_size(self) -> tuple[int, int]:
        """``(width, height)`` of the frames :meth:`read` delivers, after the mount's turn."""

        return self._mount.view_size(self.width, self.height)

    @staticmethod
    def rotate_picture(pixels: Any, rotation_deg: int) -> Any:
        """``pixels`` turned clockwise by ``rotation_deg`` (0, 90, 180 or 270).

        0 returns the array itself; any other turn returns a new array.
        """

        if rotation_deg == 0:
            return pixels
        opencv = _load_opencv()
        codes = {
            90: opencv.ROTATE_90_CLOCKWISE,
            180: opencv.ROTATE_180,
            270: opencv.ROTATE_90_COUNTERCLOCKWISE,
        }
        if rotation_deg not in codes:
            raise ValueError(f"rotation_deg must be 0, 90, 180 or 270, got {rotation_deg!r}")
        return opencv.rotate(pixels, codes[rotation_deg])

    @property
    def control_plane(self) -> V4l2ControlPlane:
        """The open V4L2 control plane, for controls this class has no typed method for.

        Raw driver units and the driver's sign convention -- use :meth:`move_to`
        for pan and tilt, which owns the degree conversion and the pan sign.
        """

        return self._require_controls()

    def _require_capture(self) -> Any:
        if self._capture is None:
            raise RuntimeError("camera is not open; call open() or use it as a context manager")
        return self._capture

    def _require_controls(self) -> V4l2ControlPlane:
        if self._controls is None:
            raise RuntimeError("camera is not open; call open() or use it as a context manager")
        return self._controls

    # ------------------------------------------------------------------ capture

    def read(self, *, with_pose: bool = False) -> CameraFrame:
        """Capture one frame, raising if the device fails to deliver.

        ``with_pose=True`` also reads pan/tilt/zoom, costing three extra ioctls.
        Leave it off in a hot loop unless a consumer needs the pose per frame.

        The frame is already turned by :attr:`mount`, so its size is
        :attr:`frame_size`, not the device mode.
        """

        rotation = self._mount.picture_rotation_deg
        capture = self._require_capture()
        if self._encoded:
            raise RuntimeError(f"{self.device_path}: this capture hands back encoded frames (read_encoded); "
                               "open another camera object to read pixels")
        succeeded, pixels = capture.read()
        sample_time_s = time.monotonic()
        if not succeeded or pixels is None:
            raise RuntimeError(
                f"{self.device_path}: capture returned no frame. The device may have been "
                f"unplugged, or another process may have taken the streaming interface."
            )

        # A turn already returns a fresh array; the unturned buffer is reused by
        # the capture backend, so it is copied out.
        owned = pixels.copy() if rotation == 0 else self.rotate_picture(pixels, rotation)
        owned.setflags(write=False)
        return CameraFrame(
            pixels=owned,
            width=owned.shape[1],
            height=owned.shape[0],
            sample_time_s=sample_time_s,
            pixel_format=self.pixel_format,
            ptz=self.ptz if with_pose else None,
        )

    def read_encoded(self) -> EncodedFrame:
        """Capture one frame as the camera sent it: an MJPG stream's frame is a whole JPEG, no decode.

        WHY (driver_obsbot PEP 0006, Zach 2026-12-11 "Foxglove level latency"): a viewer paints the camera's own JPEG;
        decoding to 6 MB of bgr8 and re-encoding it on the way cost latency and CPU. The first call switches this
        capture to raw buffers (OpenCV V4L2 ``CAP_PROP_CONVERT_RGB`` 0: ``read()`` then returns the buffer the kernel
        filled), so :meth:`read` refuses on it afterwards. ``sample_time_s`` is the V4L2 buffer timestamp (the
        kernel's monotonic clock, ``CAP_PROP_POS_MSEC``) when it is plausible, else when the read returned. The mount
        cannot turn an encoded picture, so a turned mount is refused.
        """

        if self.pixel_format != "MJPG":
            raise ValueError(f"{self.device_path}: encoded frames need the MJPG stream, not {self.pixel_format}")
        if self._mount.picture_rotation_deg:
            raise ValueError(f"{self.device_path}: the mount turns the picture "
                             f"{self._mount.picture_rotation_deg} deg; an encoded frame cannot be turned")
        capture = self._require_capture()
        opencv = _load_opencv()
        if not self._encoded:
            capture.set(opencv.CAP_PROP_CONVERT_RGB, 0)
            self._encoded = True
        succeeded, buffer = capture.read()
        returned = time.monotonic()
        if not succeeded or buffer is None or not buffer.size:
            raise RuntimeError(
                f"{self.device_path}: capture returned no frame. The device may have been "
                f"unplugged, or another process may have taken the streaming interface."
            )
        kernel = float(capture.get(opencv.CAP_PROP_POS_MSEC)) / 1000.0
        # WHY the check: the buffer stamp is the kernel's monotonic clock (uvcvideo's default); anything else (0, a
        # driver on another clock) falls back to when the read returned rather than inventing a capture time
        sample_time_s = kernel if 0.0 <= returned - kernel < 1.0 else returned
        data = buffer.reshape(-1).copy()  # WHY copy: the backend reuses its buffer on the next read
        data.setflags(write=False)
        return EncodedFrame(data=data, sample_time_s=sample_time_s, format="jpeg")

    def observe(self, *, with_pose: bool = False) -> CameraObservation:
        """Capture one frame, returning failure as data instead of raising.

        Use this inside a control loop: a USB glitch becomes an observation with
        ``status="error"`` that the loop can skip, not an exception that kills it.
        """

        if self._capture is None:
            return CameraObservation(
                status="error",
                reason="camera is not open",
                device_path=self.device_path,
            )
        try:
            frame = self.read(with_pose=with_pose)
        except (RuntimeError, ValueError, OSError) as exc:
            return CameraObservation(
                status="error",
                reason=f"{type(exc).__name__}: {exc}",
                device_path=self.device_path,
            )
        return CameraObservation(status="ok", frame=frame, device_path=self.device_path)

    # --------------------------------------------------------------------- PTZ

    @property
    def limits(self) -> PtzLimits:
        """Travel limits read from the camera, in the view frame of :attr:`mount`."""

        return self._mount.view_limits(self._device_limits())

    def _device_limits(self) -> PtzLimits:
        """Travel limits in the device frame (the driver's sign convention).

        Negating pan swaps its minimum and maximum, so the bounds are sorted
        rather than assumed symmetric — a model with an asymmetric pan range
        would otherwise produce a min above its max.
        """

        controls = self._require_controls()
        pan = controls.describe("pan_absolute")
        tilt = controls.describe("tilt_absolute")
        zoom = controls.describe("zoom_absolute")

        pan_bounds = sorted(
            (
                self._model.pan_sign * pan.minimum / ARCSECONDS_PER_DEGREE,
                self._model.pan_sign * pan.maximum / ARCSECONDS_PER_DEGREE,
            )
        )
        tilt_bounds = sorted(
            (
                self._model.tilt_sign * tilt.minimum / ARCSECONDS_PER_DEGREE,
                self._model.tilt_sign * tilt.maximum / ARCSECONDS_PER_DEGREE,
            )
        )
        return PtzLimits(
            pan_min_deg=pan_bounds[0],
            pan_max_deg=pan_bounds[1],
            pan_step_deg=abs(pan.step) / ARCSECONDS_PER_DEGREE,
            tilt_min_deg=tilt_bounds[0],
            tilt_max_deg=tilt_bounds[1],
            tilt_step_deg=abs(tilt.step) / ARCSECONDS_PER_DEGREE,
            zoom_min=zoom.minimum,
            zoom_max=zoom.maximum,
        )

    @property
    def ptz(self) -> PtzState:
        """Where the camera is aimed right now, in the view frame of :attr:`mount`.

        Positive ``pan_deg`` means the view is aimed to **its right**; see
        :data:`PAN_SIGN` for the measurement behind that convention.
        """

        device = self._device_ptz()
        pan_deg, tilt_deg = self._mount.view_from_device(device.pan_deg, device.tilt_deg)
        return PtzState(pan_deg=pan_deg, tilt_deg=tilt_deg, zoom=device.zoom)

    def _device_ptz(self) -> PtzState:
        controls = self._require_controls()
        return PtzState(
            pan_deg=self._model.pan_sign * controls.get("pan_absolute") / ARCSECONDS_PER_DEGREE,
            tilt_deg=self._model.tilt_sign * controls.get("tilt_absolute") / ARCSECONDS_PER_DEGREE,
            zoom=controls.get("zoom_absolute"),
        )

    def move_to(
        self,
        *,
        pan_deg: float | None = None,
        tilt_deg: float | None = None,
        zoom: int | None = None,
    ) -> PtzState:
        """Command an absolute aim in the view frame; unspecified axes hold position.

        Positive ``pan_deg`` aims right, positive ``tilt_deg`` aims up, as seen
        in the delivered picture (:attr:`mount`).

        Requests are clamped into the camera's reported range rather than
        rejected, so a visual-servo loop saturates at the stop instead of
        raising.  Returns the pose the camera reports afterwards — the motor
        quantises to its step size, so this is the truth, not the request.
        """

        controls = self._require_controls()
        mount = self._mount
        device = self._device_ptz()
        limits = self._device_limits()
        current_pan, current_tilt = mount.view_from_device(device.pan_deg, device.tilt_deg)

        target_view = (
            current_pan if pan_deg is None else float(pan_deg),
            current_tilt if tilt_deg is None else float(tilt_deg),
        )
        target_pan, target_tilt = mount.device_from_view(*target_view)
        target_zoom = device.zoom if zoom is None else int(zoom)
        target_pan, target_tilt, target_zoom = limits.clamp(target_pan, target_tilt, target_zoom)
        # A device axis is written only when the view axis driving it was asked for.
        asked = (pan_deg is not None, tilt_deg is not None)
        driven_by = {mount.device_axis(view_axis)[0]: asked[view_axis] for view_axis in (0, 1)}

        if driven_by[0]:
            controls.set("pan_absolute",
                         round(self._model.pan_sign * target_pan * ARCSECONDS_PER_DEGREE))
        if driven_by[1]:
            controls.set("tilt_absolute",
                         round(self._model.tilt_sign * target_tilt * ARCSECONDS_PER_DEGREE))
        if zoom is not None:
            controls.set("zoom_absolute", target_zoom)

        return self.ptz

    def move_by(
        self,
        *,
        pan_deg: float = 0.0,
        tilt_deg: float = 0.0,
        zoom: int = 0,
    ) -> PtzState:
        """Nudge the aim relative to where it currently points, in the view frame.

        This is what a text-driven agent almost always wants: "look a bit
        further right" rather than "go to absolute +37 degrees".
        """

        current = self.ptz
        return self.move_to(
            pan_deg=current.pan_deg + float(pan_deg),
            tilt_deg=current.tilt_deg + float(tilt_deg),
            zoom=current.zoom + int(zoom),
        )

    def center(self) -> PtzState:
        """Return the gimbal to pan 0, tilt 0 and the widest zoom."""

        return self.move_to(pan_deg=0.0, tilt_deg=0.0, zoom=self.limits.zoom_min)

    # ---------------------------------------------------------- image controls

    def neutral_image_controls(self) -> ImageControls:
        """This camera's driver defaults for the controls :meth:`ImageControls.neutral` sets.

        WHY read them: the scales differ per model (OBSBOT brightness 0..100,
        default 50; EMEET PIXY 0..255, default 128), so the OBSBOT's literal
        50s would darken a PIXY. On the Tiny 4K these equal ``neutral()``.
        """

        control_plane = self._require_controls()
        defaults: dict[str, int] = {}
        for name in vars(ImageControls.neutral()):
            if getattr(ImageControls.neutral(), name) is None:
                continue
            try:
                defaults[name] = control_plane.describe(name).default
            except (V4l2ControlError, KeyError, OSError):
                continue
        if "white_balance_automatic" in defaults:
            defaults["white_balance_automatic"] = bool(defaults["white_balance_automatic"])
        return ImageControls(**defaults)

    def _as_device_controls(self, controls: ImageControls) -> ImageControls:
        """``ImageControls.neutral()`` means "this camera's defaults"; anything else is literal."""

        if controls == ImageControls.neutral() and self._model is not OBSBOT:
            return self.neutral_image_controls()
        return controls

    def apply_image_controls(self, controls: ImageControls) -> dict[str, int]:
        """Write the non-``None`` controls, returning what the driver accepted.

        Controls the device reports as inactive are skipped rather than raising:
        white-balance temperature is inactive while automatic white balance is
        on, and that is a normal configuration, not a failure.  Every skip is
        recorded in the returned mapping by its absence.
        """

        control_plane = self._require_controls()
        controls = self._as_device_controls(controls)
        accepted: dict[str, int] = {}
        for name, value in controls.as_requested_pairs():
            try:
                accepted[name] = control_plane.set(name, value)
            except V4l2ControlError:
                continue
        return accepted

    def read_image_controls(self) -> ImageControls:
        """Read back the image controls currently in the camera's firmware."""

        control_plane = self._require_controls()
        values = control_plane.snapshot(
            (
                "brightness",
                "contrast",
                "saturation",
                "gain",
                "sharpness",
                "backlight_compensation",
                "white_balance_automatic",
                "white_balance_temperature_k",
                "power_line_frequency",
            )
        )
        automatic = values.get("white_balance_automatic")
        return ImageControls(
            brightness=values.get("brightness"),
            contrast=values.get("contrast"),
            saturation=values.get("saturation"),
            gain=values.get("gain"),
            sharpness=values.get("sharpness"),
            backlight_compensation=values.get("backlight_compensation"),
            white_balance_automatic=None if automatic is None else bool(automatic),
            white_balance_temperature_k=values.get("white_balance_temperature_k"),
            power_line_frequency=values.get("power_line_frequency"),
        )

    # ------------------------------------------------- config (V4L2 controls, raw)

    @classmethod
    def from_config(cls, config: ObsbotConfig) -> Any:
        """A camera built from an :class:`~driver_obsbot.config.ObsbotConfig` (not opened)."""

        return cls(**config.camera_kwargs())

    def conf_names(self) -> tuple[str, ...]:
        """The controls this device exposes, by this package's names (``CONTROL_IDS``)."""

        control_plane = self._require_controls()
        names: list[str] = []
        for name in CONTROL_IDS:
            try:
                control_plane.describe(name)
            except V4l2ControlError:
                continue
            names.append(name)
        return tuple(names)

    def conf_describe(self, name: str) -> ControlDescriptor:
        """Range, step, default, type and flags (inactive, read-only) as the device reports them now."""

        return self._require_controls().describe(name)

    def conf_menu(self, name: str) -> dict[int, str]:
        """A menu control's entries as the device lists them (holes absent)."""

        return self._require_controls().menu_items(name)

    def conf_get(self, name: str) -> int:
        """One control's current value, raw V4L2 units (pan/tilt in device arc-seconds).

        Raises ``KeyError`` for a name this package does not know and :class:`V4l2ControlError`
        when the device will not answer.
        """

        return self._require_controls().get(name)

    def conf_set(self, name: str, value: int) -> int:
        """Write one control, raw V4L2 units, and return what the device reports afterwards.

        The device decides, on both backends: an out-of-range integer is clamped, an off-step one
        rounded to the nearest step, a menu index it does not list refused
        (:class:`V4l2ControlError`, EINVAL), an inactive control refused
        (:class:`~driver_obsbot.v4l2.ControlUnavailableError`: turn its automatic master off
        first). ``pan_absolute`` / ``tilt_absolute`` are the DEVICE's sign and frame: use
        :meth:`move_to` for degrees in the picture's frame.
        """

        return self._require_controls().set(name, value)

    def conf_table(self) -> dict[str, dict[str, Any]]:
        """Every control's value and description, JSON-ready (the service's ``conf_list``)."""

        table: dict[str, dict[str, Any]] = {}
        for name in self.conf_names():
            descriptor = self.conf_describe(name)
            row: dict[str, Any] = {
                "value": self.conf_get(name), "minimum": descriptor.minimum,
                "maximum": descriptor.maximum, "step": descriptor.step,
                "default": descriptor.default, "type": descriptor.control_type,
                "writable": descriptor.writable, "inactive": descriptor.inactive,
                "driver_name": descriptor.driver_name,
            }
            if descriptor.is_menu:
                row["menu"] = {str(index): label for index, label in self.conf_menu(name).items()}
            table[name] = row
        return table

    def apply_controls(self, controls: Mapping[str, int]) -> dict[str, int]:
        """Write several controls, automatic masters first, returning what the device reports.

        WHY masters first: ``white_balance_automatic=0`` must land before
        ``white_balance_temperature_k`` or the device refuses the temperature as inactive.
        The first refusal raises (the caller asked for these values; a silent skip would hide it),
        unlike :meth:`apply_image_controls`, which skips inactive controls by design.
        """

        requested = check_control_names(controls)
        order = sorted(requested, key=lambda name: (name not in _MASTERS, list(requested).index(name)))
        return {name: self.conf_set(name, requested[name]) for name in order}


#: uvcvideo's automatic "master" controls on this camera (controls.MASTERS without the import cycle).
_MASTERS = ("white_balance_automatic", "auto_exposure", "focus_automatic_continuous")

#: errno values with which a device REFUSES a value (vs. a device that is gone: ENODEV, EIO, ...).
REFUSAL_ERRNOS = frozenset({errno.EINVAL, errno.ERANGE, errno.EACCES})


def check_control_names(controls: Mapping[str, int] | None) -> dict[str, int]:
    """``controls`` as a plain dict, every name known (``KeyError`` names the known ones)."""

    if not controls:
        return {}
    out: dict[str, int] = {}
    for name, value in dict(controls).items():
        if name not in CONTROL_IDS:
            known = ", ".join(sorted(CONTROL_IDS))
            raise KeyError(f"unknown control {name!r}; known controls: {known}")
        if isinstance(value, bool):
            value = int(value)
        if not isinstance(value, int):
            raise TypeError(f"control {name!r} takes an integer (raw V4L2 units), got {value!r}")
        out[name] = value
    return out
