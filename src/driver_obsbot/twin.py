"""A digital twin of the OBSBOT with the base driver's API, for tests and for running the dora graph
with no camera.

:class:`ObsbotPtzCameraTwin` takes the same constructor arguments as
:class:`~driver_obsbot.camera.ObsbotPtzCamera` and answers the same calls the network node and
the agent use (``open``, ``open_controls``, ``close``, ``observe``, ``read``, ``ptz``, ``limits``,
``move_to``, ``move_by``, ``center``, ``frame_size``, ``mount``, ``device_path``, ``width``,
``height``). WHY the real API (Zach, 2026-10-25, robotparts' rule): "the twin uses the real driver's
interface and configuration", so the whole stack above a driver is tested against a simulated one.

What it models, from the real camera's measured behaviour (DATASHEET.md, docs/Log.md):

- the Tiny 4K's travel and steps (pan +-130 deg in 1 deg steps, tilt +-90 deg in 2 deg steps,
  zoom 0-100), with requests clamped and quantised as the motor does;
- the gimbal slewing to its target (``SLEW_DEG_PER_S``), so a picture taken too early shows the
  old view, which is what ``settle`` is for, while ``ptz`` reads back the COMMANDED pose at once,
  as the real control plane does (obsbot-agent's ``at_limit`` relies on it);
- one device shared by every object opened on the same ``device_path``: control is shared, the
  stream is exclusive (a second ``open()`` raises the real driver's RuntimeError);
- a synthetic scene that shifts with pan / tilt and magnifies with zoom, so tests can see a move;
- every V4L2 control of the Tiny 4K (controls.py): ``conf_get`` / ``conf_set`` answer as the UVC
  device does (clamp, step, menu holes, inactive under an automatic master), and values persist on
  the device across objects and opens, as the camera's firmware keeps them.

WHY the PTZ, image-control and conf methods are the real driver's own functions, borrowed below
rather than rewritten (driver_obsbot, 2026-12-10): the twin then differs from the real camera ONLY
behind the ioctl (controls.TwinControlPlane), so sign conventions, clamping, the mount, image
controls and config cannot drift between the two backends.

It needs numpy (the frames); nothing else.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from typing import Any

from collections.abc import Mapping

from .camera import DEFAULT_WARMUP_FRAMES, NEUTRAL_IMAGE_CONTROLS, ObsbotPtzCamera, check_control_names
from .controls import TwinControlPlane, initial_values
from .models import OBSBOT, PtzModel
from .mount import IDENTITY, CameraMount
from .types import CameraFrame, CameraObservation, ImageControls, PixelFormat, PtzLimits, PtzState

TWIN_DEVICE = "twin:obsbot"
LIMITS = PtzLimits(pan_min_deg=-130.0, pan_max_deg=130.0, pan_step_deg=1.0,
                   tilt_min_deg=-90.0, tilt_max_deg=90.0, tilt_step_deg=2.0,
                   zoom_min=0, zoom_max=100)
SLEW_DEG_PER_S = 120.0
ZOOM_PER_S = 200.0


@dataclass
class _Device:
    pan: float = 0.0
    tilt: float = 0.0
    zoom: float = 0.0
    target: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    last: float = field(default_factory=time.monotonic)
    streamer: int | None = None  # id() of the object holding the stream
    lock: threading.Lock = field(default_factory=threading.Lock)
    #: Every non-PTZ V4L2 control's value (controls.py), the camera's "firmware".
    values: dict[str, int] = field(default_factory=initial_values)

    def advance_now(self) -> None:
        self.advance(time.monotonic())

    def advance(self, now: float) -> None:
        dt, self.last = max(0.0, now - self.last), now

        def toward(value: float, goal: float, rate: float) -> float:
            step = rate * dt
            return goal if abs(goal - value) <= step else value + step * (1 if goal > value else -1)

        self.pan = toward(self.pan, self.target[0], SLEW_DEG_PER_S)
        self.tilt = toward(self.tilt, self.target[1], SLEW_DEG_PER_S)
        self.zoom = toward(self.zoom, self.target[2], ZOOM_PER_S)


_DEVICES: dict[str, _Device] = {}
_DEVICES_LOCK = threading.Lock()


def twin_device(device_path: str = TWIN_DEVICE) -> _Device:
    with _DEVICES_LOCK:
        return _DEVICES.setdefault(device_path, _Device())


def reset_twins() -> None:
    with _DEVICES_LOCK:
        _DEVICES.clear()


class ObsbotPtzCameraTwin:
    """The OBSBOT with no OBSBOT: :class:`ObsbotPtzCamera`'s constructor, methods and errors.

    Differences, all deliberate: ``mount="auto"`` is the identity mount (the twin never reads this
    machine's mounts.json); ``warmup_frames`` is accepted and not spent (the synthetic stream has
    no stale buffers); ``initial_pose`` (twin only) places the gimbal at first open.
    """

    def __init__(self, device_path: str | None = None, *, width: int = 1920, height: int = 1080,
                 pixel_format: PixelFormat = "MJPG", rate_hz: float = 30.0,
                 image_controls: ImageControls | None = NEUTRAL_IMAGE_CONTROLS,
                 warmup_frames: int = DEFAULT_WARMUP_FRAMES, mount: CameraMount | None | str = "auto",
                 controls: Mapping[str, int] | None = None,
                 initial_pose: PtzState | None = None):
        # The real driver's argument checks, word for word (camera.py).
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
        self.width, self.height = int(width), int(height)
        self.pixel_format: PixelFormat = pixel_format
        self.rate_hz = float(rate_hz)
        self.image_controls = image_controls
        self.warmup_frames = int(warmup_frames)
        self.controls: dict[str, int] = check_control_names(controls)
        self.device_path: str | None = None
        self._auto_mount = False
        self._mount = mount if isinstance(mount, CameraMount) else IDENTITY
        self._model: PtzModel = OBSBOT
        self._controls: TwinControlPlane | None = None
        self._streaming = False
        self._next_frame = 0.0
        self._initial_pose = initial_pose

    # ---- lifecycle (the real driver's) -------------------------------------------------------
    def __enter__(self) -> ObsbotPtzCameraTwin:
        self.open()
        return self

    def __exit__(self, *_exception_details: object) -> None:
        self.close()

    @property
    def is_open(self) -> bool:
        return self._streaming

    def _device(self) -> _Device:
        return twin_device(self.device_path or TWIN_DEVICE)

    def open_controls(self) -> None:
        if self._controls is not None:
            return
        self.device_path = self.requested_device_path or TWIN_DEVICE
        self._controls = TwinControlPlane(self.device_path, self._device(),
                                          pan_sign=self._model.pan_sign, tilt_sign=self._model.tilt_sign)
        self._controls.open()
        if self._initial_pose is not None:
            device = self._device()
            with device.lock:
                device.pan = device.target[0] = self._initial_pose.pan_deg
                device.tilt = device.target[1] = self._initial_pose.tilt_deg
                device.zoom = device.target[2] = float(self._initial_pose.zoom)

    def open(self) -> None:
        """The real open's order: controls, image controls, configured controls, then the stream."""

        if self._streaming:
            return
        self.open_controls()
        if self.image_controls is not None:
            self.apply_image_controls(self.image_controls)
        if self.controls:
            try:
                self.apply_controls(self.controls)
            except Exception:
                self._controls.close()
                self._controls = None
                raise
        device = self._device()
        with device.lock:
            held = device.streamer not in (None, id(self))
            if not held:
                device.streamer = id(self)
        if held:
            # As the real open: a failed stream open closes this object's control plane too.
            self._controls.close()
            self._controls = None
            raise RuntimeError(
                f"could not open {self.device_path} for capture. Another process may hold "
                "the streaming interface (twin)")
        self._streaming = True

    def close(self) -> None:
        if self._streaming:
            device = self._device()
            with device.lock:
                if device.streamer == id(self):
                    device.streamer = None
        self._streaming = False
        if self._controls is not None:
            self._controls.close()
            self._controls = None

    # ---- the real driver's code, above the ioctl ---------------------------------------------
    # WHY borrowed by descriptor (the module docstring says why): one implementation, two devices.
    model = ObsbotPtzCamera.__dict__["model"]
    mount = ObsbotPtzCamera.__dict__["mount"]
    frame_size = ObsbotPtzCamera.__dict__["frame_size"]
    rotate_picture = ObsbotPtzCamera.__dict__["rotate_picture"]
    control_plane = ObsbotPtzCamera.__dict__["control_plane"]
    _require_controls = ObsbotPtzCamera.__dict__["_require_controls"]
    limits = ObsbotPtzCamera.__dict__["limits"]
    _device_limits = ObsbotPtzCamera.__dict__["_device_limits"]
    ptz = ObsbotPtzCamera.__dict__["ptz"]
    _device_ptz = ObsbotPtzCamera.__dict__["_device_ptz"]
    move_to = ObsbotPtzCamera.__dict__["move_to"]
    move_by = ObsbotPtzCamera.__dict__["move_by"]
    center = ObsbotPtzCamera.__dict__["center"]
    neutral_image_controls = ObsbotPtzCamera.__dict__["neutral_image_controls"]
    _as_device_controls = ObsbotPtzCamera.__dict__["_as_device_controls"]
    apply_image_controls = ObsbotPtzCamera.__dict__["apply_image_controls"]
    read_image_controls = ObsbotPtzCamera.__dict__["read_image_controls"]
    from_config = ObsbotPtzCamera.__dict__["from_config"]
    conf_names = ObsbotPtzCamera.__dict__["conf_names"]
    conf_describe = ObsbotPtzCamera.__dict__["conf_describe"]
    conf_menu = ObsbotPtzCamera.__dict__["conf_menu"]
    conf_get = ObsbotPtzCamera.__dict__["conf_get"]
    conf_set = ObsbotPtzCamera.__dict__["conf_set"]
    conf_table = ObsbotPtzCamera.__dict__["conf_table"]
    apply_controls = ObsbotPtzCamera.__dict__["apply_controls"]

    # ---- capture -----------------------------------------------------------------------------
    def read(self, *, with_pose: bool = False) -> CameraFrame:
        import numpy

        if not self._streaming:
            raise RuntimeError("camera is not open; call open() or use it as a context manager")
        now = time.monotonic()
        if now < self._next_frame:  # deliver at the stream's rate, as a UVC read blocks
            time.sleep(self._next_frame - now)
        self._next_frame = max(now, self._next_frame) + 1.0 / self.rate_hz
        device = self._device()
        with device.lock:
            device.advance(time.monotonic())
            pose = PtzState(pan_deg=device.pan, tilt_deg=device.tilt, zoom=round(device.zoom))
        width, height = self.frame_size
        magnify = 1.0 + pose.zoom / 50.0
        # A world of 10-degree tiles: each pixel's direction from the aim, through a 80 deg lens.
        degrees_per_px = 80.0 / width / magnify
        xs = pose.pan_deg + (numpy.arange(width) - width / 2) * degrees_per_px
        ys = pose.tilt_deg - (numpy.arange(height) - height / 2) * degrees_per_px
        tiles = ((numpy.floor(xs / 10.0)[None, :] + numpy.floor(ys / 10.0)[:, None]) % 2)
        pixels = numpy.empty((height, width, 3), dtype=numpy.uint8)
        pixels[..., 0] = (60 + 120 * tiles).astype(numpy.uint8)
        pixels[..., 1] = numpy.clip(128 + xs, 0, 255).astype(numpy.uint8)[None, :]
        pixels[..., 2] = numpy.clip(128 + ys, 0, 255).astype(numpy.uint8)[:, None]
        pixels.setflags(write=False)
        return CameraFrame(pixels=pixels, width=width, height=height, sample_time_s=time.monotonic(),
                           pixel_format="MJPG", ptz=self.ptz if with_pose else None)

    def observe(self, *, with_pose: bool = False) -> CameraObservation:
        if not self._streaming:
            return CameraObservation(status="error", reason="camera is not open",
                                     device_path=self.device_path)
        return CameraObservation(status="ok", frame=self.read(with_pose=with_pose),
                                 device_path=self.device_path)
