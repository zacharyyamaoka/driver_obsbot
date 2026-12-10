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
- a synthetic scene that shifts with pan / tilt and magnifies with zoom, so tests can see a move.

It needs numpy (the frames); nothing else.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field
from typing import Any

from .mount import IDENTITY, CameraMount
from .types import CameraFrame, CameraObservation, PtzLimits, PtzState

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
    def __init__(self, device_path: str | None = None, *, width: int = 1920, height: int = 1080,
                 pixel_format: str = "MJPG", rate_hz: float = 30.0, image_controls: Any = None,
                 warmup_frames: int = 0, mount: CameraMount | None | str = "auto",
                 initial_pose: PtzState | None = None):
        self.requested_device_path = device_path
        self.width, self.height = int(width), int(height)
        self.pixel_format = pixel_format
        self.rate_hz = float(rate_hz)
        self.image_controls = image_controls
        self.device_path: str | None = None
        self._mount = mount if isinstance(mount, CameraMount) else IDENTITY
        self._controls_open = False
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
        if self._controls_open:
            return
        self.device_path = self.requested_device_path or TWIN_DEVICE
        self._controls_open = True
        if self._initial_pose is not None:
            device = self._device()
            with device.lock:
                device.pan = device.target[0] = self._initial_pose.pan_deg
                device.tilt = device.target[1] = self._initial_pose.tilt_deg
                device.zoom = device.target[2] = float(self._initial_pose.zoom)

    def open(self) -> None:
        if self._streaming:
            return
        self.open_controls()
        device = self._device()
        with device.lock:
            if device.streamer not in (None, id(self)):
                raise RuntimeError(
                    f"could not open {self.device_path} for capture. Another process may hold "
                    "the streaming interface (twin)")
            device.streamer = id(self)
        self._streaming = True

    def close(self) -> None:
        if self._streaming:
            device = self._device()
            with device.lock:
                if device.streamer == id(self):
                    device.streamer = None
        self._streaming = False
        self._controls_open = False

    @property
    def mount(self) -> CameraMount:
        return self._mount

    @property
    def frame_size(self) -> tuple[int, int]:
        return self._mount.view_size(self.width, self.height)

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

    # ---- PTZ ---------------------------------------------------------------------------------
    def _require_controls(self) -> _Device:
        if not self._controls_open:
            raise RuntimeError("camera is not open; call open() or use it as a context manager")
        return self._device()

    @property
    def limits(self) -> PtzLimits:
        self._require_controls()
        return LIMITS

    @property
    def ptz(self) -> PtzState:
        device = self._require_controls()
        with device.lock:
            device.advance(time.monotonic())
            return PtzState(pan_deg=device.target[0], tilt_deg=device.target[1],
                            zoom=int(device.target[2]))

    def move_to(self, *, pan_deg: float | None = None, tilt_deg: float | None = None,
                zoom: int | None = None) -> PtzState:
        device = self._require_controls()
        with device.lock:
            device.advance(time.monotonic())
            pan = device.target[0] if pan_deg is None else float(pan_deg)
            tilt = device.target[1] if tilt_deg is None else float(tilt_deg)
            level = device.target[2] if zoom is None else float(zoom)
            pan, tilt, level = LIMITS.clamp(pan, tilt, int(round(level)))
            device.target = [float(round(pan)), float(2 * round(tilt / 2)), float(level)]
            # The real control plane reads back the commanded value at once.
            return PtzState(pan_deg=device.target[0], tilt_deg=device.target[1],
                            zoom=int(device.target[2]))

    def move_by(self, *, pan_deg: float = 0.0, tilt_deg: float = 0.0, zoom: int = 0) -> PtzState:
        current = self.ptz
        return self.move_to(pan_deg=current.pan_deg + pan_deg, tilt_deg=current.tilt_deg + tilt_deg,
                            zoom=current.zoom + int(zoom))

    def center(self) -> PtzState:
        return self.move_to(pan_deg=0.0, tilt_deg=0.0, zoom=LIMITS.zoom_min)
