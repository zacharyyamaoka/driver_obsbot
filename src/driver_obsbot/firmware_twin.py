"""The OBSBOT's firmware twin: what runs ON the camera, as a pure step function, under the real driver's API.

Zach (2026-12-10): "agreed its a firmware twin thats the precise name for this". The twin copies what the device
itself does with a request: the uvcvideo control layer and the camera's PTZ firmware (the control table, clamp and
step, menu holes, controls inactive under an automatic master, values that persist across opens). What the gimbal
then does in the world (its slew) and what the lens sees are physics, behind the plug in :mod:`driver_obsbot.plant`.

Three layers, inside out:

1. **The pure core** (Zach: "we want to follow like functional programming so really the contract than is just
   like the data types"): frozen :class:`FirmwareState`, the four V4L2 control requests as commands
   (:class:`QueryControl`, :class:`GetControl`, :class:`SetControl`, :class:`QueryMenu`), their replies
   (:class:`ControlInfo`, :class:`ControlValue`, :class:`MenuEntry`, :class:`Fault`) and
   ``step(firmware_state, command, dt) -> (firmware_state, reply)``. No locks, no clock, no I/O.
2. **The kernel seam** (:class:`TwinControlPlane`): the real :class:`~driver_obsbot.v4l2.V4l2ControlPlane` with
   only ``_ioctl`` / ``open`` / ``close`` replaced. ``_ioctl`` unpacks the uvcvideo struct into a command, calls
   ``step`` and packs the reply (a :class:`Fault` becomes the ``OSError`` the kernel would raise). Decision 0002.
3. **The camera** (:class:`FirmwareTwin`, formerly ``ObsbotPtzCameraTwin``, still importable under that name): the
   real driver's constructor, methods and errors, the PTZ/conf/image-control methods borrowed from
   :class:`~driver_obsbot.camera.ObsbotPtzCamera`, frames from the plugged-in scene.

One simulated device per ``device_path`` (``twin:<name>``) holds the firmware state and the plant's pose; every
object opened on the same path shares it, as every process shares one camera's controls.
"""

from __future__ import annotations

import errno
import struct
import threading
import time
from collections.abc import Mapping
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import Any, Union

from .camera import DEFAULT_WARMUP_FRAMES, NEUTRAL_IMAGE_CONTROLS, ObsbotPtzCamera, check_control_names
from .controls import BY_ID, MENU, TINY_4K, ControlSpec, kernel_write_value
from .models import OBSBOT, PtzModel
from .mount import IDENTITY, CameraMount
from .plant import GimbalPlant, GimbalPose, SceneRenderer, SlewingGimbal, TiledScene
from .types import CameraFrame, CameraObservation, ImageControls, PixelFormat, PtzLimits, PtzState
from .v4l2 import (
    _CONTROL_LAYOUT,
    _QUERYCTRL_LAYOUT,
    _QUERYMENU_LAYOUT,
    V4L2_CTRL_FLAG_INACTIVE,
    VIDIOC_G_CTRL,
    VIDIOC_QUERYCTRL,
    VIDIOC_QUERYMENU,
    VIDIOC_S_CTRL,
    V4l2ControlPlane,
)

ARCSECONDS_PER_DEGREE = 3600

# ================================================================================================ 1. the pure core


@dataclass(frozen=True)
class FirmwareState:
    """Every control's value as the camera's firmware holds it, by name, in raw device units (pan / tilt in
    arc-seconds, the DEVICE's sign). Read-only all the way down; ``step`` returns a new one."""

    values: Mapping[str, int]

    def __post_init__(self) -> None:
        object.__setattr__(self, "values", MappingProxyType(dict(self.values)))

    def with_value(self, name: str, value: int) -> FirmwareState:
        return FirmwareState({**self.values, name: int(value)})


@dataclass(frozen=True)
class QueryControl:
    """``VIDIOC_QUERYCTRL``: describe one control."""

    control_id: int


@dataclass(frozen=True)
class GetControl:
    """``VIDIOC_G_CTRL``: read one control's value."""

    control_id: int


@dataclass(frozen=True)
class SetControl:
    """``VIDIOC_S_CTRL``: write one control's value."""

    control_id: int
    value: int


@dataclass(frozen=True)
class QueryMenu:
    """``VIDIOC_QUERYMENU``: the label of one menu index."""

    control_id: int
    index: int


Command = Union[QueryControl, GetControl, SetControl, QueryMenu]


@dataclass(frozen=True)
class ControlInfo:
    """The reply to :class:`QueryControl` (``struct v4l2_queryctrl``'s fields)."""

    control_id: int
    control_type: int
    driver_name: str
    minimum: int
    maximum: int
    step: int
    default: int
    flags: int


@dataclass(frozen=True)
class ControlValue:
    """The reply to :class:`GetControl` and :class:`SetControl`: what the firmware holds now."""

    control_id: int
    value: int


@dataclass(frozen=True)
class MenuEntry:
    """The reply to :class:`QueryMenu`."""

    control_id: int
    index: int
    label: str


@dataclass(frozen=True)
class Fault:
    """A request the device refused: the errno the kernel returns (``EINVAL``, ``ERANGE``, ``EACCES``)."""

    errno: int
    message: str


Reply = Union[ControlInfo, ControlValue, MenuEntry, Fault]

_EINVAL = Fault(errno.EINVAL, "Invalid argument")
_BY_NAME_TABLE: dict[str, ControlSpec] = {spec.name: spec for spec in TINY_4K}


def power_up(table: tuple[ControlSpec, ...] = TINY_4K) -> FirmwareState:
    """The firmware at power-up (``ControlSpec.initial`` per row)."""

    return FirmwareState({spec.name: spec.initial for spec in table})


def _flags(state: FirmwareState, spec: ControlSpec) -> int:
    if spec.master is None:
        return 0
    return 0 if state.values[spec.master] == spec.master_manual else V4L2_CTRL_FLAG_INACTIVE


def step(state: FirmwareState, command: Command, dt: float = 0.0) -> tuple[FirmwareState, Reply]:
    """The camera's answer to one control request, and its firmware afterwards. Pure.

    ``dt`` is accepted for the common twin signature; the OBSBOT's control layer has no time-dependent loop (the
    gimbal's motion is the plant's, :mod:`driver_obsbot.plant`). The rules are uvcvideo's (Linux 6.8
    ``uvc_ctrl.c``; controls.py cites each): inactive -> ``EACCES``; menu outside its range -> ``ERANGE``, a hole
    -> ``EINVAL``; integer -> rounded to the step from the minimum, then clamped; boolean -> 0..1.
    """

    del dt
    spec = BY_ID.get(command.control_id)
    if spec is None:
        return state, _EINVAL
    if isinstance(command, QueryControl):
        return state, ControlInfo(spec.control_id, spec.control_type, spec.driver_name, spec.minimum, spec.maximum,
                                  spec.step, spec.default, _flags(state, spec))
    if isinstance(command, GetControl):
        return state, ControlValue(spec.control_id, state.values[spec.name])
    if isinstance(command, QueryMenu):
        label = spec.menu_items.get(command.index)
        if spec.control_type != MENU or label is None:
            return state, _EINVAL
        return state, MenuEntry(spec.control_id, command.index, label)
    if isinstance(command, SetControl):
        if _flags(state, spec) & V4L2_CTRL_FLAG_INACTIVE:  # uvc_ctrl_is_accessible
            return state, Fault(errno.EACCES, "Permission denied")
        try:
            stored = kernel_write_value(spec, command.value)
        except OSError as refused:
            return state, Fault(refused.errno, refused.strerror)
        return state.with_value(spec.name, stored), ControlValue(spec.control_id, stored)
    raise TypeError(f"not a firmware command: {command!r}")


def commanded_pose(state: FirmwareState, *, pan_sign: int, tilt_sign: int) -> GimbalPose:
    """The pose the firmware is driving toward, in the driver's convention (``pan_sign`` / ``tilt_sign`` turn the
    device's raw sign into "positive pan aims right, positive tilt aims up"; the Tiny 4K's pan_sign is -1)."""

    values = state.values
    return GimbalPose(pan_deg=pan_sign * values["pan_absolute"] / ARCSECONDS_PER_DEGREE,
                      tilt_deg=tilt_sign * values["tilt_absolute"] / ARCSECONDS_PER_DEGREE,
                      zoom=float(values["zoom_absolute"]))


def with_commanded_pose(state: FirmwareState, pose: GimbalPose, *, pan_sign: int, tilt_sign: int) -> FirmwareState:
    """``state`` with its PTZ values set to ``pose`` (no clamping: for placing a twin, not for a request)."""

    values = dict(state.values)
    values["pan_absolute"] = round(pan_sign * pose.pan_deg * ARCSECONDS_PER_DEGREE)
    values["tilt_absolute"] = round(tilt_sign * pose.tilt_deg * ARCSECONDS_PER_DEGREE)
    values["zoom_absolute"] = round(pose.zoom)
    return FirmwareState(values)


# ======================================================================================= the simulated device (state)


@dataclass
class _Device:
    """One simulated OBSBOT: its firmware (pure state, replaced by ``step``), the plant's pose and the plug-ins.

    ``pan`` / ``tilt`` / ``zoom`` (the plant's pose) and ``target`` (the commanded pose, in degrees) keep the
    attribute names the earlier twin had, so callers that place a twin by hand keep working.
    """

    firmware: FirmwareState = field(default_factory=power_up)
    pose: GimbalPose = field(default_factory=lambda: GimbalPose(0.0, 0.0, 0.0))
    plant: GimbalPlant = field(default_factory=SlewingGimbal)
    scene: SceneRenderer = field(default_factory=TiledScene)
    pan_sign: int = OBSBOT.pan_sign
    tilt_sign: int = OBSBOT.tilt_sign
    last: float = field(default_factory=time.monotonic)
    streamer: int | None = None  # id() of the object holding the stream
    lock: threading.Lock = field(default_factory=threading.Lock)

    # ---- the plant's pose, by axis
    @property
    def pan(self) -> float:
        return self.pose.pan_deg

    @pan.setter
    def pan(self, value: float) -> None:
        self.pose = GimbalPose(float(value), self.pose.tilt_deg, self.pose.zoom)

    @property
    def tilt(self) -> float:
        return self.pose.tilt_deg

    @tilt.setter
    def tilt(self, value: float) -> None:
        self.pose = GimbalPose(self.pose.pan_deg, float(value), self.pose.zoom)

    @property
    def zoom(self) -> float:
        return self.pose.zoom

    @zoom.setter
    def zoom(self, value: float) -> None:
        self.pose = GimbalPose(self.pose.pan_deg, self.pose.tilt_deg, float(value))

    # ---- the firmware's commanded pose, in degrees
    @property
    def target(self) -> list[float]:
        pose = commanded_pose(self.firmware, pan_sign=self.pan_sign, tilt_sign=self.tilt_sign)
        return [pose.pan_deg, pose.tilt_deg, pose.zoom]

    @target.setter
    def target(self, value: list[float]) -> None:
        self.firmware = with_commanded_pose(self.firmware, GimbalPose(*map(float, value)),
                                            pan_sign=self.pan_sign, tilt_sign=self.tilt_sign)

    def advance_now(self) -> None:
        self.advance(time.monotonic())

    def advance(self, now: float) -> None:
        """Drive the plant from its last update to ``now`` toward the commanded pose (call with ``lock`` held)."""

        dt, self.last = max(0.0, now - self.last), now
        target = commanded_pose(self.firmware, pan_sign=self.pan_sign, tilt_sign=self.tilt_sign)
        self.pose = self.plant.step(self.pose, target, dt)

    def apply(self, command: Command) -> Reply:
        """One control request through the pure core (call with ``lock`` held). A PTZ write first integrates the
        slew so far, so the plant starts its new move from where it really is."""

        if isinstance(command, SetControl):
            self.advance_now()
        self.firmware, reply = step(self.firmware, command)
        return reply


_DEVICES: dict[str, _Device] = {}
_DEVICES_LOCK = threading.Lock()
TWIN_DEVICE = "twin:obsbot"


def twin_device(device_path: str = TWIN_DEVICE) -> _Device:
    with _DEVICES_LOCK:
        return _DEVICES.setdefault(device_path, _Device())


def reset_twins() -> None:
    """Factory-reset every simulated device (firmware at power-up, gimbal home, default plug-ins)."""

    with _DEVICES_LOCK:
        _DEVICES.clear()


def set_plant(plant: GimbalPlant, device_path: str = TWIN_DEVICE) -> None:
    """Plug a gimbal physics model (robot_models' one, when it exists) into one simulated device."""

    if not isinstance(plant, GimbalPlant):
        raise TypeError(f"a plant has step(pose, target, dt) -> pose; got {type(plant).__name__}")
    device = twin_device(device_path)
    with device.lock:
        device.plant = plant


def set_scene(scene: SceneRenderer, device_path: str = TWIN_DEVICE) -> None:
    """Plug a scene (what the lens sees from a pose) into one simulated device."""

    if not isinstance(scene, SceneRenderer):
        raise TypeError(f"a scene has render(pose, width, height) -> pixels; got {type(scene).__name__}")
    device = twin_device(device_path)
    with device.lock:
        device.scene = scene


# ============================================================================================== 2. the kernel seam


class TwinControlPlane(V4l2ControlPlane):
    """:class:`V4l2ControlPlane` against a simulated Tiny 4K instead of ``/dev/video*``.

    ``state`` is the simulated device (:class:`_Device`). Each ioctl is decoded into a command, answered by
    :func:`step`, and encoded back into the struct uvcvideo returns; a :class:`Fault` is raised as the ``OSError``
    the kernel raises. ``pan_sign`` / ``tilt_sign`` are accepted for the earlier signature; the device carries its
    own.
    """

    _NEXT_FD = -1000  # a fake descriptor: never a real one, never None (``_require_fd``)

    def __init__(self, device_path: str, state: Any, *, pan_sign: int = -1, tilt_sign: int = 1):
        super().__init__(device_path)
        self.state = state
        self.pan_sign, self.tilt_sign = pan_sign, tilt_sign
        self._lock: threading.Lock = state.lock

    def open(self) -> None:
        if self._file_descriptor is None:
            self._file_descriptor = self._NEXT_FD

    def close(self) -> None:
        self._file_descriptor = None

    def _ioctl(self, request: int, payload: bytes) -> bytes:
        self._require_fd()
        command = _decode(request, payload)
        with self._lock:
            reply = self.state.apply(command)
        if isinstance(reply, Fault):
            raise OSError(reply.errno, reply.message)
        return _encode(reply, payload)


def _decode(request: int, payload: bytes) -> Command:
    if request == VIDIOC_QUERYCTRL:
        return QueryControl(struct.unpack(_QUERYCTRL_LAYOUT, payload)[0])
    if request == VIDIOC_QUERYMENU:
        control_id, index, _, _ = struct.unpack(_QUERYMENU_LAYOUT, payload)
        return QueryMenu(control_id, index)
    if request == VIDIOC_G_CTRL:
        return GetControl(struct.unpack(_CONTROL_LAYOUT, payload)[0])
    if request == VIDIOC_S_CTRL:
        control_id, value = struct.unpack(_CONTROL_LAYOUT, payload)
        return SetControl(control_id, value)
    raise OSError(errno.ENOTTY, "Inappropriate ioctl for device")


def _encode(reply: Reply, payload: bytes) -> bytes:
    if isinstance(reply, ControlInfo):
        return struct.pack(_QUERYCTRL_LAYOUT, reply.control_id, reply.control_type, reply.driver_name.encode("ascii"),
                           reply.minimum, reply.maximum, reply.step, reply.default, reply.flags)
    if isinstance(reply, MenuEntry):
        return struct.pack(_QUERYMENU_LAYOUT, reply.control_id, reply.index, reply.label.encode("ascii"), 0)
    if isinstance(reply, ControlValue):
        # WHY the stored value for S_CTRL too: uvcvideo copies the value it stored back into the struct.
        return struct.pack(_CONTROL_LAYOUT, reply.control_id, reply.value)
    raise TypeError(f"not a reply: {reply!r}")


# ================================================================================================== 3. the camera

LIMITS = PtzLimits(pan_min_deg=-130.0, pan_max_deg=130.0, pan_step_deg=1.0,
                   tilt_min_deg=-90.0, tilt_max_deg=90.0, tilt_step_deg=2.0,
                   zoom_min=0, zoom_max=100)
#: The default plant's rates (plant.SlewingGimbal), kept under their earlier names.
SLEW_DEG_PER_S = SlewingGimbal.pan_tilt_deg_per_s
ZOOM_PER_S = SlewingGimbal.zoom_per_s


class FirmwareTwin:
    """The OBSBOT with no OBSBOT: :class:`ObsbotPtzCamera`'s constructor, methods and errors over the firmware
    twin. (``ObsbotPtzCameraTwin`` is this class's earlier name and still imports.)

    Differences, all deliberate: ``mount="auto"`` is the identity mount (the twin never reads this machine's
    mounts.json); ``warmup_frames`` is accepted and not spent (the synthetic stream has no stale buffers);
    ``initial_pose`` (twin only) places the gimbal at first open.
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
    def __enter__(self) -> FirmwareTwin:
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
            pose = GimbalPose(self._initial_pose.pan_deg, self._initial_pose.tilt_deg, float(self._initial_pose.zoom))
            with device.lock:
                device.pose = pose
                device.target = [pose.pan_deg, pose.tilt_deg, pose.zoom]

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
    # WHY borrowed by descriptor (decision 0002): one implementation, two devices, so sign conventions, clamping,
    # the mount, image controls and config cannot drift between the backends.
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

    # ---- capture: the plant's pose through the plugged-in scene -------------------------------
    def read(self, *, with_pose: bool = False) -> CameraFrame:
        if not self._streaming:
            raise RuntimeError("camera is not open; call open() or use it as a context manager")
        now = time.monotonic()
        if now < self._next_frame:  # deliver at the stream's rate, as a UVC read blocks
            time.sleep(self._next_frame - now)
        self._next_frame = max(now, self._next_frame) + 1.0 / self.rate_hz
        device = self._device()
        with device.lock:
            device.advance(time.monotonic())
            pose, scene = device.pose, device.scene
        width, height = self.frame_size
        pixels = scene.render(pose, width, height)
        return CameraFrame(pixels=pixels, width=width, height=height, sample_time_s=time.monotonic(),
                           pixel_format="MJPG", ptz=self.ptz if with_pose else None)

    def observe(self, *, with_pose: bool = False) -> CameraObservation:
        if not self._streaming:
            return CameraObservation(status="error", reason="camera is not open",
                                     device_path=self.device_path)
        return CameraObservation(status="ok", frame=self.read(with_pose=with_pose),
                                 device_path=self.device_path)


#: The earlier name (driver_obsbot 0.1, bam_ws obsbot_ptz_camera); the same class.
ObsbotPtzCameraTwin = FirmwareTwin


def initial_values() -> dict[str, int]:
    """The twin's power-up firmware values for every non-PTZ control (the earlier helper's meaning)."""

    from .controls import PTZ_CONTROLS

    return {name: value for name, value in power_up().values.items() if name not in PTZ_CONTROLS}


__all__ = [
    "LIMITS", "TWIN_DEVICE", "Command", "ControlInfo", "ControlValue", "Fault", "FirmwareState", "FirmwareTwin",
    "GetControl", "MenuEntry", "ObsbotPtzCameraTwin", "QueryControl", "QueryMenu", "Reply", "SetControl",
    "TwinControlPlane", "commanded_pose", "initial_values", "power_up", "reset_twins", "set_plant", "set_scene",
    "step", "twin_device", "with_commanded_pose",
]
