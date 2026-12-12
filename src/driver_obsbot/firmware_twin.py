"""The OBSBOT's firmware twin: what runs ON the camera, as a pure step function, under the real driver's API.

Zach (2026-12-10): "agreed its a firmware twin thats the precise name for this", and "a twin copies software, a model
approximates physics" (robot_models PEP 0008). The twin copies what the device itself does with a request: the
uvcvideo control layer and the camera's firmware (the control table, clamp and step, menu holes, controls inactive
under an automatic master, values that persist across opens; the gimbal's slewing position loop; the digital zoom
crop; the auto-exposure). What is physics comes from robot_models, plugged in:

- ``model=``: the optics, a robot_models ``PinholeCameraModel`` (default: the family's measured lens,
  :func:`driver_obsbot.optics.pinhole_model`). The firmware's digital zoom scales it (:func:`optics.zoomed`).
- ``scene=``: what is in front of the lens, a robot_models ``Scene`` (default ``IdealScene``, a test card fixed in
  the world; ``robot_models.mujoco_world.MujocoScene`` sees a modelled one; either way the gimbal's pose aims it).
- the gimbal's pan and tilt axes: two ordinary joint models, plugged by axis (:func:`set_gimbal_joints`, default
  ``RigidJointModel``), pushed with the torque the firmware's position loop computes (:func:`position_loop_torque`);
  :func:`lens_pose` is the kinematics from their two angles to the lens's optical frame. WHY no gimbal type of its own
  (robot_models PEP 0013 step 2, 2026-12-10): a PTZ camera is two joints and a kinematics function, nothing more.

The twin reaches that physics only through robot_models' INNER contracts (robot_models PEP 0011; this package's PEP
0003, amended 2026-12-10). Zach, 2026-12-10: "just like there is the contract between the outside world and the model
there is a contract between the driver and the physics model. That allows us to just switch in and out the model and
the driver doesn't care". So:

- each gimbal axis is a ``JOINT_MODEL`` part (``joint_model_part``), or a stepped callable with robot_models'
  ``joint_model`` signature (``model(command, /, *, dt_s) -> JointState``, e.g. ``SteppedRigidJoint``, pushed through
  ``InnerModel``): the loop's torque goes in as effort, one fixed tick of the axis's ``period_s`` at a time, and the
  gimbal's pose is read back as a robot_msgs ``JointState``;
- the optics are a ``CAMERA_MODEL`` part (``camera_model_part``, holding the scene): the firmware commands its two
  ports, the ``CameraConfig`` it picked and the lens ``Pose`` the gimbal holds (:class:`FrameCommand`; no
  ``CameraCommand`` bundle since robot_models 0.9.0), and reads an ``RgbdFrame`` (linear float colour), which it
  quantises into the BGR bytes the camera sends; the digital zoom reaches it as new optics (``configure(CameraInfo)``).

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

One simulated device per ``device_path`` (``twin:<name>``) holds the firmware state, the gimbal's joints and the plugs;
every object opened on the same path shares it, as every process shares one camera's controls.
"""

from __future__ import annotations

import errno
import inspect
import math
import struct
import threading
import time
import warnings
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import Any, NamedTuple, Union

import numpy
from robot_models.interfaces.camera_model import CameraModelBehindContract, camera_model_part
from robot_models.interfaces.joint_model import DEFAULT_PERIOD_S, JointModelBehindContract, joint_model_part
from robot_models.interfaces.signatures import CLOCK, InnerModel, conforms, joint_model
from robot_models.joint_model import JointModel, RigidJointModel
from robot_models.sensors.camera_model import IdealScene, PinholeCameraModel, Scene
from robot_msgs.control import JointCommand, JointPhysics
from robot_msgs.geometry import Pose
from robot_msgs.sensor import CameraConfig, JointState, RgbdFrame

from .camera import DEFAULT_WARMUP_FRAMES, NEUTRAL_IMAGE_CONTROLS, ObsbotPtzCamera, check_control_names
from .controls import BY_ID, MENU, TINY_4K, ControlSpec, kernel_write_value
from .discovery import TINY_4K_DESCRIPTOR, UsbDescriptor, identity_of
from .families import OBSBOT, CameraFamily
from .mount import IDENTITY, CameraMount
from .optics import at_size, pinhole_model, zoomed
from .types import CameraFrame, CameraObservation, EncodedFrame, ImageControls, PixelFormat, PtzLimits, PtzState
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


@dataclass(frozen=True)
class GimbalPose:
    """Where the gimbal points: degrees, positive pan aims RIGHT, positive tilt aims UP (the driver's convention,
    after the device sign); ``zoom`` in the device's 0..100 units, continuous while it moves."""

    pan_deg: float
    tilt_deg: float
    zoom: float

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
    gimbal's loop is :func:`slew_toward` + :func:`position_loop_torque`). The rules are uvcvideo's (Linux 6.8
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


# ------------------------------------------------------------------------- the gimbal's firmware loop, pure

@dataclass(frozen=True)
class SlewRates:
    """How fast the firmware moves its setpoint toward the commanded pose: pan/tilt in degrees per second, the digital
    zoom in zoom units per second. WHY these numbers: the twin's long-standing defaults (DATASHEET.md has no measured
    slew rate); a measured rate replaces them here, nowhere else."""

    pan_tilt_deg_per_s: float = 120.0
    zoom_per_s: float = 200.0


def _toward(value: float, goal: float, rate: float, dt: float) -> float:
    reach = rate * dt
    return goal if abs(goal - value) <= reach else value + reach * (1 if goal > value else -1)


def slew_toward(setpoint: GimbalPose, target: GimbalPose, dt: float, rates: SlewRates = SlewRates()) -> GimbalPose:
    """The firmware's setpoint ``dt`` seconds later: each axis moves toward ``target`` at its rate, independently.
    Pure. The zoom is a crop the firmware makes, so its setpoint IS the zoom (no physics under it)."""

    dt = max(0.0, dt)
    return GimbalPose(pan_deg=_toward(setpoint.pan_deg, target.pan_deg, rates.pan_tilt_deg_per_s, dt),
                      tilt_deg=_toward(setpoint.tilt_deg, target.tilt_deg, rates.pan_tilt_deg_per_s, dt),
                      zoom=_toward(setpoint.zoom, target.zoom, rates.zoom_per_s, dt))


#: The inertia the firmware's position loop is tuned for (kg m^2, at the axis). WHY robot_models' RigidJointModel
#: default: the Tiny 4K's motors and loop are not measured; with the default joint the loop lands the axis on the
#: setpoint every tick (the twin's earlier constant-rate slew, unchanged), and a heavier or frictional joint model
#: shows the lag it would cause.
LOOP_INERTIA_KG_M2 = 0.01


def position_loop_torque(position_rad: float, velocity_rad_s: float, setpoint_rad: float, dt_s: float,
                         inertia_kg_m2: float = LOOP_INERTIA_KG_M2) -> float:
    """The torque the firmware's position loop applies for one tick of ``dt_s``: a deadbeat law for a rigid axis of
    ``inertia_kg_m2`` (semi-implicit, as robot_models' rigid joint integrates), so that axis reaches ``setpoint_rad``
    at the end of the tick and arrives with the velocity that got it there. Pure; 0 for a tick of no time."""

    if dt_s <= 0.0:
        return 0.0
    wanted_velocity = (setpoint_rad - position_rad) / dt_s
    return inertia_kg_m2 * (wanted_velocity - velocity_rad_s) / dt_s


# ------------------------------------------------------------------- the firmware's auto exposure and sensor read-out

AUTO_EXPOSURE_MANUAL = 1  # the Tiny 4K's menu: 1 Manual Mode, 3 Aperture Priority Mode (controls.TINY_4K)
EXPOSURE_UNIT_S = 100e-6  # V4L2 exposure_time_absolute counts


def sensor_settings(state: FirmwareState, camera_model: PinholeCameraModel) -> CameraConfig:
    """The exposure the sensor integrates with under ``state``. Manual exposure: ``exposure_time_absolute`` (100 us
    counts). Aperture priority (the default): the auto-exposure stand-in settles where a radiance of 1 reads full scale
    (1 / the model's ``exposure_response``). WHY a stand-in: the Tiny 4K's AE loop is not measured. ``gain`` is 0 dB:
    the device's 1..48 gain has no measured dB scale (msgs.py leaves CameraConfig.gain None for the same reason).
    Pure."""

    if state.values["auto_exposure"] == AUTO_EXPOSURE_MANUAL:
        exposure_s = state.values["exposure_time_absolute"] * EXPOSURE_UNIT_S
    else:
        exposure_s = 1.0 / camera_model.exposure_response
    return CameraConfig(exposure_time=exposure_s, gain=0.0)


def lens_pose(home: Pose | None, pan_rad: float, tilt_rad: float) -> Pose | None:
    """The gimbal's kinematics: the lens's optical frame (x right, y down, z forward) with the pan joint at ``pan_rad``
    and the tilt joint at ``tilt_rad`` (the driver's sign), from ``home`` (the optical frame at pan = tilt = 0, in the
    scene's world): pan about the optical y axis (positive aims right), then tilt about the turned x axis (positive
    aims up). ``None`` stays ``None``: a scene with no world of its own to aim in. Pure.

    WHY a function and not a gimbal type (robot_models PEP 0013 step 2): a PTZ camera is two ordinary joint models
    plus this, the joints' angles in and the lens Pose out."""

    if home is None:
        return None
    pan, tilt = pan_rad, tilt_rad
    pan_rotation = numpy.array([[math.cos(pan), 0.0, math.sin(pan)], [0.0, 1.0, 0.0],
                                [-math.sin(pan), 0.0, math.cos(pan)]])
    tilt_rotation = numpy.array([[1.0, 0.0, 0.0], [0.0, math.cos(tilt), -math.sin(tilt)],
                                 [0.0, math.sin(tilt), math.cos(tilt)]])
    turn = numpy.eye(4)
    turn[:3, :3] = pan_rotation @ tilt_rotation
    return Pose.from_matrix(home.to_matrix() @ turn)


def gimbal_camera_pose(home: Pose | None, pose: GimbalPose) -> Pose | None:
    """:func:`lens_pose` with the joints' angles read from ``pose`` (degrees); the zoom does not move the lens."""

    return lens_pose(home, math.radians(pose.pan_deg), math.radians(pose.tilt_deg))


def scene_home(scene: Scene) -> Pose | None:
    """Where the gimbal's home optical frame is in ``scene``'s world: a scene that has a camera of its own
    (``MujocoScene.camera_pose()``: the MJCF camera is the OBSBOT's base, at pan = tilt = 0;
    ``IdealScene.camera_pose()``: the identity, the card straight ahead), else ``None``."""

    home = getattr(scene, "camera_pose", None)
    return home() if callable(home) else None


#: The camera model part's name (its optical frame is ``obsbot_optical``).
CAMERA_PART_NAME = "obsbot"


def optics_part(optics: PinholeCameraModel, scene: Scene) -> CameraModelBehindContract:
    """The optics behind robot_models' ``CAMERA_MODEL``, as the twin builds them: ``optics`` looking at ``scene``."""

    return camera_model_part(optics, scene, name=CAMERA_PART_NAME)


class FrameCommand(NamedTuple):
    """What the firmware tells the optics for one frame: robot_models' ``camera_model`` ports, in order, so
    ``part.command(*frame_command)`` sends them. WHY two ports and no robot_msgs ``CameraCommand`` (deprecated in
    robot_msgs 0.34 / robot_models 0.9.0, PEP 0013): Zach, 2026-12-10, the camera model's command is ``CameraConfig``
    and the pose is its own port."""

    settings: CameraConfig
    pose: Pose | None  # None: the scene's own camera


def frame_command(state: FirmwareState, optics: PinholeCameraModel, scene: Scene, pose: GimbalPose) -> FrameCommand:
    """What the firmware tells the camera model for its next frame: the exposure it integrates with
    (:func:`sensor_settings`) and where the gimbal holds the optical frame (:func:`lens_pose`; ``None``: the scene's
    own camera). Pure."""

    return FrameCommand(sensor_settings(state, optics), gimbal_camera_pose(scene_home(scene), pose))


_BYTE_SCALE, _HALF = numpy.float32(255.0), numpy.float32(0.5)


def bgr_bytes(frame: RgbdFrame) -> numpy.ndarray:
    """The firmware's read-out of one model frame: its linear RGB colour (32FC3, clipped to [0, 1] by the model)
    flipped to BGR (CameraFrame's order) and quantised to read-only uint8, + 0.5 then truncation rounding half up, in
    the frame's own float32. WHY float32 and not widened to float64: the model hands float32 (CAMERA_MODEL's 32FC3), and
    float32 arithmetic is what reads robot_models' ramp back byte for byte (test_physics_plugs); widening the already
    rounded float32 value moves a few pixels a step and costs a float64 copy."""

    scaled = numpy.multiply(frame.color.data, _BYTE_SCALE)
    scaled += _HALF
    # WHY quantise in RGB, then flip the bytes: the float arithmetic runs on contiguous memory and the flip copies a
    # quarter of the bytes (uint8, not float32); the values are the same either way.
    pixels = numpy.ascontiguousarray(scaled.astype(numpy.uint8)[..., ::-1])
    pixels.setflags(write=False)
    return pixels


def render_pixels(camera_model: PinholeCameraModel, scene: Scene, pose: GimbalPose, state: FirmwareState, *,
                  family: CameraFamily = OBSBOT) -> numpy.ndarray:
    """The frame the camera delivers: ``scene`` through ``camera_model`` behind ``CAMERA_MODEL``, at the firmware's
    digital zoom and its exposure, as read-only BGR uint8 (CameraFrame's order) at the model's size. A fresh part each
    call; a simulated device keeps one (:meth:`_Device.render`)."""

    optics = zoomed(camera_model, pose.zoom, lens=family.lens)
    part = optics_part(optics, scene)
    part.command(*frame_command(state, optics, scene, pose))
    return bgr_bytes(part.read())


_GIMBAL_JOINTS_DEPRECATED = ("GimbalJoints is deprecated (driver_obsbot, robot_models PEP 0013 step 2): a PTZ camera is "
                             "two ordinary joint models; plug them by axis, set_gimbal_joints(pan=..., tilt=...)")


@dataclass
class GimbalJoints:
    """Deprecated: the gimbal's two axes as one bundle. Plug them by axis instead,
    ``set_gimbal_joints(pan=..., tilt=...)``; the twin's device holds ``pan_joint`` / ``tilt_joint``."""

    pan: Any = field(default_factory=RigidJointModel)
    tilt: Any = field(default_factory=RigidJointModel)

    def __post_init__(self) -> None:
        warnings.warn(_GIMBAL_JOINTS_DEPRECATED, DeprecationWarning, stacklevel=3)


class SteppedJointAxis:
    """One gimbal axis that is a stepped callable with robot_models' ``joint_model`` signature (``model(command, /, *,
    dt_s) -> JointState``, e.g. ``SteppedRigidJoint``), seen the way the firmware's loop uses an axis: ``position_rad``
    / ``velocity_rad_s`` (the latest ``JointState`` it returned; at rest at 0 before its first tick, or where it was
    placed), ``step(torque_nm, dt_s)`` (one effort ``JointCommand`` pushed through robot_models' ``InnerModel``) and
    ``read() -> JointState``. Ticks every ``period_s`` (robot_models' JOINT_MODEL default, 1 ms)."""

    def __init__(self, model: Callable[..., JointState], name: str, period_s: float = DEFAULT_PERIOD_S):
        self.model, self.name, self.period_s = model, name, period_s
        self.inner = InnerModel.of(model)
        self._latest: JointState | None = None
        self._placed = (0.0, 0.0)

    def _held(self) -> JointModel | None:
        held = getattr(self.model, "model", None)  # SteppedRigidJoint keeps its RigidJointModel here
        return held if isinstance(held, JointModel) else None

    def _motion(self) -> tuple[float, float]:
        if self._latest is not None:
            return float(self._latest.position[0]), float(self._latest.velocity[0])
        held = self._held()
        return (held.position_rad, held.velocity_rad_s) if held is not None else self._placed

    @property
    def position_rad(self) -> float:
        return self._motion()[0]

    @position_rad.setter
    def position_rad(self, value: float) -> None:
        self._place(position_rad=float(value))

    @property
    def velocity_rad_s(self) -> float:
        return self._motion()[1]

    @velocity_rad_s.setter
    def velocity_rad_s(self, value: float) -> None:
        self._place(velocity_rad_s=float(value))

    def _place(self, **motion: float) -> None:
        """Place the axis by hand (as a twin is placed): the model's own joint when it shows one, else refused, since
        a stepped function's state is its own."""

        held = self._held()
        if held is None:
            raise TypeError(f"the {self.name} axis ({type(self.model).__name__}) is a stepped joint model with no joint "
                            f"to place (no .model JointModel); place the gimbal before plugging it, or reset it")
        position, velocity = self._motion()
        held.position_rad = motion.get("position_rad", position)
        held.velocity_rad_s = motion.get("velocity_rad_s", velocity)
        self._latest = None

    def step(self, torque_nm: float, dt_s: float) -> None:
        self.inner.push(JointCommand(joint=self.name, mode="effort", feedforward_effort=torque_nm), dt_s=dt_s)
        self._latest = self.inner.read()

    def read(self) -> JointState:
        if self._latest is not None:
            return self._latest
        position, velocity = self._motion()
        return JointState(name=(self.name,), position=[position], velocity=[velocity], effort=[0.0])


#: What the twin's loop pushes on as one gimbal axis.
GimbalAxis = JointModelBehindContract | SteppedJointAxis


def _is_stepped_joint_model(model: Any) -> bool:
    """A stepped callable with robot_models' ``joint_model`` signature: a function, or an object whose class does."""

    implementation = model if inspect.isroutine(model) else type(model)
    try:
        return conforms(implementation, joint_model)
    except (KeyError, TypeError, NameError, ValueError):  # no type hints to read: not that signature
        return False


class BoundJointModel:
    """A plain function with robot_models' ``joint_model`` signature (``fn(command, /, *, dt_s, physics) ->
    JointState``) with its setting bound: called the stepped way, ``bound(command, dt_s=...)``, it passes the bound
    ``physics`` on every call. WHY bound here, not refused (robot_models PEP 0013): positional parameters are ports,
    keyword-only ``dt_s`` the clock, the other keyword-only parameters settings, bound at construction; a plain
    function IS the inner contract Zach picked ("basically just a function is fine"), so plugging one is binding its
    settings, the job a class's ``__init__`` does for ``SteppedRigidJoint``. ``.physics`` is where robot_models'
    ``InnerModel.settings()`` reads it back."""

    def __init__(self, function: Callable[..., JointState], *, physics: JointPhysics, name: str = "joint"):
        if not isinstance(physics, JointPhysics):
            raise TypeError(f"the {name} joint's physics setting is a robot_msgs JointPhysics, "
                            f"got {type(physics).__name__}")
        self.function, self.physics, self.name = function, physics, name

    def __call__(self, command: JointCommand, /, *, dt_s: float) -> JointState:
        return self.function(command, dt_s=dt_s, physics=self.physics)

    def __repr__(self) -> str:
        return f"BoundJointModel({getattr(self.function, '__name__', self.function)!r}, physics={self.physics!r})"


def _unbound_settings(model: Any) -> tuple[str, ...]:
    """The settings a plain ``joint_model`` function still needs on every call: its keyword-only parameters other than
    the clock with no default. A class instance (``SteppedRigidJoint``) took them in ``__init__``: none."""

    if not inspect.isroutine(model):
        return ()
    return tuple(f"{parameter.name}: {getattr(parameter.annotation, '__name__', parameter.annotation)}"
                 for parameter in inspect.signature(model).parameters.values()
                 if parameter.kind is parameter.KEYWORD_ONLY and parameter.name != CLOCK
                 and parameter.default is parameter.empty)


def bind_joint_model(model: Any, axis: str, physics: JointPhysics | None) -> Any:
    """``model`` as the ``axis`` joint with ``physics`` bound: a plain ``joint_model`` function becomes a
    :class:`BoundJointModel`; no physics leaves the model as it is. A model that already holds its own physics (a
    ``SteppedRigidJoint``, a ``JointModel``, a part) is refused a second one: which would win is a guess."""

    if physics is None:
        return model
    if model is None:
        raise TypeError(f"{axis}_physics is the setting of the {axis} axis's joint_model function; plug the function "
                        f"too, set_gimbal_joints({axis}=..., {axis}_physics=...)")
    if inspect.isroutine(model) and _is_stepped_joint_model(model):
        return BoundJointModel(model, physics=physics, name=axis)
    raise TypeError(f"the {axis} axis ({type(model).__name__}) already holds its own physics (built with it); "
                    f"{axis}_physics binds the setting of a plain joint_model function only")


def check_joint_model(model: Any, axis: str) -> None:
    """Refuse what the firmware's loop cannot push on as the ``axis`` joint: a robot_models ``JointModel`` (a
    ``JOINT_MODEL`` part is one too) and a stepped ``joint_model`` callable pass."""

    if isinstance(model, (JointModel, SteppedJointAxis)):
        return
    if callable(getattr(model, "write", None)) and callable(getattr(model, "read", None)):
        # WHY refused: the gimbal's position loop is the firmware's, closed once per tick on the joint's state; a joint
        # on its own clock (FreeRunning) would hold one torque for ticks the loop never saw. Plug its stepped model.
        raise TypeError(f"the {axis} axis is free-running ({type(model).__name__}: write / read on its own clock); the "
                        f"firmware's position loop ticks its joints, so plug the stepped joint model it runs")
    if callable(model) and _is_stepped_joint_model(model):
        missing = _unbound_settings(model)
        if missing:
            # WHY refused here and not on the first tick: conforms() says yes to the bare function, but the loop
            # passes only the command and dt_s, so the setting would be missing on every call (PEP 0013: settings
            # are bound at construction). Binding it is one argument away.
            raise TypeError(f"the {axis} axis is a plain joint_model function ({getattr(model, '__name__', model)}) "
                            f"with its setting {', '.join(missing)} unbound, and the firmware's loop passes only the "
                            f"command and dt_s; bind it when plugging: set_gimbal_joints({axis}=..., "
                            f"{axis}_physics=JointPhysics(...))")
        return
    raise TypeError(f"the {axis} axis is a joint model: a robot_models JointModel (position_rad, velocity_rad_s, "
                    f"step(torque_nm, dt_s)) or a stepped callable with robot_models' joint_model signature "
                    f"(command: JointCommand, /, *, dt_s: float) -> JointState; got {type(model).__name__}")


def axis_part(joint: Any, name: str) -> GimbalAxis:
    """One gimbal axis as the twin's loop pushes on it, named ``name``: a robot_models ``JointModel`` behind
    ``JOINT_MODEL``, ticking its own period (a MuJoCo joint's world timestep, else robot_models' 1 ms); a part already
    is used as is; a stepped ``joint_model`` callable through :class:`SteppedJointAxis`."""

    if isinstance(joint, (JointModelBehindContract, SteppedJointAxis)):
        return joint
    if isinstance(joint, JointModel):
        return joint_model_part(joint, name=name)
    check_joint_model(joint, name)  # WHY: a joint set on the device directly is refused here, not on its first tick
    return SteppedJointAxis(joint, name)


def _at_rest(axes: tuple[GimbalAxis, ...]) -> tuple[float, ...]:
    return tuple(value for axis in axes for value in (axis.position_rad, axis.velocity_rad_s))


# ======================================================================================= the simulated device (state)


@dataclass
class _Device:
    """One simulated OBSBOT: its firmware (pure state, replaced by ``firmware_step``), the firmware's gimbal setpoint,
    and the physics plugs: the gimbal's two joint models (``pan_joint``, ``tilt_joint``), the optics
    (``camera_model``) and the ``scene``.

    ``pan`` / ``tilt`` / ``zoom`` (where the gimbal is) and ``target`` (the commanded pose, in degrees) keep the
    attribute names the earlier twin had, so callers that place a twin by hand keep working.
    """

    firmware: FirmwareState = field(default_factory=power_up)
    setpoint: GimbalPose = field(default_factory=lambda: GimbalPose(0.0, 0.0, 0.0))
    pan_joint: Any = field(default_factory=RigidJointModel)  # a JointModel, a JOINT_MODEL part or a stepped joint_model
    tilt_joint: Any = field(default_factory=RigidJointModel)
    camera_model: PinholeCameraModel | None = None  # None: the family's measured lens at the stream's size
    scene: Scene = field(default_factory=IdealScene)
    #: What the device answers as its USB descriptor (its identity): seeded, so a check can be shown a wrong unit.
    usb: UsbDescriptor = TINY_4K_DESCRIPTOR
    rates: SlewRates = field(default_factory=SlewRates)
    #: The firmware's step (:func:`step`). A test swaps it to prove the rulers notice a twin that ignores commands.
    firmware_step: Callable[..., tuple[FirmwareState, Reply]] = step
    pan_sign: int = OBSBOT.pan_sign
    tilt_sign: int = OBSBOT.tilt_sign
    last: float = field(default_factory=time.monotonic)
    streamer: int | None = None  # id() of the object holding the stream
    lock: threading.Lock = field(default_factory=threading.Lock)
    #: The inner seams, built from the plugs when first needed (:meth:`gimbal_axes`, :meth:`render`).
    axes: tuple[GimbalAxis, GimbalAxis] | None = field(default=None, repr=False)
    camera_part: CameraModelBehindContract | None = field(default=None, repr=False)
    camera_part_optics: PinholeCameraModel | None = field(default=None, repr=False)
    last_camera_command: FrameCommand | None = field(default=None, repr=False)

    # ---- deprecated: the two joints as one bundle
    @property
    def joints(self) -> GimbalJoints:
        """Deprecated: ``pan_joint`` / ``tilt_joint``."""
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", DeprecationWarning)
            bundle = GimbalJoints(pan=self.pan_joint, tilt=self.tilt_joint)
        warnings.warn(_GIMBAL_JOINTS_DEPRECATED, DeprecationWarning, stacklevel=2)
        return bundle

    @joints.setter
    def joints(self, joints: GimbalJoints) -> None:
        warnings.warn(_GIMBAL_JOINTS_DEPRECATED, DeprecationWarning, stacklevel=2)
        self.pan_joint, self.tilt_joint = joints.pan, joints.tilt

    # ---- the inner seams
    def gimbal_axes(self) -> tuple[GimbalAxis, GimbalAxis]:
        """The pan and tilt axes as the loop pushes on them (:func:`axis_part`), rebuilt when a joint is re-plugged.
        Both must tick on one clock: the firmware runs one loop for both."""

        pan, tilt = self.pan_joint, self.tilt_joint
        axes = self.axes
        if axes is None or not all(joint is part or joint is part.model for joint, part in zip((pan, tilt), axes)):
            axes = (axis_part(pan, "pan"), axis_part(tilt, "tilt"))
            if not math.isclose(axes[0].period_s, axes[1].period_s, rel_tol=1e-12):
                raise ValueError(f"the gimbal's firmware runs one loop for both axes; pan ticks every period_s "
                                 f"{axes[0].period_s} s, tilt every {axes[1].period_s} s")
            self.axes = axes
        return axes

    def gimbal_state(self) -> tuple[JointState, JointState]:
        """Each axis as ``JOINT_MODEL`` reads it back (robot_msgs ``JointState``: position, velocity, applied torque)."""

        pan, tilt = self.gimbal_axes()
        return pan.read(), tilt.read()

    def render(self, optics: PinholeCameraModel, pose: GimbalPose, *, family: CameraFamily = OBSBOT) -> RgbdFrame:
        """One frame through ``CAMERA_MODEL`` (call with ``lock`` held): ``optics`` (the lens at this stream's size, the
        widest zoom) at the firmware's digital zoom, configured into the part only when they change, then the
        firmware's exposure and the gimbal's pose commanded, and the model's frame read."""

        zoomed_optics = zoomed(optics, pose.zoom, lens=family.lens)
        part = self.camera_part
        if part is None or part.scene is not self.scene:
            part = self.camera_part = optics_part(zoomed_optics, self.scene)
        elif zoomed_optics != self.camera_part_optics:
            part.configure(zoomed_optics.camera_info(frame_id=f"{CAMERA_PART_NAME}_optical"))
        self.camera_part_optics = zoomed_optics
        command = frame_command(self.firmware, zoomed_optics, self.scene, pose)
        part.command(*command)
        self.last_camera_command = command
        return part.read()

    # ---- where the gimbal is: its joints (physics, read through JOINT_MODEL) and the firmware's zoom crop
    @property
    def pose(self) -> GimbalPose:
        pan_state, tilt_state = self.gimbal_state()
        return GimbalPose(math.degrees(pan_state.position[0]), math.degrees(tilt_state.position[0]), self.setpoint.zoom)

    @pose.setter
    def pose(self, pose: GimbalPose) -> None:
        """Place the gimbal at rest at ``pose`` (joints and the firmware's setpoint), as a twin is placed by hand."""
        for axis, degrees in zip(self.gimbal_axes(), (pose.pan_deg, pose.tilt_deg)):
            axis.position_rad, axis.velocity_rad_s = math.radians(float(degrees)), 0.0
        self.setpoint = GimbalPose(float(pose.pan_deg), float(pose.tilt_deg), float(pose.zoom))

    # ---- by axis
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
        """Run the gimbal's firmware loop from its last update to ``now`` (call with ``lock`` held), one tick of the
        axes' ``period_s`` at a time: the setpoint slews toward the commanded pose, and each axis is pushed with the
        loop's torque as one ``JOINT_MODEL`` effort tick. Time short of a whole tick waits for the next call.

        WHY whole ticks (robot_models PEP 0011): one command advances a model one period, its own clock; the twin no
        longer hands the model whatever gap passed between two frames. WHY ``axis.step`` and not ``command`` +
        ``read`` per tick: the part's fast path is the same tick (same model, clock and effort read back) without
        building two messages a tick (~8.5 us each, robot_models' bench); the pose is read back as a JointState once a
        frame (:attr:`pose`). WHY the early stop: once a tick leaves the setpoint and both axes exactly as they were,
        every later tick does too (a deterministic joint at a fixed point), so an idle twin does not replay hours of
        ticks on its next frame; not on a MuJoCo joint, whose ticks also step the shared world around it."""

        pan, tilt = axes = self.gimbal_axes()
        period = pan.period_s
        ticks = int(max(0.0, now - self.last) / period)
        if ticks <= 0:
            return
        self.last += ticks * period
        target = commanded_pose(self.firmware, pan_sign=self.pan_sign, tilt_sign=self.tilt_sign)
        may_stop_early = all(getattr(axis.model, "world", None) is None for axis in axes)
        for _ in range(ticks):
            before = (self.setpoint, _at_rest(axes))
            self.setpoint = setpoint = slew_toward(self.setpoint, target, period, self.rates)
            pan.step(position_loop_torque(pan.position_rad, pan.velocity_rad_s, math.radians(setpoint.pan_deg),
                                          period), period)
            tilt.step(position_loop_torque(tilt.position_rad, tilt.velocity_rad_s, math.radians(setpoint.tilt_deg),
                                           period), period)
            if may_stop_early and before == (setpoint, _at_rest(axes)):
                break

    def apply(self, command: Command) -> Reply:
        """One control request through the pure core (call with ``lock`` held). A PTZ write first runs the gimbal's
        loop so far, so the new move starts from where the gimbal really is."""

        if isinstance(command, SetControl):
            self.advance_now()
        self.firmware, reply = self.firmware_step(self.firmware, command)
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


def reset_twin(device_path: str) -> None:
    """Factory-reset one simulated device (the next open finds it at power-up, gimbal home, default plug-ins)."""

    with _DEVICES_LOCK:
        _DEVICES.pop(device_path, None)


def set_model(model: PinholeCameraModel, device_path: str = TWIN_DEVICE) -> None:
    """Plug the optics (a robot_models ``PinholeCameraModel``, the lens at the widest zoom) into one simulated device.
    Any size: it is resampled to each stream mode (:func:`optics.at_size`)."""

    if not isinstance(model, PinholeCameraModel):
        raise TypeError(f"the model is a robot_models PinholeCameraModel; got {type(model).__name__}")
    device = twin_device(device_path)
    with device.lock:
        device.camera_model = model


def set_scene(scene: Scene, device_path: str = TWIN_DEVICE) -> None:
    """Plug a scene (robot_models ``Scene``: what is in front of the lens) into one simulated device."""

    if not isinstance(scene, Scene):
        raise TypeError(f"a scene has look(camera, camera_pose) -> SceneView (robot_models Scene); "
                        f"got {type(scene).__name__}")
    device = twin_device(device_path)
    with device.lock:
        device.scene = scene


def set_gimbal_joints(joints: GimbalJoints | None = None, device_path: str = TWIN_DEVICE, *, pan: Any = None,
                      tilt: Any = None, pan_physics: JointPhysics | None = None,
                      tilt_physics: JointPhysics | None = None) -> None:
    """Plug the gimbal's joint models into one simulated device, by axis: ``pan`` and ``tilt`` are each a robot_models
    ``JointModel`` (a ``JOINT_MODEL`` part is one too) or a stepped callable with robot_models' ``joint_model``
    signature (:func:`check_joint_model`). A plain ``joint_model`` function gets its setting here: ``pan_physics`` /
    ``tilt_physics`` (a robot_msgs ``JointPhysics``), passed on every tick (:class:`BoundJointModel`). An axis left out
    keeps what is plugged. ``joints`` (a :class:`GimbalJoints`) is the deprecated way, both axes at once."""

    if joints is not None:
        warnings.warn(_GIMBAL_JOINTS_DEPRECATED, DeprecationWarning, stacklevel=2)
        pan, tilt = getattr(joints, "pan", None), getattr(joints, "tilt", None)
        check_joint_model(pan, "pan")
        check_joint_model(tilt, "tilt")
    pan, tilt = bind_joint_model(pan, "pan", pan_physics), bind_joint_model(tilt, "tilt", tilt_physics)
    for axis, model in (("pan", pan), ("tilt", tilt)):
        if model is not None:
            check_joint_model(model, axis)
    device = twin_device(device_path)
    with device.lock:
        if pan is not None:
            device.pan_joint = pan
        if tilt is not None:
            device.tilt_joint = tilt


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
#: The firmware's default slew rates (:class:`SlewRates`), kept under their earlier names.
SLEW_DEG_PER_S = SlewRates.pan_tilt_deg_per_s
ZOOM_PER_S = SlewRates.zoom_per_s


class FirmwareTwin:
    """The OBSBOT with no OBSBOT: :class:`ObsbotPtzCamera`'s constructor, methods and errors over the firmware
    twin. (``ObsbotPtzCameraTwin`` is this class's earlier name and still imports.)

    Differences, all deliberate: ``mount="auto"`` is the identity mount (the twin never reads this machine's
    mounts.json); ``warmup_frames`` is accepted and not spent (the synthetic stream has no stale buffers);
    ``initial_pose`` (twin only) places the gimbal at first open; ``model`` / ``scene`` (twin only, robot_models'
    PinholeCameraModel and Scene) are plugged into the simulated device at open (None keeps what it has).
    ``usb`` (twin only, a :class:`~driver_obsbot.discovery.UsbDescriptor`) is the identity the device answers
    (``identity()``); None keeps what it has (the rack's Tiny 4K by default).

    WHY ``camera_model`` and not ``model`` for the plugged optics: ``model`` is the real driver's property, the camera
    family (:mod:`driver_obsbot.families`), and the twin borrows it unchanged.
    """

    def __init__(self, device_path: str | None = None, *, width: int = 1920, height: int = 1080,
                 pixel_format: PixelFormat = "MJPG", rate_hz: float = 30.0,
                 image_controls: ImageControls | None = NEUTRAL_IMAGE_CONTROLS,
                 warmup_frames: int = DEFAULT_WARMUP_FRAMES, mount: CameraMount | None | str = "auto",
                 controls: Mapping[str, int] | None = None,
                 initial_pose: PtzState | None = None,
                 model: PinholeCameraModel | None = None, scene: Scene | None = None,
                 usb: UsbDescriptor | None = None):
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
        self._model: CameraFamily = OBSBOT
        self._controls: TwinControlPlane | None = None
        self._streaming = False
        self._next_frame = 0.0
        self._initial_pose = initial_pose
        if model is not None and not isinstance(model, PinholeCameraModel):
            raise TypeError(f"model is a robot_models PinholeCameraModel; got {type(model).__name__}")
        if scene is not None and not isinstance(scene, Scene):
            raise TypeError(f"scene is a robot_models Scene; got {type(scene).__name__}")
        self._plugged_model, self._plugged_scene = model, scene
        if usb is not None and not isinstance(usb, UsbDescriptor):
            raise TypeError(f"usb is a driver_obsbot UsbDescriptor; got {type(usb).__name__}")
        self._plugged_usb = usb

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
        device = self._device()
        with device.lock:
            if self._plugged_model is not None:
                device.camera_model = self._plugged_model
            if self._plugged_scene is not None:
                device.scene = self._plugged_scene
            if self._plugged_usb is not None:
                device.usb = self._plugged_usb
        if self._initial_pose is not None:
            pose = GimbalPose(self._initial_pose.pan_deg, self._initial_pose.tilt_deg, float(self._initial_pose.zoom))
            with device.lock:
                device.pose = pose
                device.target = [pose.pan_deg, pose.tilt_deg, pose.zoom]

    def identity(self) -> dict[str, Any]:
        """The simulated device's USB descriptor (``usb``, seeded: the rack's Tiny 4K unless a plug says otherwise), in
        the real ``identity()``'s keys."""

        if self.device_path is None:
            raise RuntimeError("identity() needs an open camera (open() resolves which device it is)")
        device = self._device()
        with device.lock:
            usb = device.usb
        return identity_of(usb, route=f"firmware twin {self.device_path}: its seeded USB descriptor")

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

    # ---- the optics: the plugged model at this stream's size ----------------------------------
    @property
    def camera_model(self) -> PinholeCameraModel:
        """The optics at the widest zoom, at this object's stream size (``width`` x ``height``, the device frame,
        before the mount's turn): the plugged robot_models ``PinholeCameraModel``, else the family's measured lens."""

        plugged = self._device().camera_model if self.device_path is not None else self._plugged_model
        if plugged is None:
            return pinhole_model(self.width, self.height, lens=self._model.lens)
        return at_size(plugged, self.width, self.height)

    # ---- capture: the gimbal's pose through the model and the scene ---------------------------
    def read(self, *, with_pose: bool = False) -> CameraFrame:
        if not self._streaming:
            raise RuntimeError("camera is not open; call open() or use it as a context manager")
        now = time.monotonic()
        if now < self._next_frame:  # deliver at the stream's rate, as a UVC read blocks
            time.sleep(self._next_frame - now)
        self._next_frame = max(now, self._next_frame) + 1.0 / self.rate_hz
        device = self._device()
        camera_model = self.camera_model
        with device.lock:
            device.advance(time.monotonic())
            frame = device.render(camera_model, device.pose, family=self._model)
        pixels = bgr_bytes(frame)
        rotation = self._mount.picture_rotation_deg
        if rotation:  # as the real driver turns the picture for its mount (numpy here: the twin needs no OpenCV)
            pixels = numpy.ascontiguousarray(numpy.rot90(pixels, k=-(rotation // 90)))
            pixels.setflags(write=False)
        height, width = pixels.shape[:2]
        return CameraFrame(pixels=pixels, width=width, height=height, sample_time_s=time.monotonic(),
                           pixel_format="MJPG", ptz=self.ptz if with_pose else None)

    def read_encoded(self) -> EncodedFrame:
        """One frame as the real camera's MJPG stream gives it: a whole JPEG (the twin encodes its rendered frame, with
        OpenCV; the real camera sends its own)."""

        frame = self.read()
        try:
            import cv2
        except ImportError as missing:
            raise RuntimeError("the twin's encoded frames need OpenCV (driver_obsbot[hardware])") from missing
        ok, encoded = cv2.imencode(".jpg", numpy.asarray(frame.pixels))
        if not ok:
            raise RuntimeError("the twin's frame did not encode as a JPEG")
        data = encoded.reshape(-1)
        data.setflags(write=False)
        return EncodedFrame(data=data, sample_time_s=frame.sample_time_s, format="jpeg")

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
    "CAMERA_PART_NAME", "LIMITS", "LOOP_INERTIA_KG_M2", "TWIN_DEVICE", "BoundJointModel", "Command", "ControlInfo",
    "ControlValue", "Fault",
    "FirmwareState", "FirmwareTwin", "FrameCommand", "GetControl", "GimbalAxis", "GimbalPose", "MenuEntry",
    "ObsbotPtzCameraTwin", "QueryControl", "QueryMenu", "Reply", "SetControl", "SlewRates", "SteppedJointAxis",
    "TwinControlPlane", "axis_part", "bgr_bytes", "bind_joint_model", "check_joint_model", "commanded_pose",
    "frame_command",
    "gimbal_camera_pose", "initial_values", "lens_pose", "optics_part", "position_loop_torque",
    "power_up", "render_pixels", "reset_twin", "reset_twins", "scene_home",
    "sensor_settings", "set_gimbal_joints", "set_model", "set_scene", "slew_toward", "step", "twin_device",
    "with_commanded_pose",
]
