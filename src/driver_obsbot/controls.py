"""The OBSBOT Tiny 4K's V4L2 control table, and the twin's control plane that answers from it.

Zach (2026-12-10): every driver has "the real thing and a simulated version that behaves the same,
including setting config and having it accept/reject/update internally as the device does".

So the twin does not re-implement the driver. :class:`TwinControlPlane` IS
:class:`~driver_obsbot.v4l2.V4l2ControlPlane`, with only its kernel seam (``_ioctl``, ``open``,
``close``) replaced: it answers ``VIDIOC_QUERYCTRL`` / ``G_CTRL`` / ``S_CTRL`` / ``QUERYMENU`` with
the same packed structs the uvcvideo driver returns for this camera. Clamping, the writable check,
menu holes and every error message are the real driver's own code on both backends; only the device
behind the ioctl differs.

What the emulated kernel + device does on ``VIDIOC_S_CTRL`` (Linux 6.8 ``drivers/media/usb/uvc/
uvc_ctrl.c``, ``uvc_ctrl_set`` / ``__uvc_query_v4l2_ctrl`` / ``uvc_ctrl_is_accessible``):

- **integer**: rounds to the nearest ``step`` counted from ``minimum`` (``DIV_ROUND_CLOSEST``, half
  up), then clamps into ``[minimum, maximum]``;
- **boolean**: clamps to 0..1;
- **menu**: outside ``[minimum, maximum]`` is ``ERANGE``; an index inside it that the device does
  not list is ``EINVAL`` (``auto_exposure`` spans 0..3 but lists 1 and 3 only);
- **inactive**: a control whose uvcvideo *master* is not at its manual value is flagged
  ``V4L2_CTRL_FLAG_INACTIVE`` in ``QUERYCTRL`` and a write to it is ``EACCES``
  (white-balance temperature under automatic white balance, exposure time under auto-exposure,
  focus under continuous autofocus).

Before any of that, :meth:`V4l2ControlPlane.set` (shared code) clamps into the reported range and
refuses an inactive control with :class:`~driver_obsbot.v4l2.ControlUnavailableError`, so through
the driver the kernel's ``EACCES`` path is never reached on either backend.

Values persist in the device across opens and objects (the camera's firmware keeps them across
unplug: docs/log/Log.md, Finding 1): the twin's state lives per ``device_path`` in
:mod:`driver_obsbot.twin`, and ``reset_twins()`` is the only way to "factory reset" it.

**Where each row comes from** (``ControlSpec.source``; ``verified`` = every number in the row was read
from the real camera and is on disk). Nothing here was read from a device for this package: no
``/dev/video*`` was opened. Rows marked unverified are flagged in ``UNVERIFIED`` and in the README.
"""

from __future__ import annotations

import errno
import struct
import threading
from dataclasses import dataclass
from typing import Any

from .v4l2 import (
    _CONTROL_LAYOUT,
    _QUERYCTRL_LAYOUT,
    _QUERYMENU_LAYOUT,
    CONTROL_IDS,
    V4L2_CTRL_FLAG_INACTIVE,
    V4L2_CTRL_TYPE_BOOLEAN,
    V4L2_CTRL_TYPE_INTEGER,
    V4L2_CTRL_TYPE_MENU,
    VIDIOC_G_CTRL,
    VIDIOC_QUERYCTRL,
    VIDIOC_QUERYMENU,
    VIDIOC_S_CTRL,
    V4l2ControlPlane,
)

INTEGER, BOOLEAN, MENU = V4L2_CTRL_TYPE_INTEGER, V4L2_CTRL_TYPE_BOOLEAN, V4L2_CTRL_TYPE_MENU

#: Sources, cited by key in each row.
SOURCES = {
    "log": "docs/log/Log.md 2026-07-28 'Ranges read from the device' (v4l2-ctl --list-ctrls on the Tiny 4K, fw 1.2.5.4)",
    "neutral": "types.ImageControls.neutral(): 'the driver defaults' (DATASHEET.md §2; checked by test_hardware's "
               "test_open_applies_image_controls_rather_than_trusting_firmware)",
    "fixture": "bam_ws obsbot tests/test_diagnostics.py TINY_4K_CONTROLS + MENUS (384c8f65f, 2026-11-13): value, "
               "default, min, max, flags, type per control; no step; not recorded as a device dump",
    "viewer": "bam_ws viewer.py:1480 + docs/build_viewer_report.py: 'the Tiny 4K reports anti-flicker = 3 with entries "
              "0..2 only' (seen on hardware, 2026-11-13)",
    "uvc": "Linux uvcvideo control mapping (uvc_ctrl.c): driver names, master/manual pairs, menu labels",
    "assumed": "no capture on disk: step 1 assumed",
}


@dataclass(frozen=True)
class ControlSpec:
    """One V4L2 control as this camera reports it, plus how the twin powers up."""

    name: str
    driver_name: str
    control_type: int
    minimum: int
    maximum: int
    step: int
    default: int
    #: The value the twin's firmware holds at power-up (``reset_twins()``).
    initial: int
    #: Menu entries the device lists; an index absent here is refused (EINVAL).
    menu: tuple[tuple[int, str], ...] = ()
    #: uvcvideo's master control: while it is not ``master_manual``, this one is inactive.
    master: str | None = None
    master_manual: int = 0
    source: tuple[str, ...] = ()
    verified: bool = False
    #: What is unverified about the row, when ``verified`` is False.
    gap: str = ""

    @property
    def control_id(self) -> int:
        return CONTROL_IDS[self.name]

    @property
    def menu_items(self) -> dict[int, str]:
        return dict(self.menu)


#: The Tiny 4K (USB 3564:fef4, firmware 1.2.5.4), every control in :data:`~driver_obsbot.v4l2.CONTROL_IDS`.
#: pan / tilt are arc-seconds in the DEVICE's sign (raw +pan aims LEFT; camera.PAN_SIGN).
TINY_4K: tuple[ControlSpec, ...] = (
    ControlSpec("brightness", "Brightness", INTEGER, 0, 100, 1, 50, 50,
                source=("log",), verified=True),
    ControlSpec("contrast", "Contrast", INTEGER, 0, 100, 1, 50, 50,
                source=("log",), verified=True),
    ControlSpec("saturation", "Saturation", INTEGER, 0, 100, 1, 50, 50,
                source=("log",), verified=True),
    ControlSpec("hue", "Hue", INTEGER, 0, 100, 1, 50, 50,
                source=("fixture", "assumed"), gap="range, default and step not in a device dump"),
    ControlSpec("white_balance_automatic", "White Balance, Automatic", BOOLEAN, 0, 1, 1, 1, 1,
                source=("neutral", "fixture"), gap="default 1 from neutral(); type/range from the fixture"),
    ControlSpec("gain", "Gain", INTEGER, 1, 48, 1, 1, 1,
                source=("log",), verified=True),
    ControlSpec("power_line_frequency", "Power Line Frequency", MENU, 0, 2, 1, 1, 3,
                menu=((0, "Disabled"), (1, "50 Hz"), (2, "60 Hz")),
                source=("fixture", "viewer", "uvc"),
                gap="menu + default from the fixture; current value 3 (off-menu) seen on hardware"),
    ControlSpec("white_balance_temperature_k", "White Balance Temperature", INTEGER, 2800, 6500, 1, 5000, 5000,
                master="white_balance_automatic", master_manual=0,
                source=("fixture", "uvc", "assumed"),
                gap="range/default from the fixture; step unknown (UVC cameras often use 10 or 100)"),
    ControlSpec("sharpness", "Sharpness", INTEGER, 0, 100, 1, 50, 50,
                source=("neutral", "fixture", "assumed"), gap="default from neutral(); range from the fixture"),
    ControlSpec("backlight_compensation", "Backlight Compensation", INTEGER, 0, 18, 1, 9, 9,
                source=("neutral", "fixture", "assumed"), gap="default from neutral(); range from the fixture"),
    ControlSpec("auto_exposure", "Auto Exposure", MENU, 0, 3, 1, 3, 3,
                menu=((1, "Manual Mode"), (3, "Aperture Priority Mode")),
                source=("fixture", "uvc"),
                gap="menu entries from the fixture; test_hardware compares them with v4l2-ctl but records no dump"),
    ControlSpec("exposure_time_absolute", "Exposure Time, Absolute", INTEGER, 1, 2500, 1, 330, 330,
                master="auto_exposure", master_manual=1,
                source=("fixture", "uvc", "assumed"), gap="range/default from the fixture; step unknown"),
    ControlSpec("pan_absolute", "Pan, Absolute", INTEGER, -468000, 468000, 3600, 0, 0,
                source=("log",), verified=True),
    ControlSpec("tilt_absolute", "Tilt, Absolute", INTEGER, -324000, 324000, 7200, 0, 0,
                source=("log",), verified=True),
    ControlSpec("focus_absolute", "Focus, Absolute", INTEGER, 0, 100, 1, 0, 0,
                master="focus_automatic_continuous", master_manual=0,
                source=("fixture", "uvc", "assumed"),
                gap="range from the fixture; the fixture shows it ACTIVE under autofocus, uvcvideo's master rule "
                    "makes it inactive: the twin follows the kernel rule"),
    ControlSpec("focus_automatic_continuous", "Focus, Automatic Continuous", BOOLEAN, 0, 1, 1, 1, 1,
                source=("fixture",), gap="type/default from the fixture"),
    ControlSpec("zoom_absolute", "Zoom, Absolute", INTEGER, 0, 100, 1, 0, 0,
                source=("log",), verified=True),
)

BY_NAME: dict[str, ControlSpec] = {spec.name: spec for spec in TINY_4K}
BY_ID: dict[int, ControlSpec] = {spec.control_id: spec for spec in TINY_4K}
UNVERIFIED: tuple[str, ...] = tuple(spec.name for spec in TINY_4K if not spec.verified)
#: Controls whose value is the gimbal's pose: the twin keeps them as the pose (twin.py), not as numbers.
PTZ_CONTROLS = ("pan_absolute", "tilt_absolute", "zoom_absolute")
#: Masters before the controls they gate: apply_controls writes in this order.
MASTERS = tuple(dict.fromkeys(spec.master for spec in TINY_4K if spec.master))


def kernel_write_value(spec: ControlSpec, value: int) -> int:
    """What uvcvideo stores for ``VIDIOC_S_CTRL value`` on this control, or OSError(EINVAL).

    ``value`` arrives already clamped by :meth:`V4l2ControlPlane.set`; the kernel clamps again
    anyway (a raw ioctl caller would not have), so this is right for both.
    """

    if spec.control_type == MENU:
        if not spec.minimum <= value <= spec.maximum:
            raise OSError(errno.ERANGE, "Numerical result out of range")
        if value not in spec.menu_items:
            raise OSError(errno.EINVAL, "Invalid argument")
        return int(value)
    if spec.control_type == BOOLEAN:
        return min(max(int(value), 0), 1)
    step = spec.step or 1
    offset = max(int(value), spec.minimum) - spec.minimum  # u32 arithmetic in the kernel: never negative
    quantised = spec.minimum + (offset + step // 2) // step * step  # DIV_ROUND_CLOSEST, unsigned
    return min(max(quantised, spec.minimum), spec.maximum)


class TwinControlPlane(V4l2ControlPlane):
    """:class:`V4l2ControlPlane` against a simulated Tiny 4K instead of ``/dev/video*``.

    ``state`` is the twin device (:class:`driver_obsbot.twin._Device`): a lock, the non-PTZ
    control values by name (``values``), and the gimbal (``target`` in degrees, device frame after
    the pan sign). Every object opened on the same device path shares one ``state``, as every
    process shares the camera's controls.
    """

    _NEXT_FD = -1000  # a fake descriptor: never a real one, never None (``_require_fd``)

    def __init__(self, device_path: str, state: Any, *, pan_sign: int = -1, tilt_sign: int = 1):
        super().__init__(device_path)
        self.state = state
        self.pan_sign, self.tilt_sign = pan_sign, tilt_sign
        self._lock: threading.Lock = state.lock

    # ---- the kernel seam --------------------------------------------------------------------------
    def open(self) -> None:
        if self._file_descriptor is None:
            self._file_descriptor = self._NEXT_FD

    def close(self) -> None:
        self._file_descriptor = None

    def _ioctl(self, request: int, payload: bytes) -> bytes:
        self._require_fd()
        with self._lock:
            if request == VIDIOC_QUERYCTRL:
                control_id = struct.unpack(_QUERYCTRL_LAYOUT, payload)[0]
                spec = self._spec(control_id)
                return struct.pack(_QUERYCTRL_LAYOUT, control_id, spec.control_type,
                                   spec.driver_name.encode("ascii"), spec.minimum, spec.maximum,
                                   spec.step, spec.default, self._flags(spec))
            if request == VIDIOC_QUERYMENU:
                control_id, index, _, _ = struct.unpack(_QUERYMENU_LAYOUT, payload)
                spec = self._spec(control_id)
                label = spec.menu_items.get(index)
                if spec.control_type != MENU or label is None:
                    raise OSError(errno.EINVAL, "Invalid argument")
                return struct.pack(_QUERYMENU_LAYOUT, control_id, index, label.encode("ascii"), 0)
            if request == VIDIOC_G_CTRL:
                control_id, _ = struct.unpack(_CONTROL_LAYOUT, payload)
                return struct.pack(_CONTROL_LAYOUT, control_id, self._value(self._spec(control_id)))
            if request == VIDIOC_S_CTRL:
                control_id, value = struct.unpack(_CONTROL_LAYOUT, payload)
                spec = self._spec(control_id)
                if self._flags(spec) & V4L2_CTRL_FLAG_INACTIVE:  # uvc_ctrl_is_accessible
                    raise OSError(errno.EACCES, "Permission denied")
                self._store(spec, kernel_write_value(spec, value))
                return payload
        raise OSError(errno.ENOTTY, "Inappropriate ioctl for device")

    # ---- the device -------------------------------------------------------------------------------
    @staticmethod
    def _spec(control_id: int) -> ControlSpec:
        spec = BY_ID.get(control_id)
        if spec is None:
            raise OSError(errno.EINVAL, "Invalid argument")
        return spec

    def _flags(self, spec: ControlSpec) -> int:
        if spec.master is None:
            return 0
        master = BY_NAME[spec.master]
        return 0 if self._value(master) == spec.master_manual else V4L2_CTRL_FLAG_INACTIVE

    def _value(self, spec: ControlSpec) -> int:
        state = self.state
        if spec.name == "pan_absolute":
            return round(self.pan_sign * state.target[0] * 3600)
        if spec.name == "tilt_absolute":
            return round(self.tilt_sign * state.target[1] * 3600)
        if spec.name == "zoom_absolute":
            return round(state.target[2])
        return state.values.get(spec.name, spec.initial)

    def _store(self, spec: ControlSpec, value: int) -> None:
        state = self.state
        if spec.name in PTZ_CONTROLS:
            state.advance_now()  # integrate the slew so far before the target changes
            if spec.name == "pan_absolute":
                state.target[0] = self.pan_sign * value / 3600
            elif spec.name == "tilt_absolute":
                state.target[1] = self.tilt_sign * value / 3600
            else:
                state.target[2] = float(value)
            return
        state.values[spec.name] = value


def initial_values() -> dict[str, int]:
    """The twin's power-up firmware values for every non-PTZ control."""

    return {spec.name: spec.initial for spec in TINY_4K if spec.name not in PTZ_CONTROLS}
