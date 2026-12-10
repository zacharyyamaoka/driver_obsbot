"""Zero-dependency V4L2 control plane: ``ioctl`` over ``/dev/video*``.

This module deliberately imports nothing outside the standard library.  The
control plane is what a robot needs in its hot loop (point the camera, fix the
exposure), and it should not drag in OpenCV, GStreamer, or a C++ SDK to do it.

**The control plane is independent of the video plane.**  Verified on an OBSBOT
Tiny 4K: control commands land while another process holds the streaming
interface open at 1920x1080 MJPG, and the stream survives at 32.5 fps.  That is
why a robotics consumer can own the frames while a desktop application steers
the camera, and why this module opens the device without ever calling
``VIDIOC_STREAMON``.

Request codes below are computed with the kernel's ``_IOC`` macro and were
checked against a real device:

===================  ==========  ===============================
``VIDIOC_G_CTRL``    0xC008561B  read one control
``VIDIOC_S_CTRL``    0xC008561C  write one control
``VIDIOC_QUERYCTRL`` 0xC0445624  min / max / step / default / flags
===================  ==========  ===============================
"""

from __future__ import annotations

import errno
import fcntl
import os
import struct
from dataclasses import dataclass

_IOC_WRITE_READ = 3


def _ioc(direction: int, type_char: str, number: int, size: int) -> int:
    """The kernel's ``_IOC`` macro: direction, type, number and payload size."""

    return (direction << 30) | (size << 16) | (ord(type_char) << 8) | number


#: ``struct v4l2_control { __u32 id; __s32 value; }``
_CONTROL_LAYOUT = "ii"

#: ``struct v4l2_queryctrl`` — id, type, name[32], min, max, step, default, flags, reserved[2]
_QUERYCTRL_LAYOUT = "II32siiiiI8x"

VIDIOC_G_CTRL = _ioc(_IOC_WRITE_READ, "V", 27, struct.calcsize(_CONTROL_LAYOUT))
VIDIOC_S_CTRL = _ioc(_IOC_WRITE_READ, "V", 28, struct.calcsize(_CONTROL_LAYOUT))
VIDIOC_QUERYCTRL = _ioc(_IOC_WRITE_READ, "V", 36, struct.calcsize(_QUERYCTRL_LAYOUT))

#: ``struct v4l2_querymenu`` (packed) — id, index, union{name[32], s64 value}, reserved
_QUERYMENU_LAYOUT = "<II32sI"
VIDIOC_QUERYMENU = _ioc(_IOC_WRITE_READ, "V", 37, struct.calcsize(_QUERYMENU_LAYOUT))

V4L2_CTRL_FLAG_DISABLED = 0x0001
V4L2_CTRL_FLAG_READ_ONLY = 0x0002
V4L2_CTRL_FLAG_INACTIVE = 0x0010

V4L2_CTRL_TYPE_INTEGER = 1
V4L2_CTRL_TYPE_BOOLEAN = 2
V4L2_CTRL_TYPE_MENU = 3

#: Control IDs, all confirmed present on the Tiny 4K.
CONTROL_IDS: dict[str, int] = {
    # User controls
    "brightness": 0x00980900,
    "contrast": 0x00980901,
    "saturation": 0x00980902,
    "hue": 0x00980903,
    "white_balance_automatic": 0x0098090C,
    "gain": 0x00980913,
    "power_line_frequency": 0x00980918,
    "white_balance_temperature_k": 0x0098091A,
    "sharpness": 0x0098091B,
    "backlight_compensation": 0x0098091C,
    # Camera controls
    "auto_exposure": 0x009A0901,
    "exposure_time_absolute": 0x009A0902,
    "pan_absolute": 0x009A0908,
    "tilt_absolute": 0x009A0909,
    "focus_absolute": 0x009A090A,
    "focus_automatic_continuous": 0x009A090C,
    "zoom_absolute": 0x009A090D,
}


class V4l2ControlError(OSError):
    """A control ioctl failed for a reason the caller should see."""


class ControlUnavailableError(V4l2ControlError):
    """The control exists in the ABI but this device will not accept it now.

    Raised for controls the driver reports as disabled, read-only, or
    *inactive*.  Inactive is the common one and is not a defect: the Tiny 4K
    marks ``white_balance_temperature_k`` inactive while automatic white balance
    is on, and ``exposure_time_absolute`` inactive while auto-exposure is on.
    Turn the corresponding automatic control off first.
    """


@dataclass(frozen=True)
class ControlDescriptor:
    """What ``VIDIOC_QUERYCTRL`` reports about one control."""

    name: str
    driver_name: str
    minimum: int
    maximum: int
    step: int
    default: int
    flags: int
    #: ``V4L2_CTRL_TYPE_*``: 1 integer, 2 boolean, 3 menu, 4 button, ...  0 when unknown.
    control_type: int = 0

    @property
    def is_boolean(self) -> bool:
        return self.control_type == V4L2_CTRL_TYPE_BOOLEAN

    @property
    def is_menu(self) -> bool:
        return self.control_type == V4L2_CTRL_TYPE_MENU

    @property
    def disabled(self) -> bool:
        return bool(self.flags & V4L2_CTRL_FLAG_DISABLED)

    @property
    def read_only(self) -> bool:
        return bool(self.flags & V4L2_CTRL_FLAG_READ_ONLY)

    @property
    def inactive(self) -> bool:
        return bool(self.flags & V4L2_CTRL_FLAG_INACTIVE)

    @property
    def writable(self) -> bool:
        return not (self.disabled or self.read_only or self.inactive)


class V4l2ControlPlane:
    """Read and write V4L2 controls on one device node.

    Opening this does **not** start streaming and does not stop another process
    from streaming.  Use it as a context manager, or call
    :meth:`open` / :meth:`close` explicitly.
    """

    def __init__(self, device_path: str):
        self.device_path = device_path
        self._file_descriptor: int | None = None

    def __enter__(self) -> V4l2ControlPlane:
        self.open()
        return self

    def __exit__(self, *_exception_details: object) -> None:
        self.close()

    @property
    def is_open(self) -> bool:
        return self._file_descriptor is not None

    def open(self) -> None:
        if self._file_descriptor is not None:
            return
        try:
            # O_NONBLOCK so opening never waits on a device another process is
            # streaming from; control ioctls do not block regardless.
            self._file_descriptor = os.open(self.device_path, os.O_RDWR | os.O_NONBLOCK)
        except OSError as exc:
            raise V4l2ControlError(
                exc.errno,
                f"cannot open {self.device_path} for control: {exc.strerror}. "
                f"Check the device exists and that you have read/write access to it.",
            ) from exc

    def close(self) -> None:
        if self._file_descriptor is None:
            return
        os.close(self._file_descriptor)
        self._file_descriptor = None

    def _require_fd(self) -> int:
        if self._file_descriptor is None:
            raise V4l2ControlError(errno.EBADF, f"{self.device_path} control plane is not open")
        return self._file_descriptor

    def _ioctl(self, request: int, payload: bytes) -> bytes:
        """One ioctl on the open device: the ONLY place this class touches the kernel.

        WHY one seam (driver_obsbot, 2026-12-10): the twin's control plane
        (:class:`driver_obsbot.controls.TwinControlPlane`) overrides just this and
        :meth:`open` / :meth:`close`, answering the same packed structs as the
        uvcvideo driver. Every rule above it (clamping, the writable check, menu
        holes, the error messages) is then this class's own code on both backends.
        """

        return fcntl.ioctl(self._require_fd(), request, payload)

    @staticmethod
    def _control_id(name: str) -> int:
        try:
            return CONTROL_IDS[name]
        except KeyError:
            known = ", ".join(sorted(CONTROL_IDS))
            raise KeyError(f"unknown control {name!r}; known controls: {known}") from None

    def describe(self, name: str) -> ControlDescriptor:
        """Query one control's range and flags straight from the driver."""

        control_id = self._control_id(name)
        payload = struct.pack(_QUERYCTRL_LAYOUT, control_id, 0, b"", 0, 0, 0, 0, 0)
        try:
            raw = self._ioctl(VIDIOC_QUERYCTRL, payload)
        except OSError as exc:
            raise V4l2ControlError(
                exc.errno, f"{self.device_path}: querying {name!r} failed: {exc.strerror}"
            ) from exc

        _, control_type, driver_name, minimum, maximum, step, default, flags = struct.unpack(
            _QUERYCTRL_LAYOUT, raw
        )
        return ControlDescriptor(
            name=name,
            driver_name=driver_name.split(b"\x00", 1)[0].decode("ascii", "replace"),
            minimum=minimum,
            maximum=maximum,
            step=step,
            default=default,
            flags=flags,
            control_type=control_type,
        )

    def menu_items(self, name: str) -> dict[int, str]:
        """The named entries of a menu control, as the driver reports them.

        Menus can have holes: ``auto_exposure`` on a Tiny 4K spans 0..3 but only
        some indices are supported, and the driver rejects the rest.  An index
        the driver refuses is simply absent from the result.
        """

        descriptor = self.describe(name)
        control_id = self._control_id(name)
        items: dict[int, str] = {}
        for index in range(descriptor.minimum, descriptor.maximum + 1):
            payload = struct.pack(_QUERYMENU_LAYOUT, control_id, index, b"", 0)
            try:
                raw = self._ioctl(VIDIOC_QUERYMENU, payload)
            except OSError:
                continue
            _, _, label, _ = struct.unpack(_QUERYMENU_LAYOUT, raw)
            items[index] = label.split(b"\x00", 1)[0].decode("ascii", "replace")
        return items

    def get(self, name: str) -> int:
        """Read one control's current value."""

        control_id = self._control_id(name)
        payload = struct.pack(_CONTROL_LAYOUT, control_id, 0)
        try:
            raw = self._ioctl(VIDIOC_G_CTRL, payload)
        except OSError as exc:
            raise V4l2ControlError(
                exc.errno, f"{self.device_path}: reading {name!r} failed: {exc.strerror}"
            ) from exc
        _, value = struct.unpack(_CONTROL_LAYOUT, raw)
        return value

    def set(self, name: str, value: int) -> int:
        """Write one control, clamping to the driver's reported range.

        Returns the value the driver reports afterwards, which may differ from
        the request: V4L2 quantises to ``step``, and a PTZ motor reports the
        pose it actually reached.
        """

        descriptor = self.describe(name)
        if not descriptor.writable:
            raise ControlUnavailableError(
                errno.EACCES,
                f"{self.device_path}: control {name!r} is not writable right now "
                f"(disabled={descriptor.disabled}, read_only={descriptor.read_only}, "
                f"inactive={descriptor.inactive}). An inactive control usually means "
                f"its automatic counterpart is enabled — turn that off first.",
            )

        clamped = min(max(int(value), descriptor.minimum), descriptor.maximum)
        payload = struct.pack(_CONTROL_LAYOUT, self._control_id(name), clamped)
        try:
            self._ioctl(VIDIOC_S_CTRL, payload)
        except OSError as exc:
            raise V4l2ControlError(
                exc.errno,
                f"{self.device_path}: writing {name!r}={clamped} failed: {exc.strerror}",
            ) from exc
        return self.get(name)

    def snapshot(self, names: tuple[str, ...] | None = None) -> dict[str, int]:
        """Read many controls at once, skipping any this device does not expose."""

        wanted = names if names is not None else tuple(CONTROL_IDS)
        values: dict[str, int] = {}
        for name in wanted:
            try:
                values[name] = self.get(name)
            except V4l2ControlError:
                continue
        return values
