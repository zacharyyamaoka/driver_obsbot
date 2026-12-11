"""Find OBSBOT capture nodes without hardcoding a ``/dev/video*`` index.

``/dev/video*`` numbers are assigned in enumeration order.  On the development
machine the Tiny 4K sat at ``/dev/video2`` with a Logitech C920e below it and an
Intel RealSense above; plugging the RealSense in first, or rebooting, moves it.
A hardcoded index is a bug waiting for the next reboot.

Two further traps this module handles:

* **Every OBSBOT exposes two nodes with the same name.**  On the Tiny 4K,
  ``/dev/video2`` and ``/dev/video3`` both report ``"OBSBOT Tiny 4K: OBSBOT
  Tiny 4K"``.  Only the first is a capture node; the second carries metadata.
  Matching on name alone gives you the wrong one half the time, so this module
  asks the driver via ``VIDIOC_QUERYCAP``.
* **The USB product ID varies by model** but the vendor ID does not, so
  matching is by vendor (``3564``, Remo Tech) with the card name as a fallback
  for units that report an unexpected vendor.
"""

from __future__ import annotations

import fcntl
import os
import struct
from dataclasses import dataclass
from pathlib import Path

from .families import FAMILIES, OBSBOT, CameraFamily
from .types import DeviceInfo
from .v4l2 import _ioc

_IOC_READ = 2

#: ``struct v4l2_capability`` — driver[16], card[32], bus_info[32], version,
#: capabilities, device_caps, reserved[3]
_QUERYCAP_LAYOUT = "16s32s32sIII12x"

VIDIOC_QUERYCAP = _ioc(_IOC_READ, "V", 0, struct.calcsize(_QUERYCAP_LAYOUT))

V4L2_CAP_VIDEO_CAPTURE = 0x00000001
V4L2_CAP_DEVICE_CAPS = 0x80000000

#: Remo Tech Co., Ltd. — the vendor behind every OBSBOT camera.
OBSBOT_VENDOR_ID = "3564"

_SYSFS_VIDEO4LINUX = Path("/sys/class/video4linux")


def _read_sysfs_text(path: Path) -> str | None:
    try:
        return path.read_text().strip()
    except OSError:
        return None


def _usb_ids(node_name: str) -> tuple[str | None, str | None, str | None]:
    """``(vendor_id, product_id, serial)`` for a ``videoN`` node, or ``None``s.

    The USB device attributes live on the grandparent of the V4L2 node: the
    node's ``device`` symlink points at the USB *interface*, whose parent is the
    USB device carrying ``idVendor``/``idProduct``/``serial``.
    """

    interface = _SYSFS_VIDEO4LINUX / node_name / "device"
    usb_device = interface / ".."
    return (
        _read_sysfs_text(usb_device / "idVendor"),
        _read_sysfs_text(usb_device / "idProduct"),
        _read_sysfs_text(usb_device / "serial"),
    )


def is_capture_node(device_path: str) -> bool:
    """Ask the driver whether this node can actually deliver video frames.

    Uses ``device_caps`` when the driver provides it, because ``capabilities``
    reports the union across all nodes of the physical device and so is true for
    the metadata node too.
    """

    try:
        with open(device_path, "rb", buffering=0) as device:
            raw = fcntl.ioctl(
                device, VIDIOC_QUERYCAP, b"\x00" * struct.calcsize(_QUERYCAP_LAYOUT)
            )
    except OSError:
        return False

    _, _, _, _, capabilities, device_caps = struct.unpack(_QUERYCAP_LAYOUT, raw)
    effective = device_caps if capabilities & V4L2_CAP_DEVICE_CAPS else capabilities
    return bool(effective & V4L2_CAP_VIDEO_CAPTURE)


def _find_cameras(families: tuple[CameraFamily, ...]) -> tuple[DeviceInfo, ...]:
    if not _SYSFS_VIDEO4LINUX.is_dir():
        return ()

    found: list[DeviceInfo] = []
    for node in sorted(
        _SYSFS_VIDEO4LINUX.iterdir(),
        key=lambda entry: int("".join(c for c in entry.name if c.isdigit()) or -1),
    ):
        card_name = _read_sysfs_text(node / "name") or ""
        vendor_id, product_id, serial = _usb_ids(node.name)

        model = next((m for m in families if m.matches(vendor_id, card_name)), None)
        if model is None:
            continue

        device_path = f"/dev/{node.name}"
        if not is_capture_node(device_path):
            continue

        found.append(
            DeviceInfo(
                device_path=device_path,
                model_name=card_name,
                vendor_id=vendor_id or "unknown",
                product_id=product_id or "unknown",
                serial=serial,
                model_key=model.key,
            )
        )
    return tuple(found)


@dataclass(frozen=True)
class UsbDescriptor:
    """The USB device descriptor of one camera as sysfs shows it: what the device says it is. ``serial`` is "" when the
    device reports no iSerial (the rack's Tiny 4K reports none)."""

    vendor_id: str
    product_id: str
    serial: str
    manufacturer: str
    product: str
    bcd_device: str


#: The rack's Tiny 4K as sysfs showed it on 2026-11-13 (tests/test_diagnostics.py fixture): the firmware twin's default.
TINY_4K_DESCRIPTOR = UsbDescriptor(vendor_id="3564", product_id="fef4", serial="", manufacturer="Remo Tech Co., Ltd.",
                                   product="OBSBOT Tiny 4K", bcd_device="0409")
#: WHY no firmware version: the vendor firmware string (1.2.5.4, docs/log/Log.md 2026-07-28, read by the vendor app) sits
#: behind OBSBOT's UVC extension unit, which this driver does not speak. bcdDevice is the USB device release, not it.
FIRMWARE_UNKNOWN = ("behind OBSBOT's UVC extension unit, which driver_obsbot does not speak (bcdDevice is the USB "
                    "release, not the vendor firmware)")


def usb_descriptor(device_path: str) -> UsbDescriptor:
    """The USB descriptor of the device behind a ``/dev/videoN`` node, read from sysfs (passive: no ioctl, no open).
    Raises ``LookupError`` when sysfs has no USB device behind the node."""

    node = Path(os.path.realpath(device_path)).name if device_path.startswith("/dev/") else device_path
    usb_device = _SYSFS_VIDEO4LINUX / node / "device" / ".."

    def read(name: str) -> str:
        return _read_sysfs_text(usb_device / name) or ""

    vendor, product_id = read("idVendor"), read("idProduct")
    if not vendor or not product_id:
        raise LookupError(f"{device_path}: sysfs shows no USB device behind {node}")
    return UsbDescriptor(vendor_id=vendor.lower(), product_id=product_id.lower(), serial=read("serial"),
                         manufacturer=read("manufacturer"), product=read("product"), bcd_device=read("bcdDevice"))


def identity_of(descriptor: UsbDescriptor, *, route: str) -> dict:
    """``identity()``'s answer for a descriptor: the RobotDx entity's keys (manufacturer, model, serial_number,
    firmware_version) plus the USB ids, with every field the device does not report as None and its reason in
    ``unknown``."""

    unknown = {"firmware_version": FIRMWARE_UNKNOWN}
    if not descriptor.serial:
        unknown["serial_number"] = "the device reports no USB serial (iSerial empty in sysfs)"
    return {"manufacturer": descriptor.manufacturer or None, "model": descriptor.product or None,
            "serial_number": descriptor.serial or None, "firmware_version": None,
            "usb_vendor": descriptor.vendor_id, "usb_product": descriptor.product_id,
            "usb_bcd_device": descriptor.bcd_device or None, "unknown": unknown, "route": route}


def find_obsbot_cameras() -> tuple[DeviceInfo, ...]:
    """Every OBSBOT capture node currently attached, in ``/dev/video*`` order.

    Returns an empty tuple when none is attached — absence of hardware is a
    normal condition to branch on, not an error.  Metadata-only nodes are
    filtered out, so each physical camera appears at most once.

    WHY OBSBOT only: the dora node, agent and tap resolve "the camera" to the
    first entry; widening this would let a newly plugged PIXY take the
    OBSBOT's place on the rig. Use :func:`find_ptz_cameras` for every model.
    """

    return _find_cameras((OBSBOT,))


def find_ptz_cameras() -> tuple[DeviceInfo, ...]:
    """Every supported PTZ camera (:data:`~driver_obsbot.families.FAMILIES`) attached."""

    return _find_cameras(FAMILIES)


def resolve_device_path(device_path: str | None = None) -> str:
    """Return ``device_path`` if given, else the first OBSBOT capture node.

    Loud at the hardware boundary: raises rather than silently falling back to
    another camera on the machine, because on a multi-camera robot picking the
    wrong sensor is far worse than failing to start.
    """

    if device_path is not None:
        return device_path

    cameras = find_obsbot_cameras()
    if not cameras:
        raise RuntimeError(
            "no OBSBOT capture device found. Check `lsusb | grep -i obsbot` and "
            "`ls /dev/video*`; pass device_path explicitly to override discovery."
        )
    return cameras[0].device_path


def camera_key(device_path: str, sysfs: Path = Path("/sys")) -> str:
    """The name a camera's remembered settings are stored under.

    ``"serial:<usb serial>"`` when the USB device has a serial, else
    ``"port:<usb port>"`` (e.g. ``port:1-2``), which holds while the camera stays
    in the same socket.  A Tiny 4K reports no serial, so it goes by its port.
    The viewer's layout and presets and the shared mount config
    (:mod:`driver_obsbot.mount`) all use this one key.
    """

    node = Path(os.path.realpath(device_path)).name
    usb_device = sysfs / "class" / "video4linux" / node / "device" / ".."
    serial = _read_sysfs_text(usb_device / "serial")
    if serial:
        return f"serial:{serial}"
    try:
        port = usb_device.resolve().name
    except OSError:
        port = node
    return f"port:{port}"


def stream_holders(device_path: str, proc: Path = Path("/proc")) -> str:
    """Who has ``device_path`` open, as "obsbot-viewer (pid 123)"; "" when nobody else.

    Reads /proc/<pid>/fd links (only this user's processes are readable, which
    is every process that could be holding a webcam in a desktop session).
    """

    if not device_path:
        return ""
    names: list[str] = []
    own = os.getpid()
    for entry in proc.iterdir() if proc.is_dir() else ():
        if not entry.name.isdigit() or int(entry.name) == own:
            continue
        try:
            if not any(os.readlink(fd) == device_path for fd in (entry / "fd").iterdir()):
                continue
            argv = (entry / "cmdline").read_bytes().split(b"\0")
        except OSError:
            continue
        # Name a Python console script by its script, not by "python3"; ``-m pkg.mod`` by its module
        # (the dora node runs as ``python -m driver_obsbot.dora_node``).
        words = [Path(word.decode(errors="replace")).name for word in argv if word]
        program = next((word for word in words[1:2] if not word.startswith("-")), None)
        if program is None and words[1:2] == ["-m"] and len(words) > 2:
            program = words[2]
        name = program if words and words[0].startswith("python") and program else (
            words[0] if words else "?")
        names.append(f"{name} (pid {entry.name})")
    return ", ".join(names)
