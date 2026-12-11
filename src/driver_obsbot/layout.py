"""What hangs under one plugged OBSBOT: the camera itself, one row, read-only.

    from driver_obsbot.layout import layout, resolve, to_json
    layout("usb:3564:fef4@1-3")      # Layout(children=(Child(path="", kind="camera", ...),), note="")
    layout("twin")                    # the firmware twin's camera (the seeded Tiny 4K descriptor)
    layout("usb:3564:fef4@9-9")       # Layout(children=(), note="not scanned: no OBSBOT at usb:3564:fef4@9-9 ...")

    uv run python -m driver_obsbot.layout usb:3564:fef4@1-3      # one JSON line

The same shape as driver_moteus.layout (the USB layer names the driver, the driver names the device's children; Zach,
2026-12-11: "the usb tells us the driver. and then I guess the driver can tell us the layout for like it and any children
that device may have"). A camera has no children: the one row (``path=""``, ``kind="camera"``) is the device's own, read
by ``camera_part`` (a read-only ObsbotPart: control plane only, never the stream).

``device`` may be written any of the ways a person or the launcher has it: the device name of robot_drivers PEP 0006
(``usb:3564:fef4@1-3``; ``usb:<vid>:<pid>:<serial>`` for a camera that reports a USB serial, which the Tiny 4K does
not), a robot_msgs ``Usb`` (what the launcher passes), a sysfs USB port (``1-3``), a capture node (``/dev/video2``), a
USB serial, or ``twin`` (the firmware twin).

Passive and bounded: it reads sysfs and asks the kernel VIDIOC_QUERYCAP of the candidate nodes (``discovery``), opens no
stream and writes nothing; the whole look is bounded by ``timeout_s`` (a wedged uvcvideo ioctl costs the timeout, never
a hang).
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import os
import sys
from collections.abc import Callable
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from robot_msgs.control import Usb

from .devices import MATCHES, discover
from .discovery import TINY_4K_DESCRIPTOR, UsbDescriptor, is_capture_node, usb_descriptor

CAMERA_PART = "driver_obsbot.layout:camera_part"
TWIN = "twin"
#: The firmware twin's USB address: the seeded Tiny 4K, at a port no real bus has ("twin").
TWIN_ADDRESS = Usb(int(TINY_4K_DESCRIPTOR.vendor_id, 16), int(TINY_4K_DESCRIPTOR.product_id, 16), port_path=TWIN)
TIMEOUT_S = 2.0


@dataclass(frozen=True)
class Child:
    """One thing under the device. Paths are relative to the device (driver_moteus.layout.Child's fields)."""

    path: str  # "": the camera is the device's own row
    name: str  # "OBSBOT Tiny 4K" (also the built part's name)
    kind: str  # "camera"
    via: str  # the parent's path: "" (nothing hangs under anything else)
    part: str  # "module:Callable" that builds the read-only part reading it
    args_list: tuple = ()
    args: dict = field(default_factory=dict)  # JSON-plain kwargs for ``part``
    hardware_id: str = ""  # the USB serial when the camera reports one, else ""


@dataclass(frozen=True)
class Layout:
    children: tuple[Child, ...]
    note: str = ""  # why the camera is missing ("not scanned: ..."); "" when it was found
    key: str = ""  # the device name (robot_drivers PEP 0006), "" when the device was not found
    node: str = ""  # the capture node read ("/dev/video2", "twin:obsbot"), "" when not found


@dataclass
class Seams:
    """Everything that reaches outside the process, so tests run on fakes."""

    sys_root: Path = Path("/sys")
    discover: Callable[[], list] | None = None  # None = devices.discover (sysfs)
    capture_node: Callable[[str], str | None] | None = None  # (usb port path) -> "/dev/videoN"; None = sysfs + QUERYCAP
    descriptor: Callable[[str], UsbDescriptor] | None = None  # (node) -> its USB descriptor; None = discovery.usb_descriptor


# ------------------------------------------------------------------------------------------------------------ names


def device_key(address: Usb) -> str:
    """robot_drivers PEP 0006's device name: ``usb:<vid>:<pid>:<serial>`` when the device reports a serial (the name then
    survives a port change), else ``usb:<vid>:<pid>@<port>``. The Tiny 4K reports none, so it goes by its port."""

    ids = f"usb:{address.vendor_id:04x}:{address.product_id or 0:04x}"
    if address.serial:
        return f"{ids}:{address.serial}"
    return f"{ids}@{address.port_path}"


def _claimed(address: Any) -> bool:
    return isinstance(address, Usb) and any(
        isinstance(pattern, Usb) and pattern.vendor_id == address.vendor_id and pattern.product_id == address.product_id
        for pattern in MATCHES)


def resolve(device: Any, seams: Seams | None = None) -> Usb:
    """The plugged OBSBOT ``device`` names (see the module docstring), as its robot_msgs ``Usb``; raises LookupError
    naming what is plugged when nothing matches."""

    seams = seams or Seams()
    if device == TWIN or device == TWIN_ADDRESS or device == device_key(TWIN_ADDRESS):
        return TWIN_ADDRESS
    plugged = [address for address in (seams.discover or discover)() if _claimed(address)]
    if isinstance(device, Usb):
        wanted = device_key(device) if device.port_path or device.serial else None
        found = [a for a in plugged if device_key(a) == wanted or (device.serial and a.serial == device.serial)
                 or (device.port_path and a.port_path == device.port_path)]
    else:
        text = str(device)
        if text.startswith("/dev/"):
            port = _port_of_node(text, seams.sys_root)
            found = [a for a in plugged if a.port_path == port]
        else:
            found = [a for a in plugged
                     if text in (device_key(a), a.port_path) or (a.serial and text.lower() == a.serial.lower())]
    if len(found) != 1:
        seen = ", ".join(device_key(a) for a in plugged) or "none"
        raise LookupError(f"no OBSBOT at {device}" if not found else f"{device} names {len(found)} cameras"
                          f" (plugged OBSBOT-family cameras: {seen})")
    return found[0]


def _port_of_node(node: str, sys_root: Path) -> str:
    name = Path(os.path.realpath(node)).name
    return (sys_root / "class" / "video4linux" / name / "device" / "..").resolve().name


def capture_node(port_path: str, sys_root: Path = Path("/sys")) -> str | None:
    """The capture node (``/dev/videoN``) of the USB device at ``port_path``, or None. Every OBSBOT has two nodes; the
    kernel's VIDIOC_QUERYCAP says which one captures (discovery.is_capture_node)."""

    folder = sys_root / "class" / "video4linux"
    try:
        nodes = sorted(folder.iterdir(), key=lambda entry: int("".join(c for c in entry.name if c.isdigit()) or -1))
    except OSError:
        return None
    for node in nodes:
        try:
            port = (node / "device" / "..").resolve().name
        except OSError:
            continue
        if port == port_path and is_capture_node(f"/dev/{node.name}"):
            return f"/dev/{node.name}"
    return None


# ------------------------------------------------------------------------------------------------------------ the part


def camera_part(name: str, *, device: str, backend: str = "real") -> Any:
    """The read-only part of the camera at ``device`` (a capture node, or ``twin:obsbot`` with backend
    "firmware_twin"): ObsbotPart(read_only=True), control plane only."""

    from .config import ObsbotConfig
    from .part import ObsbotPart

    config = ObsbotConfig(device_path=device, mount=None, image_controls=None, warmup_frames=0)
    return ObsbotPart(name, config=config, backend=backend, read_only=True)


def from_device(device: Any, **options: Any) -> Any:
    """``part = "driver_obsbot:from_device"`` in robot-driver.toml: the read-only, idle ObsbotPart of the plugged camera
    (``ObsbotPart.from_device``). Opens nothing until the part is first read."""

    from .part import ObsbotPart

    return ObsbotPart.from_device(device, **options)


# ------------------------------------------------------------------------------------------------------------ layout


def _look(device: Any, seams: Seams) -> Layout:
    address = resolve(device, seams)
    key = device_key(address)
    if address == TWIN_ADDRESS:
        descriptor, node, backend = TINY_4K_DESCRIPTOR, "twin:obsbot", "firmware_twin"
    else:
        node = (seams.capture_node or (lambda port: capture_node(port, seams.sys_root)))(address.port_path)
        if node is None:
            return Layout((), note=f"not scanned: {key} has no capture node (unbound from uvcvideo?)", key=key)
        descriptor, backend = (seams.descriptor or usb_descriptor)(node), "real"
    name = descriptor.product or "OBSBOT"
    child = Child(path="", name=name, kind="camera", via="", part=CAMERA_PART, args_list=(name,),
                  args={"device": node, "backend": backend}, hardware_id=descriptor.serial)
    return Layout((child,), key=key, node=node)


def layout(device: Any, *, timeout_s: float = TIMEOUT_S, seams: Seams | None = None) -> Layout:
    """The camera at ``device`` as one row, or no rows and a note starting "not scanned" saying why. Bounded by
    ``timeout_s``; never raises for a missing or wedged camera."""

    seams = seams or Seams()
    pool = concurrent.futures.ThreadPoolExecutor(max_workers=1, thread_name_prefix="obsbot layout")
    try:
        return pool.submit(_look, device, seams).result(timeout_s)
    except concurrent.futures.TimeoutError:
        return Layout((), note=f"not scanned: {device} did not answer within {timeout_s:g} s")
    except (LookupError, OSError) as missing:
        return Layout((), note=f"not scanned: {missing}")
    finally:
        pool.shutdown(wait=False, cancel_futures=True)  # WHY no wait: a wedged ioctl must not hold the caller


def to_json(result: Layout) -> str:
    return json.dumps(asdict(result))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m driver_obsbot.layout", description=__doc__.splitlines()[0])
    parser.add_argument("device", help="usb:3564:fef4@1-3, a USB port (1-3), /dev/videoN, a serial, or 'twin'")
    parser.add_argument("--timeout", type=float, default=TIMEOUT_S)
    options = parser.parse_args(argv)
    result = layout(options.device, timeout_s=options.timeout)
    print(to_json(result))
    return 0 if result.children else 1


if __name__ == "__main__":
    sys.exit(main())


__all__ = ["CAMERA_PART", "TWIN", "TWIN_ADDRESS", "Child", "Layout", "Seams", "camera_part", "capture_node",
           "device_key", "from_device", "layout", "resolve", "to_json"]
