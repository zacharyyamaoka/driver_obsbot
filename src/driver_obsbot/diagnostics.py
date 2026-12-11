"""driver_obsbot diagnostics: the Robot DX (io-diagnostics) plugin for OBSBOT PTZ webcams, in the driver package.

Lifted from bam_ws ``obsbot_ptz_camera/diagnostics.py`` @ 384c8f65f (docs/provenance.md). Zach (2026-12-10): "100%
an important part here for the driver is like robotdx ... when you like plug it into the computer you actually see
all the information you want for each part", and "we want to be able to like easily open the standard debuging
winodws". The plugin keeps its RobotDx name ``obsbot_ptz_camera`` (the owner on the rows and in the host's
history); only the package that runs it changed.

It claims every USB 3564:* device (Remo Tech is the vendor behind every OBSBOT model).

    python -m driver_obsbot.diagnostics describe
    python -m driver_obsbot.diagnostics diagnose [--device ID]
    python -m driver_obsbot.diagnostics act --device ID --action open_console --dry-run
    python -m driver_obsbot.diagnostics act --device ID --action open_console --confirm TOKEN

It speaks the io-diagnostics plugin boundary (``plugins.d/README.md``): JSON lines on stdout, each a
diagnostics record v0 (io-diagnostics ``contract/record.py``, ``"diagnostics-record/0"``) tagged by
its ``record`` key. WHY it does not import io-diagnostics: a plugin runs in its driver's own uv env,
and this package's core is standard library only, so the records are written here in the
contract's canonical encoding (a field equal to its default is left out, ``level`` is always
written), the way intel_rgbd's plugin does; ``tests/test_diagnostics.py`` parses every line back
with the contract itself.

One ``diagnose`` reports, per camera:

- The camera entity (``kind`` device, ``via`` its USB port, ``hardware_id``
  ``usb:3564:<pid>:<USB serial>``, or ``usb:3564:<pid>@<port>`` for a unit with no serial, which is
  what the Tiny 4K reports) with the ``open_console`` action.
- Checks: ``identity`` (model, USB id and serial, capture node, by-id link, kernel driver,
  bcdDevice, driver version), ``usb link`` (sysfs speed and bcdUSB), ``image controls`` (every
  image control's value, default and range), ``pan tilt zoom`` (where the gimbal points, in
  degrees) and ``stream`` (which process, if any, holds the camera's nodes).

The rules that keep it from hurting anything:

- **TODO(robotdx-via-like_keras)**: Zach (2026-12-10) wants RobotDx to talk to the device THROUGH the like_keras
  component (a registry maps the DeviceAddress to the part/driver, then launches the component or attaches as a
  remote hardware interface); facts scraped from the host (sysfs, udev, /proc) stay direct. This pass keeps the
  plugin's direct control-plane reads (read ioctls only) because the component does not exist yet.
- **Never the stream, never the gimbal.** diagnose reads sysfs and /proc, and asks the V4L2 control
  plane ``VIDIOC_QUERYCTRL`` / ``VIDIOC_G_CTRL`` / ``VIDIOC_QUERYMENU`` only: no ``VIDIOC_S_CTRL``,
  no ``VIDIOC_STREAMON``, no buffers. WHY the controls may be read while another app streams: the
  control plane is independent of the video plane (``v4l2.py``, verified on a Tiny 4K at 1080p),
  so a running obsbot-viewer keeps its stream.
- **Busy means hands off.** Any other process holding one of the camera's video nodes (or its
  usbfs node) is named in ``stream`` with its pid and program, and ``open_console`` refuses with
  ``BusyHeldBy`` instead of starting a second viewer that would fight it for the stream.
- **Actions** run only through ``act``. ``open_console`` ("Open console (qv4l2)") starts the stock V4L2
  debugging window on the camera's capture node: ``qv4l2 -d /dev/videoN`` (v4l-utils' Qt control panel), else
  ``guvcview -d /dev/videoN``. WHY these and not a vendor app: OBSBOT ships no Linux app (OBSBOT WebCam is Windows
  and macOS only), and this camera's vendor stack on Linux IS uvcvideo, so v4l-utils' panel is its standard
  window, as realsense-viewer is RealSense's and tview is moteus'. Started detached in its own session so it
  outlives the plugin. It runs behind the host's ``camera_free`` gate (an OS gate: io-diagnostics host.py
  ``OS_GATES``) and refuses on its own with ``BusyHeldBy`` when any other process holds the camera's nodes. It needs ``--confirm <the camera's hardware_id>``
  (the dry run's ``confirm_token``). ``--dry-run`` runs nothing and prints one ``action-result``
  line whose ``command`` is the exact argv the button would run.

Exit codes: 0 = ran (the records carry the verdict), 3 = an action was refused, 1 = an action
failed, 2 = usage.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import time
from collections.abc import Callable, Iterable, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, TextIO

from . import __version__
from .camera import PAN_SIGN, TILT_SIGN
from .discovery import FIRMWARE_UNKNOWN, OBSBOT_VENDOR_ID, is_capture_node
from .types import ARCSECONDS_PER_DEGREE
from .v4l2 import CONTROL_IDS, V4l2ControlError, V4l2ControlPlane

# io-diagnostics contract/record.py SCHEMA; the tests pin it to the contract's.
SCHEMA = "diagnostics-record/0"
PLUGIN = "obsbot_ptz_camera"
OK, WARN, ERROR, UNKNOWN = "ok", "warn", "error", "unknown"

# Seconds between the host's diagnose calls. Must equal plugins.d/obsbot_ptz_camera.toml period_s:
# every status promises it as expected_period_s, and the host marks a record stale after 3 x it.
DIAGNOSE_PERIOD_S = 30.0
RECORD_FD_ENV = "IO_DIAGNOSTICS_RECORD_FD"  # io-diagnostics docs/runs-v1.md section 3
PORT_NAME = re.compile(r"^\d+-[\d.]+$")
GENERIC_PROGRAMS = re.compile(r"^(python[\d.]*|node|bash|sh|perl|uv)$")
PTZ_CONTROLS = ("pan_absolute", "tilt_absolute", "zoom_absolute")
# Every control this driver knows except the three that aim the gimbal: they are read separately,
# in degrees, and never written by this module.
IMAGE_CONTROLS = tuple(name for name in CONTROL_IDS if name not in PTZ_CONTROLS)
# WHY 480: the Tiny 4K is a USB 2.0 camera (DATASHEET: 480 Mbit/s, bcdUSB 2.10), so a high-speed
# link is its full speed; only a full-speed (12 Mbit/s) link cannot carry its MJPG stream.
USB_HIGH_SPEED_MBPS = 480
#: The standard debugging windows for a UVC camera on Linux, first found wins (see the module docstring).
CONSOLE_TOOLS = ("qv4l2", "guvcview")
CONSOLE_INSTALL_HINT = "sudo apt install qv4l2 (or guvcview)"
CONSOLE_LOG = Path.home() / ".cache" / "driver_obsbot" / "open_console.log"

CAMERA_FREE = [
    "camera_free",
    "No other process holds the camera's video nodes (no viewer, recorder or other app)",
]


def console_actions(tool: str = CONSOLE_TOOLS[0]) -> tuple[dict[str, Any], ...]:
    """The registered actions, naming the console ``tool`` that ``open_console`` would start.

    Field order and names are contract/record.py ``Action``'s. Name and title are the cross-driver vocabulary's
    (io-diagnostics docs/actions-vocabulary-v0.1.md)."""

    return (
        {
            "name": "open_console",
            # WHY "Open console (qv4l2)": the vocabulary's label plus the console in brackets
            # (record.py QUALIFIED_ACTIONS); the host also reads the program name from the brackets to
            # say "qv4l2 open (launched from RobotDx, pid N)" while it runs.
            "title": f"Open console ({tool})",
            "description": f"Start {tool}, the standard V4L2 debugging window, detached, on this camera. It "
            "opens the camera's video stream and holds it until it is closed, so nothing else may hold the "
            "camera.",
            # WHY interrupts (as realsense-viewer's): the window takes the stream, so a recorder
            # started after it cannot have the camera until it is closed.
            "danger": "interrupts",
            "scope": "device",
            "confirm": f"Open {tool} for {{name}}? It opens the camera's video stream and "
            "holds it until you close it.",
            "preconditions": [CAMERA_FREE],
            "kind": "changes",
        },
    )


ACTIONS = console_actions()
ACTION_NAMES = tuple(action["name"] for action in ACTIONS)


# ----- records: the contract's canonical encoding ------------------------------------------------
def _compact(fields: dict[str, Any], required: Iterable[str] = ()) -> dict[str, Any]:
    """Leave out every field equal to its contract default (record.py ``_fields``)."""

    keep = set(required)
    return {
        key: value
        for key, value in fields.items()
        if key in keep or value not in (None, "", [], {}, ())
    }


def _measurement(key: str, value: float | None, unit: str = "") -> dict[str, Any]:
    return _compact({"key": key, "value": value, "unit": unit}, required=("key",))


def _status(
    *,
    level: str,
    name: str,
    message: str,
    path: str,
    hardware_id: str,
    stamp: float,
    code: str = "",
    values: Sequence[tuple[str, Any]] = (),
    measurements: Sequence[dict[str, Any]] = (),
) -> dict[str, Any]:
    fields = {
        "level": level,
        "name": name,
        "message": message,
        "hardware_id": hardware_id,
        "values": [
            {"key": key, "value": str(value)} for key, value in values if value not in (None, "")
        ],
        "path": path,
        "code": "" if level == OK else code,
        "stamp": stamp,
        "expected_period_s": DIAGNOSE_PERIOD_S,
        "source": PLUGIN,
        "measurements": list(measurements),
    }
    return {"schema": SCHEMA, "record": "status", **_compact(fields, required=("level",))}


def _entity(
    *,
    path: str,
    name: str,
    via: str,
    hardware_id: str,
    identity: dict[str, str],
    actions: Sequence[dict[str, Any]],
) -> dict[str, Any]:
    fields = {
        "path": path,
        "name": name,
        "kind": "device",
        "via": via,
        "hardware_id": hardware_id,
        "identity": {key: value for key, value in identity.items() if value},
        "owner": PLUGIN,
        "actions": list(actions),
    }
    return {"schema": SCHEMA, "record": "entity", **_compact(fields, required=("path",))}


def _event(
    *,
    code: str,
    stamp: float,
    severity: str,
    message: str,
    path: str = "",
    hardware_id: str = "",
    args: dict[str, Any] | None = None,
) -> dict[str, Any]:
    fields = {
        "code": code,
        "stamp": stamp,
        "severity": None if severity == "info" else severity,  # "info" is the contract default
        "message": message,
        "path": path,
        "hardware_id": hardware_id,
        "args": args or {},
        "source": PLUGIN,
    }
    return {"schema": SCHEMA, "record": "event", **_compact(fields, required=("code",))}


def _action_fields(action: dict[str, Any]) -> dict[str, Any]:
    fields = dict(action)
    if fields.get("kind") == "changes":
        fields["kind"] = None  # the contract's default gate class: omitted like every default
    return _compact(fields, required=("name", "title", "description", "danger", "scope", "confirm"))


# ----- the machine: sysfs, /dev and /proc, swappable in the tests -------------------------------
def _spawn_detached(argv: Sequence[str], log_path: Path) -> int:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with open(log_path, "ab") as log:
        # WHY a log and not /dev/null: a viewer that cannot start (no display, the camera taken
        # in the meantime) would otherwise vanish without a word; the result names this file.
        log.write(f"\n--- {time.strftime('%Y-%m-%d %H:%M:%S')} {' '.join(argv)}\n".encode())
        log.flush()
        process = subprocess.Popen(  # noqa: S603 - argv is built from fixed parts
            list(argv),
            stdin=subprocess.DEVNULL,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,  # the console outlives this plugin process and its run's Stop
        )
    return process.pid


@dataclass
class Environment:
    """Where the plugin looks and what it calls: this machine by default, fakes in the tests."""

    sys_root: Path = Path("/sys")
    dev_root: Path = Path("/dev")
    proc_root: Path = Path("/proc")
    is_capture_node: Callable[[str], bool] = is_capture_node
    # A V4l2ControlPlane-shaped reader: open/close, describe, get, menu_items. Only reads are made.
    open_controls: Callable[[str], Any] = V4l2ControlPlane
    which: Callable[[str], str | None] = shutil.which
    spawn: Callable[[Sequence[str], Path], int] = _spawn_detached
    console_log: Path = CONSOLE_LOG
    clock: Callable[[], float] = time.time
    own_pid: int = field(default_factory=os.getpid)


@dataclass(frozen=True)
class UsbCamera:
    """One OBSBOT as the kernel shows it (sysfs only: nothing here talks to the camera)."""

    port: str  # "1-1"
    device_dir: Path  # the resolved sysfs USB device directory
    product_id: str  # "fef4"
    usb_serial: str  # the USB iSerial descriptor; the Tiny 4K reports none
    product: str  # "OBSBOT Tiny 4K"
    manufacturer: str  # "Remo Tech Co., Ltd."
    bcd_device: str  # sysfs bcdDevice, "0409": the USB device release, not the vendor firmware
    speed_mbps: float | None  # sysfs ``speed``: 480 = USB 2 high speed
    usb_version: str  # sysfs ``version``, the bcdUSB of the current link: "2.1"
    video_nodes: tuple[Path, ...] = ()
    capture_node: Path | None = None  # the node that answers VIDIOC_QUERYCAP with VIDEO_CAPTURE
    usb_node: Path | None = None  # /dev/bus/usb/BBB/DDD
    by_id: str = ""  # the /dev/v4l/by-id link to the capture node
    kernel_driver: str = ""  # "uvcvideo"

    @property
    def model(self) -> str:
        return self.product or f"OBSBOT {OBSBOT_VENDOR_ID}:{self.product_id}"

    @property
    def slug(self) -> str:
        return re.sub(r"[^a-z0-9]+", "-", self.model.lower()).strip("-")

    @property
    def usb_id(self) -> str:
        return f"{OBSBOT_VENDOR_ID}:{self.product_id}"

    @property
    def hardware_id(self) -> str:
        # The record spec's rule 4: what sysfs shows, so the OS observer computes the same string.
        # WHY @port without a serial: io_facts.skeleton writes usb:<vid>:<pid>@<port> then, and the
        # host attaches these records to its device row by an exact hardware_id match.
        if not self.usb_serial:
            return f"usb:{self.usb_id}@{self.port}"
        return f"usb:{self.usb_id}:{self.usb_serial}"

    @property
    def label(self) -> str:
        return f"{self.model} usb-{self.usb_serial or self.port}"

    def parent(self) -> str:
        return f"host/usb-{self.port}"

    def path(self) -> str:
        return f"{self.parent()}/{self.slug}-{self.usb_serial or self.port}"

    def nodes(self) -> tuple[Path, ...]:
        # WHY the usbfs node too: an app built on libusb holds it instead of a video node.
        return self.video_nodes + ((self.usb_node,) if self.usb_node else ())


def _read(path: Path) -> str:
    try:
        return path.read_text(errors="replace").strip()
    except OSError:
        return ""


def _number(text: str) -> float | int | None:
    try:
        value = float(text)
    except ValueError:
        return None
    return int(value) if value.is_integer() else value


def _usb_version(text: str) -> str:
    """sysfs ``version`` (" 2.10", bcdUSB) -> "2.1"."""

    major, _, minor = text.strip().partition(".")
    return f"{major}.{minor.rstrip('0') or '0'}" if major and minor else text.strip()


def _node_order(path: Path) -> int:
    return int("".join(c for c in path.name if c.isdigit()) or -1)


def list_cameras(env: Environment) -> list[UsbCamera]:
    """Every enumerated USB device with vendor 3564, by port. Reads sysfs; the only device access
    is ``VIDIOC_QUERYCAP`` on its video nodes (discovery.is_capture_node), to find the capture
    one."""

    devices_dir = env.sys_root / "bus" / "usb" / "devices"
    video_class = env.sys_root / "class" / "video4linux"
    video_devices = []
    if video_class.is_dir():
        for entry in sorted(video_class.glob("video*"), key=_node_order):
            video_devices.append((entry, os.path.realpath(entry / "device")))
    by_id_dir = env.dev_root / "v4l" / "by-id"
    by_id_links = sorted(by_id_dir.iterdir()) if by_id_dir.is_dir() else []
    cameras = []
    entries = sorted(devices_dir.iterdir()) if devices_dir.is_dir() else []
    for link in entries:
        if not PORT_NAME.match(link.name) or _read(link / "idVendor").lower() != OBSBOT_VENDOR_ID:
            continue
        device_dir = Path(os.path.realpath(link))
        busnum, devnum = _number(_read(link / "busnum")), _number(_read(link / "devnum"))
        usb_node = None
        if busnum and devnum:
            usb_node = env.dev_root / "bus" / "usb" / f"{int(busnum):03d}" / f"{int(devnum):03d}"
        mine = [
            entry for entry, target in video_devices if target.startswith(str(device_dir) + os.sep)
        ]
        video_nodes = tuple(env.dev_root / entry.name for entry in mine)
        # WHY ask the driver: an OBSBOT exposes two nodes with the same name, and only one is a
        # capture node (the other carries metadata); discovery.py explains the trap.
        capture = next((node for node in video_nodes if env.is_capture_node(str(node))), None)
        driver = ""
        by_id = ""
        if capture is not None:
            driver_link = video_class / capture.name / "device" / "driver"
            driver = Path(os.path.realpath(driver_link)).name if driver_link.exists() else ""
            target = os.path.realpath(capture)
            by_id = next(
                (str(item) for item in by_id_links if os.path.realpath(item) == target), ""
            )
        cameras.append(
            UsbCamera(
                port=link.name,
                device_dir=device_dir,
                product_id=_read(link / "idProduct").lower(),
                usb_serial=_read(link / "serial"),
                product=_read(link / "product"),
                manufacturer=_read(link / "manufacturer"),
                bcd_device=_read(link / "bcdDevice"),
                speed_mbps=_number(_read(link / "speed")),
                usb_version=_usb_version(_read(link / "version")),
                video_nodes=video_nodes,
                capture_node=capture,
                usb_node=usb_node,
                by_id=by_id,
                kernel_driver=driver,
            )
        )
    return cameras


@dataclass(frozen=True)
class Holder:
    """One other process with one of the camera's nodes open."""

    pid: int
    program: str  # "obsbot-viewer", or an interpreter's script / module
    node: str  # the node it holds: "/dev/video14"

    @property
    def pair(self) -> str:
        return f"{self.pid} {self.program}"  # the "pid program" form the host reads

    @property
    def words(self) -> str:
        return f"{self.program} (pid {self.pid}) on {self.node}"


def _program(proc: Path, comm: str) -> str:
    """The program a person knows: ``comm``, or for an interpreter its ``-m`` module or script."""

    if not GENERIC_PROGRAMS.match(comm):
        return comm
    try:
        argv = (proc / "cmdline").read_bytes().decode(errors="replace").split("\0")
    except OSError:
        return comm
    args = [word for word in argv[1:] if word]
    for index, word in enumerate(args):
        if word == "-m" and index + 1 < len(args):
            return args[index + 1]
        if word == "-c":
            return comm  # inline code names no program
        if not word.startswith("-"):
            return Path(word).name.removesuffix(".py") or comm
    return comm


def scan_holders(camera: UsbCamera, env: Environment) -> list[Holder]:
    """Every OTHER process holding one of the camera's nodes, read from ``/proc/*/fd`` (never by
    opening the node). This process is never its own holder."""

    wanted = {os.path.realpath(node): str(node) for node in camera.nodes()}
    holders = []
    try:
        processes = sorted(env.proc_root.iterdir(), key=lambda entry: entry.name)
    except OSError:
        processes = []
    for process in processes:
        if not process.name.isdigit() or int(process.name) == env.own_pid:
            continue
        try:
            held = sorted(
                {
                    wanted[target]
                    for descriptor in (process / "fd").iterdir()
                    if (target := os.path.realpath(descriptor)) in wanted
                }
            )
        except OSError:  # gone, or another user's process: its fds are not ours to read
            continue
        if held:
            program = _program(process, _read(process / "comm") or "?")
            holders += [Holder(int(process.name), program, node) for node in held]
    return holders


# ----- the checks --------------------------------------------------------------------------------
def _degrees(raw: int, sign: int) -> float:
    return round(sign * raw / ARCSECONDS_PER_DEGREE, 3)


def read_controls(camera: UsbCamera, env: Environment) -> tuple[dict[str, dict[str, Any]], str]:
    """``({control: {value, default, minimum, maximum, inactive, label}}, error)``: every control
    the camera exposes, through the control plane's READ ioctls only (no S_CTRL, no stream)."""

    if camera.capture_node is None:
        return {}, "no capture node"
    controls: dict[str, dict[str, Any]] = {}
    plane = env.open_controls(str(camera.capture_node))
    try:
        plane.open()
    except OSError as error:
        return {}, str(error)
    try:
        for name in CONTROL_IDS:
            try:
                descriptor = plane.describe(name)
                if descriptor.disabled:
                    continue
                value = plane.get(name)
            except V4l2ControlError:
                continue  # a control this model does not expose
            label = ""
            if descriptor.is_menu:
                try:
                    label = plane.menu_items(name).get(value, "")
                except V4l2ControlError:
                    label = ""
            controls[name] = {
                "value": value,
                "default": descriptor.default,
                "minimum": descriptor.minimum,
                "maximum": descriptor.maximum,
                "inactive": descriptor.inactive,
                "label": label,
            }
    finally:
        plane.close()
    return controls, ""


def camera_records(
    camera: UsbCamera,
    controls: dict[str, dict[str, Any]],
    controls_error: str,
    holders: Sequence[Holder],
    *,
    now: float,
    actions: Sequence[dict[str, Any]] = ACTIONS,
) -> list[dict[str, Any]]:
    """The camera's entity and checks, as contract records."""

    path = camera.path()
    hardware_id = camera.hardware_id
    identity = {
        "manufacturer": camera.manufacturer or "Remo Tech",
        "model": camera.model,
        "serial_number": camera.usb_serial,
    }
    records = [
        _entity(
            path=path,
            name=camera.model,
            via=camera.parent(),
            hardware_id=hardware_id,
            identity=identity,
            actions=[_action_fields(action) for action in actions],
        )
    ]

    def status(check: str, level: str, message: str, **details: Any) -> dict[str, Any]:
        return _status(
            level=level,
            name=f"{camera.label}: {check}",
            message=message,
            path=path,
            hardware_id=hardware_id,
            stamp=now,
            **details,
        )

    capture = str(camera.capture_node) if camera.capture_node else ""
    identity_values = [
        ("model", camera.model),
        ("manufacturer", camera.manufacturer),
        ("usb_id", camera.usb_id),
        ("usb_serial", camera.usb_serial or "none (the camera reports no USB serial)"),
        ("usb_port", camera.port),
        ("capture_node", capture),
        ("video_nodes", ", ".join(str(node) for node in camera.video_nodes)),
        ("by_id", camera.by_id),
        ("kernel_driver", camera.kernel_driver),
        # WHY bcdDevice and no firmware version: the vendor firmware string (1.2.5.4 on the rack's
        # Tiny 4K) sits behind OBSBOT's extension unit, which this driver does not speak.
        ("usb_bcd_device", camera.bcd_device),
        ("firmware_version", f"unknown: {FIRMWARE_UNKNOWN}"),
        ("driver_version", f"driver_obsbot {__version__}"),
    ]
    if camera.capture_node is None:
        nodes = ", ".join(str(node) for node in camera.video_nodes) or "none"
        records.append(
            status(
                "identity",
                ERROR,
                f"{camera.model} on USB {camera.port} ({camera.usb_id}) has no V4L2 capture node "
                f"(video nodes: {nodes}): check that uvcvideo is loaded and /dev/video* is "
                "readable",
                code="NoCaptureNode",
                values=identity_values,
            )
        )
    else:
        serial = f"USB serial {camera.usb_serial}" if camera.usb_serial else "no USB serial"
        records.append(
            status(
                "identity",
                OK,
                f"{camera.model} on USB {camera.port} at {capture} ({camera.usb_id}, {serial})",
                values=identity_values,
            )
        )

    speed = camera.speed_mbps
    link_values = [("usb_version", camera.usb_version)]
    link_measure = [_measurement("link_speed", speed, "Mbit/s")]
    if speed is None:
        records.append(
            status(
                "usb link",
                UNKNOWN,
                "sysfs reports no link speed",
                code="LinkUnknown",
                values=link_values,
            )
        )
    elif speed < USB_HIGH_SPEED_MBPS:
        records.append(
            status(
                "usb link",
                WARN,
                f"USB {camera.usb_version or '?'} at {speed:g} Mbit/s: too slow for video; plug it "
                "into another port or cable (the camera needs a 480 Mbit/s link)",
                code="UsbLinkSlow",
                values=link_values,
                measurements=link_measure,
            )
        )
    else:
        records.append(
            status(
                "usb link",
                OK,
                f"USB {camera.usb_version or '?'} at {speed:g} Mbit/s",
                values=link_values,
                measurements=link_measure,
            )
        )

    if controls_error:
        unread = f"could not read the controls of {capture or camera.port}: {controls_error}"
        for check in ("image controls", "pan tilt zoom"):
            records.append(status(check, UNKNOWN, unread, code="ControlsUnreadable"))
    else:
        image = {name: controls[name] for name in IMAGE_CONTROLS if name in controls}
        values = []
        changed = []
        for name, control in image.items():
            label = f" ({control['label']})" if control["label"] else ""
            inactive = ", inactive" if control["inactive"] else ""
            values.append(
                (
                    name,
                    f"{control['value']}{label} (default {control['default']}, "
                    f"{control['minimum']}..{control['maximum']}{inactive})",
                )
            )
            # WHY skip inactive controls: an automatic counterpart drives them (exposure time
            # under auto-exposure), so their value is not a setting anybody left behind.
            if not control["inactive"] and control["value"] != control["default"]:
                changed.append(f"{name} {control['value']} (default {control['default']})")
        if changed:
            summary = f"{len(image)} read; off the driver default: {', '.join(changed)}"
        else:
            summary = f"{len(image)} read, all active ones at the driver default"
        records.append(
            status(
                "image controls",
                OK,
                summary,
                # WHY values only: they are settings, not telemetry, and a key may not appear in
                # both values and measurements (contract.validate)
                values=values,
            )
        )
        if all(name in controls for name in PTZ_CONTROLS):
            pan, tilt, zoom = (controls[name] for name in PTZ_CONTROLS)
            pan_deg, tilt_deg = _degrees(pan["value"], PAN_SIGN), _degrees(tilt["value"], TILT_SIGN)
            pan_range = sorted(
                (_degrees(pan["minimum"], PAN_SIGN), _degrees(pan["maximum"], PAN_SIGN))
            )
            tilt_range = sorted(
                (_degrees(tilt["minimum"], TILT_SIGN), _degrees(tilt["maximum"], TILT_SIGN))
            )
            records.append(
                status(
                    "pan tilt zoom",
                    OK,
                    f"pan {pan_deg:+.1f}°, tilt {tilt_deg:+.1f}°, zoom {zoom['value']} "
                    "(read only: nothing was moved)",
                    values=[
                        ("pan_range_deg", f"{pan_range[0]:g}..{pan_range[1]:g}"),
                        ("tilt_range_deg", f"{tilt_range[0]:g}..{tilt_range[1]:g}"),
                        ("zoom_range", f"{zoom['minimum']}..{zoom['maximum']}"),
                        ("convention", "positive pan aims right, positive tilt aims up"),
                    ],
                    measurements=[
                        _measurement("pan", pan_deg, "deg"),
                        _measurement("tilt", tilt_deg, "deg"),
                        _measurement("zoom", zoom["value"], "1"),
                    ],
                )
            )
        else:
            missing = ", ".join(name for name in PTZ_CONTROLS if name not in controls)
            records.append(
                status(
                    "pan tilt zoom",
                    UNKNOWN,
                    f"the camera exposes no {missing} control",
                    code="NoPtzControls",
                )
            )

    if holders:
        named = ", ".join(holder.words for holder in holders)
        # WHY OK and not unknown: every check above still ran (the controls are read beside the
        # stream), and a camera in use is not a fault. open_console is what refuses.
        records.append(
            status(
                "stream",
                OK,
                f"held by {named}; its stream is not touched (the controls are read beside it)",
                values=[("port_holders", ", ".join(holder.pair for holder in holders))],
            )
        )
    else:
        records.append(
            status(
                "stream",
                OK,
                "free: no other process holds the camera",
                values=[("port_holders", "none")],
            )
        )
    return records


# ----- the three verbs ---------------------------------------------------------------------------
def describe(env: Environment | None = None) -> dict[str, Any]:
    """What this plugin claims and can do (the plugin boundary's ``describe``). Passive."""

    env = env or Environment()
    return {
        "name": PLUGIN,
        "title": "OBSBOT PTZ camera",
        "version": __version__,
        "schema": SCHEMA,
        # WHY every product id: the vendor id is Remo Tech's on every OBSBOT, the product id varies
        # by model (discovery.py).
        "matches": [f"usb:{OBSBOT_VENDOR_ID}:*"],
        "actions": [
            {"schema": SCHEMA, "record": "action", **_action_fields(action)}
            for action in console_actions(console_tool(env))
        ],
        "icon": "camera",
        "period_s": DIAGNOSE_PERIOD_S,
        "device_ids": "USB port (1-1), the skeleton id usb:1-1, usb:3564:<pid>@<port> or "
        "usb:3564:<pid>:<USB serial>, the USB serial, /dev/videoN, a /dev/v4l/by-id link, a sysfs "
        "path or a host tree path (host/usb-1-1/...)",
        "confirm_token": "open_console takes --confirm <the camera's hardware_id>, the dry run's "
        "confirm_token",
        "dry_run": "act ... --dry-run runs nothing and prints one action-result line whose "
        "command is what the button would run",
    }


def _aliases(camera: UsbCamera) -> set[str]:
    names = {camera.port, f"usb:{camera.port}", camera.hardware_id, str(camera.device_dir)}
    if camera.usb_serial:
        names.add(camera.usb_serial)
    for node in camera.video_nodes:
        names |= {str(node), os.path.realpath(node)}
    if camera.by_id:
        names.add(camera.by_id)
    return names


def select_cameras(cameras: Sequence[UsbCamera], device: str) -> list[UsbCamera]:
    device = device.strip()
    resolved = os.path.realpath(device) if device.startswith("/") else device
    found = []
    for camera in cameras:
        names = _aliases(camera)
        segments = device.split("/")
        if (
            device in names
            or resolved in names
            or f"usb-{camera.port}" in segments  # a host tree path
            or resolved.startswith(str(camera.device_dir) + os.sep)  # a sysfs path below it
        ):
            found.append(camera)
    return found


def _not_found(device: str, cameras: Sequence[UsbCamera], now: float) -> dict[str, Any]:
    plugged = ", ".join(f"{camera.port} {camera.label}" for camera in cameras) or "none"
    return _event(
        code="DeviceNotFound",
        stamp=now,
        severity=WARN,
        message=f"no OBSBOT matches {device!r} (plugged: {plugged})",
        args={"device": device, "plugged": [camera.hardware_id for camera in cameras]},
    )


def diagnose(device: str | None = None, *, env: Environment | None = None) -> list[dict[str, Any]]:
    """Records for ``device`` (every OBSBOT when None). Never opens the stream, never moves."""

    env = env or Environment()
    now = env.clock()
    cameras = list_cameras(env)
    targets = select_cameras(cameras, device) if device else cameras
    if device and not targets:
        return [_not_found(device, cameras, now)]
    records = []
    for camera in targets:
        holders = scan_holders(camera, env)  # before our own open, though it never counts us
        controls, error = read_controls(camera, env)
        records += camera_records(camera, controls, error, holders, now=now,
                                  actions=console_actions(console_tool(env)))
    return records


def console_tool(env: Environment) -> str:
    """The first installed of :data:`CONSOLE_TOOLS`, else the first one's name (the action still shows; running it
    refuses ``ToolMissing``)."""

    return next((tool for tool in CONSOLE_TOOLS if env.which(tool)), CONSOLE_TOOLS[0])


def console_command(camera: UsbCamera, env: Environment) -> list[str]:
    """Exactly what ``open_console`` starts: the debugging window on the camera's capture node."""

    tool = console_tool(env)
    return [env.which(tool) or tool, "-d", str(camera.capture_node)]


def act(
    device: str,
    action: str,
    confirm: str | None = None,
    *,
    dry_run: bool = False,
    env: Environment | None = None,
) -> tuple[int, list[dict[str, Any]]]:
    """Run one registered action on one camera: ``(exit code, records)``. Refuses, never takes."""

    env = env or Environment()
    now = env.clock()
    cameras = list_cameras(env)
    targets = select_cameras(cameras, device)
    camera = targets[0] if len(targets) == 1 else None
    path = camera.path() if camera else ""
    hardware_id = camera.hardware_id if camera else ""

    def event(code: str, severity: str, message: str, **args: Any) -> dict[str, Any]:
        return _event(
            code=code,
            stamp=now,
            severity=severity,
            message=message,
            path=path,
            hardware_id=hardware_id,
            args={"action": action, **args},
        )

    def refused(reason: str, message: str, **args: Any) -> tuple[int, list[dict[str, Any]]]:
        return 3, [
            event("ActionRefused", WARN, f"{action} refused: {message}", reason=reason, **args)
        ]

    tool = console_tool(env)
    action_by_name = {item["name"]: item for item in console_actions(tool)}
    if action not in action_by_name:
        return refused("UnknownAction", f"registered: {', '.join(ACTION_NAMES)}")
    if camera is None:
        named = "matches several cameras" if targets else "matches no plugged OBSBOT"
        return refused("DeviceNotFound", f"{device!r} {named}")
    if camera.capture_node is None:
        return refused("NoCaptureNode", f"{camera.label} has no V4L2 capture node to view")
    definition = action_by_name[action]
    holders = scan_holders(camera, env)
    command = console_command(camera, env)
    if dry_run:
        held = "; ".join(holder.words for holder in holders)
        result = {
            "schema": SCHEMA,
            "record": "action-result",
            "action": action,
            "title": definition["title"],
            "dry_run": True,
            "danger": definition["danger"],
            "path": path,
            "hardware_id": hardware_id,
            "command_kind": "argv",
            "command": command,
            "preconditions": [
                {
                    "check": CAMERA_FREE[0],
                    "text": CAMERA_FREE[1],
                    "state": "fail" if holders else "pass",
                    "detail": f"held by {held}" if holders else "no holder",
                }
            ],
            "confirm_required": True,
            "confirm_token": hardware_id,
            "confirm_given": bool(confirm),
            "source": PLUGIN,
            "stamp": now,
            "message": f"dry run: {action} on {camera.label} would run the command; nothing ran",
        }
        return 0, [_compact(result, required=("schema", "record", "action", "command"))]
    if not confirm:
        return refused(
            "ConfirmRequired", f"it takes the camera's stream: pass --confirm {hardware_id}"
        )
    if confirm != hardware_id:
        return refused(
            "ConfirmMismatch",
            f"--confirm {confirm!r} is not this camera's hardware_id ({hardware_id}); nothing ran",
        )
    if holders:
        # WHY refuse rather than start a second window: it would fail to get the stream, or take it
        # from whoever has it; the person closes the holder first (the realsense-viewer rule).
        held = ", ".join(holder.words for holder in holders)
        return refused(
            "BusyHeldBy",
            f"{camera.label} is held by {held}; nothing is taken from it",
            holders=[holder.pair for holder in holders],
        )
    if env.which(tool) is None:
        return refused("ToolMissing", f"none of {', '.join(CONSOLE_TOOLS)} is installed: {CONSOLE_INSTALL_HINT}")
    try:
        pid = env.spawn(command, env.console_log)
    except OSError as error:
        return 1, [event("ActionFailed", ERROR, f"{action} failed: {error}")]
    message = (
        f"open_console started {tool} on {camera.capture_node} (pid {pid}); it holds the "
        f"camera's stream until it is closed (its output: {env.console_log})"
    )
    return 0, [
        event(
            "ActionCompleted", "info", message, pid=pid, command=command, log=str(env.console_log)
        )
    ]


def _emit(stream: TextIO, records: Iterable[dict[str, Any]]) -> None:
    for record in records:
        stream.write(json.dumps(record, ensure_ascii=False) + "\n")
    stream.flush()


def _record_stream() -> TextIO:
    """``$IO_DIAGNOSTICS_RECORD_FD`` when the host runs an act on a terminal (docs/runs-v1.md),
    else stdout, the protocol of every other verb."""

    fd = os.environ.get(RECORD_FD_ENV)
    if fd and fd.isdigit():
        try:
            return os.fdopen(int(fd), "w", buffering=1)
        except OSError:
            pass
    return sys.stdout


def main(
    argv: Sequence[str] | None = None,
    *,
    env: Environment | None = None,
    stream: TextIO | None = None,
) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m driver_obsbot.diagnostics",
        description="Robot DX plugin for OBSBOT PTZ cameras (JSON lines on stdout).",
    )
    verbs = parser.add_subparsers(dest="verb", required=True)
    verbs.add_parser("describe", help="what this plugin matches and the actions it registers")
    checks = verbs.add_parser("diagnose", help="entities + status records; never opens the stream")
    checks.add_argument("--device", help="one camera (describe's device_ids); default: all")
    action = verbs.add_parser("act", help="run one registered action on one camera")
    action.add_argument("--device", required=True)
    action.add_argument("--action", required=True, help=", ".join(ACTION_NAMES))
    action.add_argument("--confirm", help="the camera's hardware_id (the dry run's confirm_token)")
    action.add_argument(
        "--dry-run",
        action="store_true",
        help="run nothing: print one action-result line naming the command and its preconditions",
    )
    arguments = parser.parse_args(argv)
    if arguments.verb == "describe":
        _emit(stream or sys.stdout, [describe(env)])
        return 0
    if arguments.verb == "diagnose":
        _emit(stream or sys.stdout, diagnose(arguments.device, env=env))
        return 0
    code, records = act(
        arguments.device,
        arguments.action,
        arguments.confirm,
        dry_run=arguments.dry_run,
        env=env,
    )
    _emit(stream or _record_stream(), records)
    return code


if __name__ == "__main__":
    sys.exit(main())
