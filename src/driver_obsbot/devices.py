"""Which devices this driver claims, over any transport, and a passive scan for them.

Zach (2026-12-10): "also support ethernet, etc different types". robot_msgs 0.28's ``DeviceAddress`` is the sum type
(``Usb | Ethernet | Can | Serial``); this module only states the OBSBOT's patterns and enumerates.

``MATCHES``:

- ``Usb(0x3564, 0xFEF4)``: the OBSBOT Tiny 4K (Remo Tech). Other OBSBOT models share the vendor id with other
  product ids, which this package has not measured; the RobotDx plugin (diagnostics.py) still claims ``usb:3564:*``.
- ``Usb(0x328F, 0x00C0)``: the EMEET PIXY, the other PTZ model the driver drives (models.py).
- ``Ethernet(port=47911)``: the camera behind its obsbot-net gateway's LAN door (net/protocol.py
  ``DEFAULT_TCP_PORT``; the rig's camera has sat on the arm mini PC since 2026-12-07). A client reaches it with
  ``OBSBOT_NET_TCP=<host>:47911``.

``discover()`` is passive: it reads sysfs attribute files (``/sys/bus/usb/devices/*/idVendor`` ...) and the client's
``~/.config/obsbot-net/where`` file. It never opens ``/dev/video*``, a socket or a stream.
"""

from __future__ import annotations

import re
from pathlib import Path

from robot_msgs.control import DeviceAddress, Ethernet, Usb, matches

#: obsbot-net's TCP port (net/protocol.py DEFAULT_TCP_PORT; repeated so this module imports no socket code).
GATEWAY_PORT = 47911
OBSBOT_TINY_4K = Usb(0x3564, 0xFEF4)
EMEET_PIXY = Usb(0x328F, 0x00C0)
MATCHES: tuple[DeviceAddress, ...] = (OBSBOT_TINY_4K, EMEET_PIXY, Ethernet(port=GATEWAY_PORT))

#: Where the workstation's obsbot-net client finds the gateway (bam_ws install_workstation_client.sh writes it).
WHERE_FILE = Path.home() / ".config" / "obsbot-net" / "where"
_PORT_NAME = re.compile(r"^\d+-[\d.]+$")  # "1-2", "3-1.4": a USB device, not a hub root or an interface


def claims(address: DeviceAddress) -> bool:
    """True when one of ``MATCHES`` claims ``address``."""

    return any(matches(pattern, address) for pattern in MATCHES)


def _read(path: Path) -> str | None:
    try:
        return path.read_text().strip() or None
    except OSError:
        return None


def _usb_devices(sys_root: Path) -> list[Usb]:
    devices_dir = sys_root / "bus" / "usb" / "devices"
    try:
        entries = sorted(devices_dir.iterdir(), key=lambda entry: entry.name)
    except OSError:
        return []
    found = []
    for entry in entries:
        if not _PORT_NAME.match(entry.name):
            continue
        vendor, product = _read(entry / "idVendor"), _read(entry / "idProduct")
        if vendor is None or product is None:
            continue
        try:
            found.append(Usb(int(vendor, 16), int(product, 16), serial=_read(entry / "serial"), port_path=entry.name))
        except ValueError:
            continue
    return found


def _gateways(where_file: Path) -> list[Ethernet]:
    text = _read(where_file)
    found = []
    for line in (text or "").splitlines():
        spec = line.split("#", 1)[0].strip()
        if not spec:
            continue
        host, _, port = spec.rpartition(":")
        try:
            found.append(Ethernet(host=host or None, port=int(port)))
        except ValueError:
            continue
    return found


def discover(*, sys_root: Path = Path("/sys"), where_file: Path = WHERE_FILE) -> list[DeviceAddress]:
    """Every device on this machine that ``MATCHES`` claims: USB ones from sysfs, network ones from the client's
    ``where`` file. Passive: reads files only, opens no device and no socket."""

    candidates: list[DeviceAddress] = [*_usb_devices(sys_root), *_gateways(where_file)]
    return [address for address in candidates if claims(address)]


__all__ = ["EMEET_PIXY", "GATEWAY_PORT", "MATCHES", "OBSBOT_TINY_4K", "WHERE_FILE", "claims", "discover"]
