"""Transport-agnostic discovery: ``MATCHES`` and a passive ``discover()`` over a fake sysfs and a fake ``where`` file.

Nothing here opens a device: discover() reads sysfs attribute files and one config file only (the test proves it by
giving it trees with no /dev at all).
"""

from __future__ import annotations

from pathlib import Path

from robot_msgs.control import Ethernet, Usb, address_key, matches

from driver_obsbot.devices import GATEWAY_PORT, MATCHES, claims, discover


def _usb(root: Path, port: str, vendor: str, product: str, serial: str | None = None) -> None:
    device = root / "bus" / "usb" / "devices" / port
    device.mkdir(parents=True)
    (device / "idVendor").write_text(vendor + "\n")
    (device / "idProduct").write_text(product + "\n")
    if serial is not None:
        (device / "serial").write_text(serial + "\n")


def test_matches_name_the_tiny_4k_the_pixy_and_the_network_door():
    assert Usb(0x3564, 0xFEF4) in MATCHES
    assert Usb(0x328F, 0x00C0) in MATCHES  # EMEET PIXY, models.py
    assert Ethernet(port=GATEWAY_PORT) in MATCHES  # obsbot-net's LAN door (protocol.DEFAULT_TCP_PORT)
    assert GATEWAY_PORT == 47911


def test_discover_reads_sysfs_and_keeps_only_claimed_devices(tmp_path):
    sys_root = tmp_path / "sys"
    _usb(sys_root, "1-2", "3564", "fef4")  # the Tiny 4K: no USB serial
    _usb(sys_root, "3-1.4", "328f", "00c0", serial="PIXY123")
    _usb(sys_root, "1-3", "0483", "5740", serial="272813EF")  # an fdcanusb: not ours
    _usb(sys_root, "usb1", "1d6b", "0002")  # a root hub: not a port name
    (sys_root / "bus" / "usb" / "devices" / "1-2:1.0").mkdir()  # an interface: skipped
    found = discover(sys_root=sys_root, where_file=tmp_path / "missing")
    assert found == [Usb(0x3564, 0xFEF4, port_path="1-2"), Usb(0x328F, 0x00C0, serial="PIXY123", port_path="3-1.4")]
    assert address_key(found[0]) == "usb:3564:fef4@1-2"  # RobotDx's key for the rig's Tiny 4K
    assert all(claims(address) for address in found)


def test_discover_reads_the_gateway_where_file(tmp_path):
    where = tmp_path / "where"
    where.write_text("# written by install_workstation_client.sh\n192.168.1.67:47911  # cell-3lf70284\n")
    found = discover(sys_root=tmp_path / "no-sys", where_file=where)
    assert found == [Ethernet(host="192.168.1.67", port=47911)]
    assert matches(Ethernet(port=GATEWAY_PORT), found[0])


def test_discover_on_an_empty_machine_is_empty(tmp_path):
    assert discover(sys_root=tmp_path, where_file=tmp_path / "none") == []


def test_unclaimed_address_is_not_claimed():
    assert not claims(Usb(0x8086, 0x0B07))
    assert not claims(Ethernet(host="10.0.0.1", port=80))
