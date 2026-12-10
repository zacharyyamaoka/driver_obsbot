"""Tests for device discovery, including the two traps that bite in the field."""

from __future__ import annotations

import pytest

from driver_obsbot import discovery
from driver_obsbot.discovery import (
    OBSBOT_VENDOR_ID,
    find_obsbot_cameras,
    resolve_device_path,
)


def _fake_sysfs(tmp_path, nodes):
    """Build a ``/sys/class/video4linux`` lookalike.

    ``nodes`` maps ``"video2"`` to ``(card_name, vendor_id, product_id)``.
    """

    root = tmp_path / "video4linux"
    root.mkdir()
    for index, (node_name, (card_name, vendor, product)) in enumerate(nodes.items()):
        node = root / node_name
        (node / "device").mkdir(parents=True)
        (node / "name").write_text(card_name + "\n")
        usb_device = node / "device" / ".."
        (usb_device / "idVendor").write_text(vendor + "\n")
        (usb_device / "idProduct").write_text(product + "\n")
        _ = index
    return root


def test_the_metadata_node_is_filtered_out(tmp_path, monkeypatch):
    """Every OBSBOT exposes two identically-named nodes; only one captures.

    On the Tiny 4K, /dev/video2 and /dev/video3 both report
    "OBSBOT Tiny 4K: OBSBOT Tiny 4K". Matching on name alone picks the
    metadata node half the time.
    """

    root = _fake_sysfs(tmp_path, {
        "video2": ("OBSBOT Tiny 4K: OBSBOT Tiny 4K", OBSBOT_VENDOR_ID, "fef4"),
        "video3": ("OBSBOT Tiny 4K: OBSBOT Tiny 4K", OBSBOT_VENDOR_ID, "fef4"),
    })
    monkeypatch.setattr(discovery, "_SYSFS_VIDEO4LINUX", root)
    monkeypatch.setattr(discovery, "is_capture_node", lambda path: path == "/dev/video2")

    found = find_obsbot_cameras()
    assert [camera.device_path for camera in found] == ["/dev/video2"]


def test_other_vendors_cameras_are_never_returned(tmp_path, monkeypatch):
    """Picking the wrong sensor on a multi-camera robot is worse than failing."""

    root = _fake_sysfs(tmp_path, {
        "video0": ("Logi Webcam C920e", "046d", "08b6"),
        "video2": ("OBSBOT Tiny 4K: OBSBOT Tiny 4K", OBSBOT_VENDOR_ID, "fef4"),
        "video4": ("Intel(R) RealSense(TM) Depth Ca", "8086", "0b3a"),
    })
    monkeypatch.setattr(discovery, "_SYSFS_VIDEO4LINUX", root)
    monkeypatch.setattr(discovery, "is_capture_node", lambda path: True)

    found = find_obsbot_cameras()
    assert [camera.device_path for camera in found] == ["/dev/video2"]
    assert found[0].usb_id == f"{OBSBOT_VENDOR_ID}:fef4"


def test_nodes_are_returned_in_numeric_not_lexicographic_order(tmp_path, monkeypatch):
    """String sorting puts video10 before video2; the device order is numeric."""

    root = _fake_sysfs(tmp_path, {
        "video10": ("OBSBOT Meet 2", OBSBOT_VENDOR_ID, "1234"),
        "video2": ("OBSBOT Tiny 4K: OBSBOT Tiny 4K", OBSBOT_VENDOR_ID, "fef4"),
    })
    monkeypatch.setattr(discovery, "_SYSFS_VIDEO4LINUX", root)
    monkeypatch.setattr(discovery, "is_capture_node", lambda path: True)

    assert [c.device_path for c in find_obsbot_cameras()] == ["/dev/video2", "/dev/video10"]


def test_a_camera_reporting_an_odd_vendor_still_matches_by_name(tmp_path, monkeypatch):
    root = _fake_sysfs(tmp_path, {
        "video2": ("OBSBOT Tail Air", "ffff", "0001"),
    })
    monkeypatch.setattr(discovery, "_SYSFS_VIDEO4LINUX", root)
    monkeypatch.setattr(discovery, "is_capture_node", lambda path: True)

    assert len(find_obsbot_cameras()) == 1


def test_no_camera_attached_is_an_empty_tuple_not_an_exception(tmp_path, monkeypatch):
    """Absence of hardware is a normal condition to branch on."""

    root = _fake_sysfs(tmp_path, {"video0": ("Logi Webcam C920e", "046d", "08b6")})
    monkeypatch.setattr(discovery, "_SYSFS_VIDEO4LINUX", root)
    monkeypatch.setattr(discovery, "is_capture_node", lambda path: True)

    assert find_obsbot_cameras() == ()


def test_resolve_refuses_to_substitute_another_camera(tmp_path, monkeypatch):
    """Loud at the hardware boundary: no silent fallback to the webcam."""

    root = _fake_sysfs(tmp_path, {"video0": ("Logi Webcam C920e", "046d", "08b6")})
    monkeypatch.setattr(discovery, "_SYSFS_VIDEO4LINUX", root)
    monkeypatch.setattr(discovery, "is_capture_node", lambda path: True)

    with pytest.raises(RuntimeError, match="no OBSBOT capture device found"):
        resolve_device_path()


def test_an_explicit_path_bypasses_discovery_entirely():
    assert resolve_device_path("/dev/video7") == "/dev/video7"


def test_stream_holders_names_a_python_module_and_a_console_script(tmp_path):
    """obsbot_node runs as ``python -m driver_obsbot.dora_node``: name it by its module."""

    import os

    from driver_obsbot.discovery import stream_holders

    device = tmp_path / "video8"
    device.write_text("")
    for pid, argv in (("101", [b"/venv/bin/python", b"-m", b"driver_obsbot.dora_node"]),
                      ("102", [b"/venv/bin/python3", b"/home/bam/.local/bin/obsbot-tap"])):
        (tmp_path / "proc" / pid / "fd").mkdir(parents=True)
        os.symlink(device, tmp_path / "proc" / pid / "fd" / "3")
        (tmp_path / "proc" / pid / "cmdline").write_bytes(b"\0".join(argv) + b"\0")
    holders = stream_holders(str(device), proc=tmp_path / "proc")
    assert "driver_obsbot.dora_node (pid 101)" in holders
    assert "obsbot-tap (pid 102)" in holders
