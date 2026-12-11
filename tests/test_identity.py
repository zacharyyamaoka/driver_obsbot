"""``identity()``: who the camera says it is, on both backends, so a deployment check can match it against its record.

The real query is the USB descriptor in sysfs (vendor/product id, iManufacturer, iProduct, iSerial, bcdDevice) of the
opened capture node. Fixture numbers are the rack's Tiny 4K as sysfs showed it on 2026-11-13 (tests/test_diagnostics.py):
USB 3564:fef4, "Remo Tech Co., Ltd." / "OBSBOT Tiny 4K", no USB serial, bcdDevice 0409. The vendor firmware version
(1.2.5.4, docs/log/Log.md) sits behind OBSBOT's UVC extension unit, which this driver does not speak: it must read as
explicitly unknown, never guessed.
"""

from __future__ import annotations

import pytest

from driver_obsbot import discovery
from driver_obsbot.camera import ObsbotPtzCamera
from driver_obsbot.discovery import TINY_4K_DESCRIPTOR, UsbDescriptor, usb_descriptor
from driver_obsbot.firmware_twin import reset_twin
from driver_obsbot.part import ObsbotPart

TWIN = "twin:identity-test"


@pytest.fixture(autouse=True)
def _fresh_twin():
    reset_twin(TWIN)
    yield
    reset_twin(TWIN)


def _sysfs(tmp_path, *, serial: str | None) -> object:
    root = tmp_path / "video4linux"
    node = root / "video14"
    (node / "device").mkdir(parents=True)
    usb = node / "device" / ".."
    for name, value in (("idVendor", "3564"), ("idProduct", "fef4"), ("manufacturer", "Remo Tech Co., Ltd."),
                        ("product", "OBSBOT Tiny 4K"), ("bcdDevice", "0409")):
        (usb / name).write_text(value + "\n")
    if serial is not None:
        (usb / "serial").write_text(serial + "\n")
    return root


def test_the_real_query_reads_the_usb_descriptor_of_the_capture_node(tmp_path, monkeypatch):
    monkeypatch.setattr(discovery, "_SYSFS_VIDEO4LINUX", _sysfs(tmp_path, serial=None))
    assert usb_descriptor("/dev/video14") == UsbDescriptor(
        vendor_id="3564", product_id="fef4", serial="", manufacturer="Remo Tech Co., Ltd.", product="OBSBOT Tiny 4K",
        bcd_device="0409")


def test_the_real_camera_reports_its_descriptor_and_says_what_it_cannot_read(tmp_path, monkeypatch):
    monkeypatch.setattr(discovery, "_SYSFS_VIDEO4LINUX", _sysfs(tmp_path, serial="RMTK0001"))
    camera = ObsbotPtzCamera("/dev/video14")
    camera.device_path = "/dev/video14"  # as open() resolves it; no device is opened here
    found = camera.identity()
    assert found["model"] == "OBSBOT Tiny 4K" and found["manufacturer"] == "Remo Tech Co., Ltd."
    assert (found["usb_vendor"], found["usb_product"], found["serial_number"]) == ("3564", "fef4", "RMTK0001")
    assert found["usb_bcd_device"] == "0409"
    assert found["firmware_version"] is None and "extension unit" in found["unknown"]["firmware_version"]
    assert "sysfs" in found["route"]


def test_a_unit_with_no_usb_serial_reads_serial_unknown_not_empty(tmp_path, monkeypatch):
    monkeypatch.setattr(discovery, "_SYSFS_VIDEO4LINUX", _sysfs(tmp_path, serial=None))
    camera = ObsbotPtzCamera("/dev/video14")
    camera.device_path = "/dev/video14"
    found = camera.identity()
    assert found["serial_number"] is None and "no USB serial" in found["unknown"]["serial_number"]


def test_the_real_camera_refuses_identity_before_it_is_opened():
    with pytest.raises(RuntimeError, match="open"):
        ObsbotPtzCamera("/dev/video14").identity()


def test_the_twin_answers_the_tiny_4k_of_record_by_default():
    part = ObsbotPart("obsbot", config=_twin_config())
    try:
        found = part.identity()
    finally:
        part.close()
    assert (found["usb_vendor"], found["usb_product"], found["model"]) == ("3564", "fef4", "OBSBOT Tiny 4K")
    assert found["serial_number"] is None and found["firmware_version"] is None
    assert found["route"].startswith("firmware twin")
    assert TINY_4K_DESCRIPTOR.product == "OBSBOT Tiny 4K"


def test_the_twin_answers_the_descriptor_it_was_seeded_with():
    """WHY seedable: a deployment check proves it can fail by giving the twin a wrong identity."""

    other = UsbDescriptor(vendor_id="3564", product_id="fef0", serial="WRONG1", manufacturer="Remo Tech Co., Ltd.",
                          product="OBSBOT Tiny 2", bcd_device="0100")
    part = ObsbotPart("obsbot", config=_twin_config(), usb=other)
    try:
        found = part.identity()
    finally:
        part.close()
    assert (found["usb_product"], found["model"], found["serial_number"]) == ("fef0", "OBSBOT Tiny 2", "WRONG1")


def test_the_twin_refuses_a_descriptor_that_is_not_one():
    with pytest.raises(TypeError, match="UsbDescriptor"):
        ObsbotPart("obsbot", config=_twin_config(), usb={"product": "OBSBOT Tiny 4K"})


def _twin_config():
    from driver_obsbot.part import DEFAULT_CONFIG

    from dataclasses import replace

    return replace(DEFAULT_CONFIG, device_path=TWIN)
