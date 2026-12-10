"""The package's outside: the robotparts entry point, light imports, ObsbotConfig."""

from __future__ import annotations

import subprocess
import sys
from importlib.metadata import entry_points

import pytest

from driver_obsbot import ObsbotConfig, make_camera
from driver_obsbot.controls import TINY_4K, UNVERIFIED


def test_registered_as_the_obsbot_driver_for_robotparts():
    found = {point.name: point for point in entry_points(group="robotparts.drivers")}
    assert "obsbot" in found, "pip install -e . registers [project.entry-points.'robotparts.drivers']"
    assert found["obsbot"].value == "driver_obsbot"
    module = found["obsbot"].load()
    assert module.ObsbotConfig is ObsbotConfig and callable(module.make_camera)


def test_import_is_light_and_net_needs_no_v4l2():
    """robotparts.drivers.obsbot and the Windows CLI import this without fcntl, numpy or OpenCV."""

    code = ("import sys, driver_obsbot, driver_obsbot.net.cli, driver_obsbot.net.protocol;"
            "heavy = [m for m in ('driver_obsbot.v4l2', 'driver_obsbot.camera', 'numpy', 'cv2') if m in sys.modules];"
            "print(heavy); assert not heavy, heavy")
    subprocess.run([sys.executable, "-c", code], check=True)


def test_config_names_are_checked_values_are_the_devices_call():
    with pytest.raises(KeyError, match="unknown control 'exposure'"):
        ObsbotConfig(controls={"exposure": 100})
    with pytest.raises(TypeError, match="integer"):
        ObsbotConfig(controls={"brightness": "50"})
    config = ObsbotConfig(controls={"brightness": 9000})  # out of range: the camera clamps it at open
    assert config.controls == {"brightness": 9000}
    with pytest.raises(TypeError, match="read-only"):
        config.controls["brightness"] = 1


def test_config_round_trips_through_a_dict():
    config = ObsbotConfig(device_path="twin:x", width=640, height=480, controls={"gain": 4}, mount=None)
    again = ObsbotConfig.from_dict(config.to_dict())
    assert again == config and hash(again) == hash(config)
    with pytest.raises(ValueError, match="unknown ObsbotConfig keys"):
        ObsbotConfig.from_dict({"fps": 30})


def test_make_camera_backends():
    from driver_obsbot import BACKENDS, FirmwareTwin, ObsbotPtzCameraTwin

    assert BACKENDS == ("real", "firmware_twin")
    assert type(make_camera(backend="firmware_twin")) is FirmwareTwin
    assert type(make_camera(backend="twin")) is FirmwareTwin, "the earlier backend name still works"
    assert ObsbotPtzCameraTwin is FirmwareTwin, "the earlier class name still imports"
    assert type(make_camera(backend="real")).__name__ == "ObsbotPtzCamera"  # constructing opens nothing
    with pytest.raises(ValueError, match="backend"):
        make_camera(backend="sim")
    with pytest.raises(TypeError, match="twin-only"):
        make_camera(backend="real", initial_pose=None)


def test_every_unverified_row_says_what_is_missing():
    for spec in TINY_4K:
        assert spec.source, spec.name
        if spec.name in UNVERIFIED:
            assert spec.gap, f"{spec.name} is unverified but does not say why"
