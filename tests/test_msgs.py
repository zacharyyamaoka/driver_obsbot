"""D1's type half: robot_msgs <-> the OBSBOT's vendor types (V4L2 controls, the driver's CameraFrame) and back.

The camera/rgb contract (robot_models ``CAMERA_RGB``) says: settings are robot_msgs ``CameraSettings``, a read is a
robot_msgs ``Image``. The unit rules come from robot_msgs' own docstring (exposure_time in s; V4L2
exposure_time_absolute is 100 us) and the V4L2 auto_exposure menu (1 manual, 3 aperture priority).
"""

from __future__ import annotations

import pytest

numpy = pytest.importorskip("numpy")

from robot_msgs.sensor import CameraSettings, Image  # noqa: E402

from driver_obsbot.firmware_twin import power_up  # noqa: E402
from driver_obsbot.msgs import (  # noqa: E402
    CONTRACT_KEY,
    controls_from_settings,
    frame_from_image,
    image_from_frame,
    settings_from_controls,
)
from driver_obsbot.types import CameraFrame, PtzState  # noqa: E402


def test_the_contract_is_robot_models_camera_rgb():
    interfaces = pytest.importorskip("robot_models.interfaces")
    contract = interfaces.CONTRACTS[CONTRACT_KEY]
    assert contract.settings_type is CameraSettings and contract.read_type is Image


def test_settings_from_the_power_up_firmware():
    settings = settings_from_controls(dict(power_up().values), frame_rate=30.0)
    assert settings.auto_exposure is True and settings.auto_white_balance is True
    assert settings.exposure_time == pytest.approx(330 * 100e-6)
    assert settings.white_balance == 5000 and settings.focus == 0 and settings.frame_rate == 30.0
    assert settings.gain is None, "device gain 1..48 has no measured dB scale: it rides in meta, not as dB"
    assert settings.header.meta["v4l2.gain"] == "1"
    assert settings.header.meta["v4l2.brightness"] == "50"


def test_controls_round_trip_through_camera_settings():
    controls = {"auto_exposure": 1, "exposure_time_absolute": 157, "white_balance_automatic": 0,
                "white_balance_temperature_k": 4300, "focus_automatic_continuous": 0, "focus_absolute": 12}
    assert controls_from_settings(settings_from_controls(controls)) == controls


def test_unset_settings_write_nothing():
    assert controls_from_settings(CameraSettings()) == {}
    assert controls_from_settings(CameraSettings(auto_exposure=True)) == {"auto_exposure": 3}


def test_a_frame_becomes_a_bgr8_image_and_comes_back():
    pixels = numpy.zeros((4, 6, 3), dtype=numpy.uint8)
    pixels[0, 0] = (1, 2, 3)
    frame = CameraFrame(pixels=pixels, width=6, height=4, sample_time_s=12.5, pixel_format="MJPG",
                        ptz=PtzState(pan_deg=10.0, tilt_deg=-4.0, zoom=20))
    image = image_from_frame(frame, frame_id="obsbot")
    assert image.encoding == "bgr8" and image.height == 4 and image.width == 6
    assert image.header.stamp == 12.5 and image.header.frame_id == "obsbot"
    assert image.header.meta["clock"] == "monotonic" and image.header.meta["ptz.pan_deg"] == "10.0"
    again = frame_from_image(image)
    assert again.width == 6 and again.ptz == frame.ptz and again.sample_time_s == 12.5
    assert numpy.array_equal(again.pixels, pixels)
