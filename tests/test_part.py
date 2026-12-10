"""ObsbotPart: the OBSBOT behind robot_models' CAMERA_RGB outside, beyond what the shared rulers check.

The rulers (test_driver_rulers.py) hold the contract. These hold this camera's own rules at the outside: a configure the
camera would change (clamp, step, inactive under its automatic master) is refused before anything is written; reset
writes back the settings the part opened with and never moves the gimbal; camera_info follows the digital zoom.
Expected values come from controls.TINY_4K and the measured lens (families.OBSBOT), not from the twin.
"""

from __future__ import annotations

import numpy
import pytest
from robot_msgs.sensor import CameraSettings

from driver_obsbot import ObsbotConfig
from driver_obsbot.firmware_twin import reset_twins
from driver_obsbot.part import ObsbotPart


@pytest.fixture
def part():
    reset_twins()
    camera = ObsbotPart("obsbot", config=ObsbotConfig(device_path="twin:part", width=64, height=36, rate_hz=1000.0,
                                                      mount=None, image_controls=None, warmup_frames=0))
    yield camera
    camera.close()
    reset_twins()


def test_a_value_the_camera_would_clamp_is_refused_and_nothing_changes(part):
    before = part.settings()
    with pytest.raises(ValueError, match="would be held as 2500"):
        part.configure(CameraSettings(auto_exposure=False, exposure_time=1.0))  # 10000 counts; the range is 1..2500
    assert part.settings().auto_exposure == before.auto_exposure is True, "the master was not written either"


def test_a_control_inactive_under_its_master_is_refused(part):
    with pytest.raises(ValueError, match="inactive while auto_exposure=3"):
        part.configure(CameraSettings(exposure_time=0.02))


def test_the_same_configure_with_the_master_off_reads_back_as_set(part):
    back = part.configure(CameraSettings(auto_exposure=False, exposure_time=0.02))
    assert back.auto_exposure is False and back.exposure_time == pytest.approx(0.02)
    assert part.camera.conf_get("exposure_time_absolute") == 200


def test_frame_rate_is_the_stream_mode_and_is_refused(part):
    with pytest.raises(ValueError, match="frame_rate is the stream mode"):
        part.configure(CameraSettings(frame_rate=15.0))


def test_reset_writes_back_the_opening_settings_and_leaves_the_gimbal(part):
    opened = part.settings()
    part.camera.move_to(pan_deg=10.0)
    part.configure(CameraSettings(auto_exposure=False, exposure_time=0.02, auto_white_balance=False, white_balance=4300))
    assert part.run("reset").ok
    after = part.settings()
    assert (after.auto_exposure, after.auto_white_balance, after.exposure_time, after.white_balance) == (
        opened.auto_exposure, opened.auto_white_balance, opened.exposure_time, opened.white_balance)
    assert part.camera.ptz.pan_deg == 10.0, "a camera reset does not move the gimbal"


def test_camera_info_follows_the_digital_zoom(part):
    wide = part.camera_info()
    part.camera.move_to(zoom=50)
    tele = part.camera_info()

    def focal_x(info):
        return float(numpy.asarray(info.k, dtype=float).reshape(3, 3)[0, 0])

    assert focal_x(wide) == pytest.approx(790.7 * 64 / 1280)
    assert focal_x(tele) == pytest.approx(focal_x(wide) * (1 + 0.02883 * 50))
    assert (tele.width, tele.height) == (64, 36)


def test_the_read_is_a_bgr8_image_carrying_the_pose(part):
    part.camera.move_to(pan_deg=5.0)
    image = part.read()
    assert image.encoding == "bgr8" and (image.width, image.height) == (64, 36)
    assert image.header.meta["ptz.pan_deg"] == "5.0" and image.header.frame_id == "obsbot_optical"


def test_physics_plugs_are_refused_on_the_real_camera_before_anything_opens():
    with pytest.raises(TypeError, match="firmware twin only"):
        ObsbotPart("obsbot", backend="real", scene=object())
