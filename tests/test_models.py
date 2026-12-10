"""Camera-model registry: the EMEET PIXY beside the OBSBOT in one viewer (2026-12-03)."""

from __future__ import annotations

import math

import pytest

from driver_obsbot import discovery
from driver_obsbot.camera import ObsbotPtzCamera
from driver_obsbot.models import EMEET_PIXY, OBSBOT, model_for, model_of_device
from driver_obsbot.optics import (
    aim_offset_deg,
    field_of_view_deg,
    magnification,
    pixel_for_offset_deg,
)
from driver_obsbot.types import ImageControls
from driver_obsbot.v4l2 import ControlDescriptor
from driver_obsbot.viewer import drag_to_aim


def _fake_sysfs(tmp_path, nodes):
    root = tmp_path / "class" / "video4linux"
    root.mkdir(parents=True)
    for node_name, (card_name, vendor, product) in nodes.items():
        node = root / node_name
        (node / "device").mkdir(parents=True)
        (node / "name").write_text(card_name + "\n")
        (node / "device" / ".." / "idVendor").write_text(vendor + "\n")
        (node / "device" / ".." / "idProduct").write_text(product + "\n")
    return root


RIG = {
    "video6": ("OBSBOT Tiny 4K: OBSBOT Tiny 4K", "3564", "fef4"),
    "video14": ("Logi Webcam C920e", "046d", "08b6"),
    "video16": ("EMEET PIXY: EMEET PIXY", "328f", "00c0"),
    "video0": ("Intel(R) RealSense(TM) Depth Ca", "8086", "0b5b"),
}


def test_viewer_discovery_finds_both_ptz_cameras_and_nothing_else(tmp_path, monkeypatch):
    monkeypatch.setattr(discovery, "_SYSFS_VIDEO4LINUX", _fake_sysfs(tmp_path, RIG))
    monkeypatch.setattr(discovery, "is_capture_node", lambda path: True)

    found = discovery.find_ptz_cameras()
    assert [(c.device_path, c.model_key) for c in found] == [
        ("/dev/video6", "obsbot"), ("/dev/video16", "emeet-pixy")]


def test_obsbot_discovery_never_returns_the_pixy(tmp_path, monkeypatch):
    """The dora node and agent take the first entry as "the OBSBOT"."""

    monkeypatch.setattr(discovery, "_SYSFS_VIDEO4LINUX", _fake_sysfs(tmp_path, {
        "video2": RIG["video16"], "video6": RIG["video6"]}))
    monkeypatch.setattr(discovery, "is_capture_node", lambda path: True)

    assert [c.device_path for c in discovery.find_obsbot_cameras()] == ["/dev/video6"]


def test_model_lookup_by_vendor_name_and_device(tmp_path):
    assert model_for("328f") is EMEET_PIXY
    assert model_for("3564") is OBSBOT
    assert model_for(None, "EMEET PIXY: EMEET PIXY") is EMEET_PIXY
    assert model_for("046d", "Logi Webcam C920e") is None
    _fake_sysfs(tmp_path, RIG)
    assert model_of_device("/dev/video16", sysfs=tmp_path) is EMEET_PIXY
    assert model_of_device("/dev/video6", sysfs=tmp_path) is OBSBOT
    assert model_of_device("/dev/video99", sysfs=tmp_path) is OBSBOT  # unknown: old behaviour


def test_pixy_lens_reproduces_the_measured_pixels_per_degree():
    """2026-12-03 at 1280x720: pan 16.45 / tilt 20.0 px per degree at zoom 100,
    1.20x and 1.49x at zoom 125 and 150."""

    lens = EMEET_PIXY.lens
    x, y = pixel_for_offset_deg(5.0, -5.0, frame_width=1280, frame_height=720, zoom=100,
                                lens=lens)
    assert (x - 640) / 5.0 == pytest.approx(16.45, rel=0.02)
    assert (y - 360) / 5.0 == pytest.approx(20.0, rel=0.02)
    assert magnification(100, lens=lens) == 1.0
    assert magnification(125, lens=lens) == pytest.approx(1.20, rel=0.04)
    assert magnification(150, lens=lens) == pytest.approx(1.49, rel=0.04)
    assert magnification(50, lens=lens) == 1.0  # below the driver minimum: floored


def test_per_axis_focal_round_trips_and_swaps_on_a_quarter_turn():
    lens = EMEET_PIXY.lens
    pan, tilt = aim_offset_deg(1000, 100, frame_width=1280, frame_height=720, zoom=130,
                               lens=lens)
    assert pixel_for_offset_deg(pan, tilt, frame_width=1280, frame_height=720, zoom=130,
                                lens=lens) == pytest.approx((1000, 100))
    horizontal, vertical = field_of_view_deg(100, 1280, 720, lens=lens)
    assert horizontal == pytest.approx(2 * math.degrees(math.atan(640 / 942.5)))
    turned = lens.turned(90)
    assert (turned.focal_x_px, turned.focal_y_px) == (lens.focal_y_px, lens.focal_x_px)
    assert lens.turned(180) is lens


def test_drag_uses_each_axis_focal_length():
    """A drag of the measured pixels-per-degree moves exactly one degree on each axis."""

    pan, tilt = drag_to_aim(16.45, -20.0, shown_width=1280, frame_width=1280, zoom=100,
                            picture_follows=False, lens=EMEET_PIXY.lens)
    assert pan == pytest.approx(1.0, rel=0.01)
    assert tilt == pytest.approx(1.0, rel=0.01)


class _PixyControls:
    """The PIXY's real ranges (v4l2-ctl -L, 2026-12-03)."""

    DEFAULTS = {"brightness": 128, "contrast": 128, "saturation": 128, "gain": 0,
                "sharpness": 128, "backlight_compensation": 1, "white_balance_automatic": 1}

    def __init__(self):
        self.writes: list[tuple[str, int]] = []

    def describe(self, name):
        return ControlDescriptor(name, name, 0, 255, 1, default=self.DEFAULTS[name], flags=0)

    def set(self, name, value):
        self.writes.append((name, value))
        return value


def test_neutral_on_a_pixy_means_its_own_driver_defaults_not_the_obsbots_50s():
    camera = ObsbotPtzCamera("/dev/null", mount=None)
    camera._model = EMEET_PIXY
    camera._controls = _PixyControls()
    camera.apply_image_controls(ImageControls.neutral())
    assert dict(camera._controls.writes)["brightness"] == 128
    assert dict(camera._controls.writes)["backlight_compensation"] == 1


def test_neutral_on_an_obsbot_is_unchanged():
    camera = ObsbotPtzCamera("/dev/null", mount=None)
    camera._controls = _PixyControls()
    camera.apply_image_controls(ImageControls.neutral())
    assert dict(camera._controls.writes)["brightness"] == 50


class _ZoomSession:
    def __init__(self, ptz, limits):
        self.ptz, self.limits, self.zooms = ptz, limits, []

    def zoom(self, value):
        self.zooms.append(value)


def test_scroll_zoom_moves_a_pixy_whose_zoom_starts_at_100():
    """Regression 2026-12-03: six scroll notches on the PIXY left zoom at 100
    (a fixed 0..100 clamp plus an idle target zoom stuck at 0)."""

    from driver_obsbot.types import PtzLimits, PtzState
    from driver_obsbot.viewer import CameraView

    limits = PtzLimits(pan_min_deg=-150, pan_max_deg=150, pan_step_deg=1,
                       tilt_min_deg=-90, tilt_max_deg=90, tilt_step_deg=1,
                       zoom_min=100, zoom_max=150)
    view = CameraView.__new__(CameraView)
    view.session = _ZoomSession(PtzState(pan_deg=17, tilt_deg=9, zoom=100), limits)
    view.target_zoom, view.target_commanded_at, view.zooming = 100.0, 1.0, False
    for _ in range(6):
        view.step_zoom(+5)
    assert view.session.zooms[-1] == 115  # 6 x 5 % of the 50-step range
    for _ in range(40):
        view.step_zoom(+5)
    assert view.session.zooms[-1] == 150  # clamped to the driver's maximum
