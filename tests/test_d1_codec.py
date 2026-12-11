"""D1: driver_obsbot.codec round-trips robot_msgs <-> the OBSBOT's vendor shapes exactly, and refuses what it would lose.

Property-style: many varied messages (not only the codec's own samples), each must come back equal under robot_drivers'
``same_message`` rule (a local copy: this public package's tests need no private dependency); values outside the V4L2 control table (controls.TINY_4K) and encodings the camera's lossy wire
formats cannot carry are a ValueError; units at the vendor edge are V4L2's (100 us exposure counts, K, focus steps).
"""

from __future__ import annotations

import dataclasses
import itertools
from collections.abc import Mapping

import numpy as np
import pytest
from robot_msgs.sensor import CameraInfo, CameraSettings, Image
from robot_msgs.std import Header

from driver_obsbot.codec import from_vendor, samples, to_vendor
from driver_obsbot.controls import BY_NAME
from driver_obsbot.optics import at_size, pinhole_model, zoomed
from driver_obsbot.types import CameraFrame


# robot_drivers' CAMERA_RGB standard message set (robot_drivers standard_messages), spelled out here
CAMERA_RGB_MESSAGES = (Image, CameraSettings, CameraInfo)


def same_message(a, b) -> bool:
    """Field-by-field equality with NaN equal to NaN in the same slot (the same rule as robot_drivers'
    ladder.same_message: header skipped, rtol 1e-9; kept local so this public package's tests need no private dependency)."""

    if dataclasses.is_dataclass(a) and dataclasses.is_dataclass(b):
        return type(a) is type(b) and all(same_message(getattr(a, f.name), getattr(b, f.name))
                                          for f in dataclasses.fields(a) if f.name != "header")
    if isinstance(a, Mapping) and isinstance(b, Mapping):
        return a.keys() == b.keys() and all(same_message(a[k], b[k]) for k in a)
    if isinstance(a, str) or isinstance(b, str) or a is None or b is None:
        return a == b
    if isinstance(a, (tuple, list)) and isinstance(b, (tuple, list)) and not _numeric(a) and not _numeric(b):
        return len(a) == len(b) and all(same_message(x, y) for x, y in zip(a, b))
    try:
        x, y = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    except (TypeError, ValueError):
        return a == b
    return x.shape == y.shape and bool(np.allclose(x, y, rtol=1e-9, atol=1e-12, equal_nan=True))


def _numeric(values) -> bool:
    return all(isinstance(v, (int, float, np.number)) for v in values)


def round_trip(message):
    return from_vendor(to_vendor(message), type(message))


def test_the_codecs_own_samples_round_trip_and_cover_camera_rgb():
    own = samples()
    assert [sample for sample in own if not same_message(round_trip(sample), sample)] == []
    assert {type(sample) for sample in own} >= set(CAMERA_RGB_MESSAGES)


def test_the_codec_module_imports_without_robot_drivers():
    import importlib.util

    if importlib.util.find_spec("robot_drivers") is not None:
        pytest.skip("robot_drivers is installed here: this checks the public install")
    import driver_obsbot.codec as module

    with pytest.raises(ModuleNotFoundError, match="robot_drivers"):
        module.CODEC  # noqa: B018  WHY: only the registry's MessageCodec needs robot_drivers


# --- Image --------------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("height,width,seed", [(1, 1, 0), (6, 8, 1), (36, 64, 2), (9, 16, 3), (120, 4, 4)])
def test_bgr8_frames_of_any_size_and_content_round_trip(height, width, seed):
    pixels = np.random.default_rng(seed).integers(0, 256, size=(height, width, 3), dtype=np.uint8)
    image = Image(data=pixels, encoding="bgr8")
    vendor = to_vendor(image)
    assert isinstance(vendor, CameraFrame) and vendor.pixels.shape == (height, width, 3)
    assert same_message(round_trip(image), image)


@pytest.mark.parametrize("encoding,shape,dtype", [("rgb8", (4, 4, 3), np.uint8), ("mono8", (4, 4), np.uint8),
                                                  ("bgra8", (4, 4, 4), np.uint8), ("16UC1", (4, 4), np.uint16),
                                                  ("32FC1", (4, 4), np.float32)])
def test_encodings_other_than_the_decoded_bgr8_are_refused(encoding, shape, dtype):
    with pytest.raises(ValueError, match="bgr8"):
        to_vendor(Image(data=np.zeros(shape, dtype=dtype), encoding=encoding))


# --- CameraSettings -----------------------------------------------------------------------------------------------

EXPOSURES_S = (0.0001, 0.0005, 0.008, 0.0333, 0.25)  # 1, 5, 80, 333, 2500 counts: both ends of 1..2500
WHITE_BALANCES_K = (2800.0, 4321.0, 6500.0)
FOCUSES = (0.0, 47.0, 100.0)
RATES_HZ = (None, 1.0, 30.0, 60.0)


@pytest.mark.parametrize("exposure,white_balance,focus,rate",
                         list(itertools.product(EXPOSURES_S, WHITE_BALANCES_K, FOCUSES, RATES_HZ)))
def test_manual_settings_round_trip(exposure, white_balance, focus, rate):
    settings = CameraSettings(auto_exposure=False, exposure_time=exposure, auto_white_balance=False,
                              white_balance=white_balance, focus=focus, frame_rate=rate,
                              header=Header(meta={"v4l2.focus_automatic_continuous": "0"}))
    assert same_message(round_trip(settings), settings)


@pytest.mark.parametrize("auto_exposure,auto_white_balance",
                         list(itertools.product((None, True, False), (None, True, False))))
def test_partial_and_automatic_settings_round_trip(auto_exposure, auto_white_balance):
    settings = CameraSettings(auto_exposure=auto_exposure, auto_white_balance=auto_white_balance)
    assert same_message(round_trip(settings), settings)


def test_units_at_the_vendor_edge_are_v4l2s():
    vendor = to_vendor(CameraSettings(auto_exposure=False, exposure_time=0.008, white_balance=4500.0, focus=30.0,
                                      frame_rate=30.0))
    assert vendor["controls"]["exposure_time_absolute"] == 80  # 8 ms in 100-us counts
    assert vendor["controls"]["auto_exposure"] == 1  # the Tiny 4K's menu: 1 Manual Mode
    assert vendor["controls"]["white_balance_temperature_k"] == 4500  # K
    assert vendor["controls"]["focus_absolute"] == 30
    assert vendor["timeperframe"] == (1, 30)  # V4L2's frame interval, s per frame
    assert from_vendor({"controls": {"exposure_time_absolute": 2500}, "timeperframe": None},
                       CameraSettings).exposure_time == pytest.approx(0.25, rel=1e-12)


EXPOSURE = BY_NAME["exposure_time_absolute"]
WHITE_BALANCE = BY_NAME["white_balance_temperature_k"]
FOCUS = BY_NAME["focus_absolute"]


@pytest.mark.parametrize("settings", [
    CameraSettings(exposure_time=(EXPOSURE.maximum + 1) * 100e-6),          # 2501 counts > 2500
    CameraSettings(white_balance=float(WHITE_BALANCE.minimum - 1)),          # 2799 K < 2800
    CameraSettings(white_balance=float(WHITE_BALANCE.maximum + 100)),        # 6600 K > 6500
    CameraSettings(focus=float(FOCUS.maximum + 1)),                          # 101 > 100
], ids=["exposure-over-2500", "wb-under-2800", "wb-over-6500", "focus-over-100"])
def test_values_outside_the_control_table_are_refused(settings):
    with pytest.raises(ValueError, match="outside the control's range"):
        to_vendor(settings)


@pytest.mark.parametrize("settings,match", [
    (CameraSettings(exposure_time=0.00805), "whole number"),  # 80.5 counts
    (CameraSettings(white_balance=4500.4), "whole number"),
    (CameraSettings(focus=12.5), "whole number"),
    (CameraSettings(frame_rate=7.5), "whole number"),          # OpenCV writes timeperframe 1/(u32)fps
    (CameraSettings(gain=6.0), "gain"),
    (CameraSettings(gamma=2.2), "gamma"),
])
def test_what_the_camera_would_round_or_cannot_hold_is_refused(settings, match):
    with pytest.raises(ValueError, match=match):
        to_vendor(settings)


@pytest.mark.parametrize("controls,match", [
    ({"auto_exposure": 2}, "menu"),  # 0..3 spans it, the Tiny 4K lists 1 and 3 only
    ({"auto_exposure": 4}, "outside"),
    ({"exposure_time_absolute": 0}, "outside"),
    ({"exposure_time_absolute": 80.5}, "integers"),
    ({"no_such_control": 1}, "not a Tiny 4K"),
])
def test_vendor_values_off_the_table_are_refused_on_the_way_back(controls, match):
    with pytest.raises(ValueError, match=match):
        from_vendor({"controls": controls, "timeperframe": None}, CameraSettings)


# --- CameraInfo ---------------------------------------------------------------------------------------------------


@pytest.mark.parametrize("width,height,zoom", [(1920, 1080, 0.0), (1280, 720, 37.0), (64, 36, 100.0),
                                               (3840, 2160, 12.5), (640, 480, 0.0)])
def test_the_measured_lens_at_any_size_and_zoom_round_trips(width, height, zoom):
    info = zoomed(at_size(pinhole_model(1920, 1080), width, height), zoom).camera_info(frame_id="obsbot_optical")
    assert same_message(round_trip(info), info)


@pytest.mark.parametrize("d", [[0.1, -0.2, 0.001, 0.002, 0.05], [-0.31, 0.0, 0.0, 0.0, 0.0], [1e-6, 0, 0, 0, 0]])
def test_plumb_bob_distortion_round_trips(d):
    info = CameraInfo.from_intrinsics(fx=900.0, fy=901.5, cx=640.3, cy=359.7, width=1280, height=720, d=d)
    assert same_message(round_trip(info), info)


BASE = pinhole_model(1280, 720).camera_info()


@pytest.mark.parametrize("info,match", [
    (BASE.replace(distortion_model="equidistant"), "plumb_bob"),
    (BASE.replace(d=np.array([0.1, 0.2, 0.0, 0.0])), "coefficients"),
    (BASE.replace(d=np.zeros(5)), "five zeros"),
    (BASE.replace(d=np.array([0.1, 0.0, 0.0, 0.0, 0.0, 0.3, 0.0, 0.0])), "coefficients"),
    (BASE.replace(k=np.array([[790.7, 2.0, 640.0], [0.0, 790.7, 360.0], [0.0, 0.0, 1.0]]),
                  p=np.array([[790.7, 2.0, 640.0, 0.0], [0.0, 790.7, 360.0, 0.0], [0.0, 0.0, 1.0, 0.0]])), "skew"),
    (BASE.replace(r=np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])), "rectification"),
    (BASE.replace(p=np.hstack([BASE.k, np.array([[10.0], [0.0], [0.0]])])), "projection"),
], ids=["fisheye", "four-coeffs", "five-zeros", "eight-coeffs", "skew", "rectified", "stereo-p"])
def test_optics_the_pinhole_cannot_hold_are_refused(info, match):
    with pytest.raises(ValueError, match=match):
        to_vendor(info)


def test_unknown_message_types_are_refused():
    with pytest.raises(ValueError):
        to_vendor(Header())
    with pytest.raises(ValueError):
        from_vendor({}, Header)
