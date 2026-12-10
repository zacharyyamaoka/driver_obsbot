"""The lens model against the measurements it was fitted to, and the spec sheet.

The oracle is outside the model: raw phase-correlation shifts recorded on the
hardware on 2026-11-12 (docs/Log.md), and OBSBOT's published 86 degree
diagonal field of view.
"""

from __future__ import annotations

import math

import pytest

from driver_obsbot.optics import (
    aim_offset_deg,
    field_of_view_deg,
    magnification,
    pixel_for_offset_deg,
)

#: (zoom, axis, measured image shift in px for a +4 degree command at 1280x720)
MEASURED_SHIFTS = [
    (0, "pan", -55.3),
    (0, "tilt", +53.4),
    (25, "pan", -93.3),
    (25, "tilt", +98.1),
    (50, "pan", -133.4),
    (50, "tilt", +137.7),
    (75, "pan", -171.4),
    (75, "tilt", +177.1),
    (100, "pan", -212.1),
    (100, "tilt", +215.8),
]


@pytest.mark.parametrize(("zoom", "axis", "measured_shift_px"), MEASURED_SHIFTS)
def test_model_reproduces_each_measured_shift(zoom, axis, measured_shift_px):
    pan, tilt = (4.0, 0.0) if axis == "pan" else (0.0, 4.0)
    x_px, y_px = pixel_for_offset_deg(pan, tilt, frame_width=1280, frame_height=720, zoom=zoom)
    # Aiming +4 deg moves the content that sat at that direction to the centre,
    # so the scene shifts by minus its offset from centre: aim right -> content
    # slides left (negative x); aim up -> content above slides down (positive y).
    predicted_shift_px = -(x_px - 640.0) if axis == "pan" else -(y_px - 360.0)
    assert math.copysign(1, predicted_shift_px) == math.copysign(1, measured_shift_px)
    # 4 %: pan and tilt measured at the same zoom disagree with EACH OTHER by up
    # to 5 % (93.3 vs 98.1 px at zoom 25), so one lens scale cannot fit both
    # tighter than about half that; the worst single residual is 3.5 %.
    assert abs(predicted_shift_px - measured_shift_px) <= 0.04 * abs(measured_shift_px)


def test_diagonal_field_of_view_matches_the_spec_sheet():
    horizontal, vertical = field_of_view_deg(0, 1280, 720)
    half_diagonal_px = math.hypot(640, 360)
    focal_px = 640 / math.tan(math.radians(horizontal / 2))
    diagonal = 2 * math.degrees(math.atan(half_diagonal_px / focal_px))
    assert diagonal == pytest.approx(86.0, abs=2.0)
    assert horizontal > vertical


def test_zoom_100_is_about_four_times():
    assert 3.6 <= magnification(100) <= 4.2
    assert magnification(0) == 1.0
    assert magnification(-5) == 1.0


def test_signs_follow_the_camera_convention():
    right_and_up = aim_offset_deg(1000, 100, frame_width=1280, frame_height=720, zoom=0)
    assert right_and_up[0] > 0 and right_and_up[1] > 0
    assert aim_offset_deg(640, 360, frame_width=1280, frame_height=720, zoom=40) == (0.0, 0.0)


def test_same_view_fraction_gives_same_angle_at_any_resolution():
    low = aim_offset_deg(960, 180, frame_width=1280, frame_height=720, zoom=30)
    high = aim_offset_deg(2880, 540, frame_width=3840, frame_height=2160, zoom=30)
    assert high == pytest.approx(low)


def test_pixel_and_offset_are_inverse():
    pan, tilt = aim_offset_deg(1500, 200, frame_width=1920, frame_height=1080, zoom=60)
    assert pixel_for_offset_deg(
        pan, tilt, frame_width=1920, frame_height=1080, zoom=60
    ) == pytest.approx((1500, 200))
