"""Click-to-aim on the real camera, judged by optical flow rather than the model.

At a zoom the model was NOT fitted at (40), aim at the pixel the model says sits
5 degrees right and 4 degrees up.  If the model is right, the scene must shift
by that pixel's offset from centre: left by its x offset, down by its y offset.
The shift is measured by phase correlation between frames taken before and
after the move -- an oracle that knows nothing about the lens model.

The offsets are whole multiples of the gimbal step (pan 1 degree, tilt 2
degrees) so step quantisation does not blur the check.
"""

from __future__ import annotations

import time

import pytest

from driver_obsbot import ObsbotPtzCamera, find_obsbot_cameras
from driver_obsbot.optics import aim_offset_deg, pixel_for_offset_deg

pytestmark = pytest.mark.skipif(not find_obsbot_cameras(), reason="no OBSBOT camera attached")

SETTLE_S = 2.0


def _settled_grey(camera, cv2, numpy):
    deadline = time.perf_counter() + SETTLE_S
    while time.perf_counter() < deadline:
        camera.read()
    return cv2.cvtColor(camera.read().pixels, cv2.COLOR_BGR2GRAY).astype(numpy.float32)


def test_aiming_at_a_pixel_brings_it_to_the_centre():
    cv2 = pytest.importorskip("cv2")
    numpy = pytest.importorskip("numpy")

    camera = ObsbotPtzCamera(width=1280, height=720)
    try:
        camera.open()
    except RuntimeError as exc:
        pytest.skip(f"streaming interface unavailable: {exc}")

    zoom = 40
    try:
        # WHY a stillness check: phase correlation reads anything moving in the
        # scene (a person at a desk) as camera motion. The two frames before the
        # move must agree, or the attempt is retried (a run failed 2026-11-13
        # with someone typing in view; it passed twice when re-run).
        for _attempt in range(3):
            camera.move_to(pan_deg=0.0, tilt_deg=0.0, zoom=zoom)
            before = _settled_grey(camera, cv2, numpy)
            again = _settled_grey(camera, cv2, numpy)
            window = cv2.createHanningWindow(before.shape[::-1], cv2.CV_32F)
            (still_x, still_y), _ = cv2.phaseCorrelate(before, again, window)
            if abs(still_x) <= 1.5 and abs(still_y) <= 1.5:
                break
        else:
            pytest.skip("the scene kept moving; no clean optical-flow measurement")

        target_x, target_y = pixel_for_offset_deg(
            5.0, 4.0, frame_width=1280, frame_height=720, zoom=zoom
        )
        pan_change, tilt_change = aim_offset_deg(
            target_x, target_y, frame_width=1280, frame_height=720, zoom=zoom
        )
        camera.move_by(pan_deg=pan_change, tilt_deg=tilt_change)
        after = _settled_grey(camera, cv2, numpy)
        (shift_x, shift_y), response = cv2.phaseCorrelate(before, after, window)
    finally:
        camera.center()
        camera.close()

    if response < 0.05:
        pytest.skip(f"scene too featureless for phase correlation (response {response:.3f})")

    expected_x = -(target_x - 640.0)  # content right of centre slides left onto it
    expected_y = -(target_y - 360.0)  # content above centre slides down onto it
    assert shift_x == pytest.approx(expected_x, rel=0.08), (shift_x, expected_x, response)
    assert shift_y == pytest.approx(expected_y, rel=0.08), (shift_y, expected_y, response)
