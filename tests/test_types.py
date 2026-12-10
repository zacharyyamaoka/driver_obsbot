"""Contract tests for the data records. No hardware, no OpenCV."""

from __future__ import annotations

import pytest

from driver_obsbot import (
    ARCSECONDS_PER_DEGREE,
    CameraFrame,
    CameraObservation,
    DeviceInfo,
    ImageControls,
    PtzLimits,
    PtzState,
)

numpy = pytest.importorskip("numpy")


def _frame(width: int = 4, height: int = 3, fill: int = 128) -> CameraFrame:
    pixels = numpy.full((height, width, 3), fill, dtype=numpy.uint8)
    return CameraFrame(
        pixels=pixels,
        width=width,
        height=height,
        sample_time_s=1.0,
        pixel_format="MJPG",
    )


def test_degrees_are_the_boundary_unit_and_arcseconds_are_internal():
    """The UVC arc-second encoding must not leak into the public records."""

    assert ARCSECONDS_PER_DEGREE == 3600.0
    # Tiny 4K reports +/-468000 arc-seconds of pan, which is +/-130 degrees.
    assert 468000 / ARCSECONDS_PER_DEGREE == 130.0
    # ...in 3600 arc-second steps, i.e. one degree.
    assert 3600 / ARCSECONDS_PER_DEGREE == 1.0


def test_ptz_limits_clamp_saturates_instead_of_raising():
    """A visual-servo loop driving into the stop must saturate, not crash."""

    limits = PtzLimits(
        pan_min_deg=-130.0, pan_max_deg=130.0, pan_step_deg=1.0,
        tilt_min_deg=-90.0, tilt_max_deg=90.0, tilt_step_deg=2.0,
        zoom_min=0, zoom_max=100,
    )
    assert limits.clamp(999.0, -999.0, 500) == (130.0, -90.0, 100)
    assert limits.clamp(-999.0, 999.0, -5) == (-130.0, 90.0, 0)
    assert limits.clamp(10.0, -20.0, 43) == (10.0, -20.0, 43)


def test_image_controls_neutral_is_the_documented_fix_for_railed_controls():
    """`neutral()` must be the driver defaults, not an opinionated look.

    A Tiny 4K was found with brightness/contrast/saturation railed at 100,
    which destroyed colour and texture for every application on the machine.
    """

    neutral = ImageControls.neutral()
    assert neutral.brightness == 50
    assert neutral.contrast == 50
    assert neutral.saturation == 50
    assert neutral.gain == 1


def test_image_controls_none_means_leave_alone():
    """`None` fields must not be written, so partial configs stay partial."""

    partial = ImageControls(brightness=70)
    written = dict(partial.as_requested_pairs())
    assert written == {"brightness": 70}


def test_image_controls_merge_overlays_only_specified_fields():
    merged = ImageControls.neutral().merged_with(ImageControls(saturation=80))
    assert merged.saturation == 80
    assert merged.brightness == 50  # untouched
    assert merged.gain == 1


def test_image_controls_booleans_become_integers_for_v4l2():
    """V4L2 carries every control as a signed int, including booleans."""

    written = dict(ImageControls(white_balance_automatic=True).as_requested_pairs())
    assert written == {"white_balance_automatic": 1}
    written_off = dict(ImageControls(white_balance_automatic=False).as_requested_pairs())
    assert written_off == {"white_balance_automatic": 0}


def test_frame_rejects_pixels_that_disagree_with_declared_geometry():
    """A silently mis-sized frame would corrupt every downstream calibration."""

    pixels = numpy.zeros((3, 4, 3), dtype=numpy.uint8)
    with pytest.raises(ValueError, match="disagrees with declared"):
        CameraFrame(pixels=pixels, width=99, height=3, sample_time_s=0.0, pixel_format="MJPG")


def test_frame_rejects_non_three_channel_pixels():
    with pytest.raises(ValueError, match=r"shape \(height, width, 3\)"):
        CameraFrame(
            pixels=numpy.zeros((3, 4), dtype=numpy.uint8),
            width=4, height=3, sample_time_s=0.0, pixel_format="MJPG",
        )


def test_frame_rgb_view_is_the_channel_reverse_of_stored_bgr():
    pixels = numpy.zeros((1, 1, 3), dtype=numpy.uint8)
    pixels[0, 0] = (10, 20, 30)  # BGR
    frame = CameraFrame(pixels=pixels, width=1, height=1, sample_time_s=0.0, pixel_format="MJPG")
    assert tuple(frame.rgb()[0, 0]) == (30, 20, 10)


def test_frame_exposure_diagnostics_detect_a_blown_out_image():
    """`clipped_fraction` is the cheap signal that image controls drifted."""

    assert _frame(fill=255).clipped_fraction == 1.0
    assert _frame(fill=0).clipped_fraction == 0.0
    assert _frame(fill=128).mean_intensity == 128.0


def test_observation_ok_requires_a_frame_and_failure_requires_a_reason():
    """Expected failure is data — but it must be *legible* data."""

    with pytest.raises(ValueError, match="requires a frame"):
        CameraObservation(status="ok")
    with pytest.raises(ValueError, match="requires a reason"):
        CameraObservation(status="error")

    good = CameraObservation(status="ok", frame=_frame())
    assert good.ok
    bad = CameraObservation(status="error", reason="unplugged")
    assert not bad.ok
    assert bad.frame is None


def test_ptz_state_rejects_non_finite_angles():
    with pytest.raises(ValueError, match="must be finite"):
        PtzState(pan_deg=float("nan"), tilt_deg=0.0, zoom=0)
    with pytest.raises(ValueError, match="must be finite"):
        PtzState(pan_deg=0.0, tilt_deg=float("inf"), zoom=0)


def test_device_info_renders_the_lsusb_style_id():
    info = DeviceInfo(
        device_path="/dev/video2",
        model_name="OBSBOT Tiny 4K: OBSBOT Tiny 4K",
        vendor_id="3564",
        product_id="fef4",
    )
    assert info.usb_id == "3564:fef4"
