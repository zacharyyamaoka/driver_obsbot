"""Tests that need a real OBSBOT attached. Skipped cleanly when it is not.

Split into two tiers, because the two planes have different preconditions:

* **Control tier** — needs only the camera present.  Runs even while another
  process streams video, which is the property that lets a robot steer the
  camera while a desktop application previews it.
* **Capture tier** — additionally needs the streaming interface free.  Only one
  process may stream at a time, so these skip (rather than fail) when something
  else holds it.
"""

from __future__ import annotations

import time

import pytest

from driver_obsbot import (
    ObsbotPtzCamera,
    V4l2ControlPlane,
    find_obsbot_cameras,
)

pytestmark = pytest.mark.skipif(
    not find_obsbot_cameras(), reason="no OBSBOT camera attached"
)


@pytest.fixture
def control_plane():
    with V4l2ControlPlane(find_obsbot_cameras()[0].device_path) as plane:
        yield plane


@pytest.fixture
def streaming_camera():
    """An open camera, or a skip if another process holds the stream."""

    camera = ObsbotPtzCamera(width=1280, height=720)
    try:
        camera.open()
    except RuntimeError as exc:
        pytest.skip(f"streaming interface unavailable: {exc}")
    try:
        yield camera
    finally:
        camera.close()


# ------------------------------------------------------------------- control


def test_discovery_returns_exactly_one_capture_node_per_camera():
    """The metadata sibling must not appear as a second camera."""

    paths = [camera.device_path for camera in find_obsbot_cameras()]
    assert len(paths) == len(set(paths))


def test_ptz_controls_are_writable_and_report_their_range(control_plane):
    pan = control_plane.describe("pan_absolute")
    assert pan.writable
    assert pan.minimum < 0 < pan.maximum
    assert pan.step > 0


def test_pan_write_round_trips_through_the_gimbal(control_plane):
    """Proves the control plane genuinely commands the motor, then restores it."""

    before = control_plane.get("pan_absolute")
    descriptor = control_plane.describe("pan_absolute")
    target = before + descriptor.step
    if target > descriptor.maximum:
        target = before - descriptor.step

    try:
        control_plane.set("pan_absolute", target)
        assert control_plane.get("pan_absolute") != before
    finally:
        control_plane.set("pan_absolute", before)


def test_writes_are_clamped_to_the_reported_range(control_plane):
    """A servo loop must saturate at the stop, not error out."""

    before = control_plane.get("pan_absolute")
    descriptor = control_plane.describe("pan_absolute")
    try:
        reached = control_plane.set("pan_absolute", descriptor.maximum * 10)
        assert reached <= descriptor.maximum
    finally:
        control_plane.set("pan_absolute", before)


def test_an_inactive_control_is_reported_not_silently_ignored(control_plane):
    """White-balance temperature is inactive while automatic WB is on."""

    descriptor = control_plane.describe("white_balance_temperature_k")
    if not descriptor.inactive:
        pytest.skip("automatic white balance is off on this unit")
    assert not descriptor.writable


def test_snapshot_skips_controls_this_device_does_not_expose(control_plane):
    values = control_plane.snapshot()
    assert "brightness" in values
    assert all(isinstance(value, int) for value in values.values())


# ------------------------------------------------------------------- capture


def test_open_applies_image_controls_rather_than_trusting_firmware(streaming_camera):
    """The railed-controls failure is only prevented by writing on every open."""

    controls = streaming_camera.read_image_controls()
    assert controls.brightness == 50
    assert controls.contrast == 50
    assert controls.saturation == 50


def test_captured_frame_is_owned_read_only_and_correctly_shaped(streaming_camera):
    frame = streaming_camera.read()
    assert frame.pixels.shape == (frame.height, frame.width, 3)
    assert not frame.pixels.flags.writeable, "a shared mutable buffer would race downstream"
    assert frame.sample_time_s > 0


def test_a_neutrally_configured_frame_is_not_blown_out(streaming_camera):
    """Guards the regression that motivated this package."""

    frame = streaming_camera.read()
    assert 5.0 < frame.mean_intensity < 250.0
    assert frame.clipped_fraction < 0.5


def test_move_to_returns_the_pose_actually_reached(streaming_camera):
    original = streaming_camera.ptz
    try:
        reached = streaming_camera.move_to(pan_deg=10.0, tilt_deg=5.0)
        assert abs(reached.pan_deg - 10.0) <= streaming_camera.limits.pan_step_deg
        assert abs(reached.tilt_deg - 5.0) <= streaming_camera.limits.tilt_step_deg
    finally:
        streaming_camera.move_to(pan_deg=original.pan_deg, tilt_deg=original.tilt_deg)


def test_observe_reports_failure_as_data_after_close():
    """A closed camera must not raise inside a perception loop."""

    camera = ObsbotPtzCamera()
    observation = camera.observe()
    assert observation.status == "error"
    assert observation.frame is None
    assert "not open" in observation.reason


def test_positive_pan_aims_right_measured_optically(streaming_camera):
    """The sign convention, pinned against optical ground truth.

    Regression guard for the "I go left and it goes right" bug. Raw UVC
    ``pan_absolute`` is inverted on this hardware; the API negates it. A
    rightward camera rotation makes scene content translate LEFT, so commanding
    a positive pan must produce a negative image shift in x.
    """

    cv2 = pytest.importorskip("cv2")
    numpy = pytest.importorskip("numpy")

    def settled_grey(seconds=1.6):
        latest = None
        deadline = time.perf_counter() + seconds
        while time.perf_counter() < deadline:
            observation = streaming_camera.observe()
            if observation.ok:
                latest = observation.frame
        assert latest is not None, "no frame while settling"
        return cv2.cvtColor(latest.pixels, cv2.COLOR_BGR2GRAY).astype(numpy.float32)

    original = streaming_camera.ptz
    try:
        # Keep the excursion small. Phase correlation degrades badly once the
        # shift is a large fraction of the frame: a 40 degree swing at 720p
        # moves the scene ~560 px and the peak stops being findable, which
        # silently skipped this test rather than proving anything.
        streaming_camera.move_to(pan_deg=0.0, tilt_deg=0.0)
        reference = settled_grey()

        streaming_camera.move_to(pan_deg=12.0)
        after_rightward_aim = settled_grey()

        window = cv2.createHanningWindow(
            (streaming_camera.width, streaming_camera.height), cv2.CV_32F
        )
        (shift_x, _), response = cv2.phaseCorrelate(
            reference, after_rightward_aim, window
        )

        if response < 0.02:
            pytest.skip(f"scene too featureless to correlate (response={response:.3f})")
        assert shift_x < -20.0, (
            f"aiming right must slide scene content left, got shift_x={shift_x:.1f}"
        )
    finally:
        streaming_camera.move_to(pan_deg=original.pan_deg, tilt_deg=original.tilt_deg)


def test_move_by_is_relative_to_current_aim(streaming_camera):
    original = streaming_camera.ptz
    try:
        streaming_camera.move_to(pan_deg=0.0)
        nudged = streaming_camera.move_by(pan_deg=15.0)
        assert abs(nudged.pan_deg - 15.0) <= streaming_camera.limits.pan_step_deg
        nudged_again = streaming_camera.move_by(pan_deg=-15.0)
        assert abs(nudged_again.pan_deg) <= streaming_camera.limits.pan_step_deg
    finally:
        streaming_camera.move_to(pan_deg=original.pan_deg, tilt_deg=original.tilt_deg)


def test_menu_names_match_v4l2_ctl(control_plane):
    """Menu labels come from VIDIOC_QUERYMENU; v4l2-ctl is the independent reader."""

    import shutil
    import subprocess

    if shutil.which("v4l2-ctl") is None:
        pytest.skip("v4l2-ctl not installed")
    listing = subprocess.run(
        ["v4l2-ctl", "-d", control_plane.device_path, "-L"],
        capture_output=True, text=True, check=True,
    ).stdout

    for name, driver_key in (("auto_exposure", "auto_exposure"),
                             ("power_line_frequency", "power_line_frequency")):
        expected: dict[int, str] = {}
        lines = listing.splitlines()
        start = next(i for i, line in enumerate(lines) if line.strip().startswith(driver_key))
        for line in lines[start + 1:]:
            stripped = line.strip()
            if ":" not in stripped or not stripped.split(":", 1)[0].isdigit():
                break
            index, label = stripped.split(":", 1)
            expected[int(index)] = label.strip()
        assert control_plane.menu_items(name) == expected
