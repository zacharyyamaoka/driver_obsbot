"""The firmware twin's INNER seams: the twin pushes on robot_models physics only through robot_msgs Contracts.

Zach, 2026-12-10: "just like there is the contract between the outside world and the model there is a contract between
the driver and the physics model. That allows us to just switch in and out the model and the driver doesn't care".
robot_models PEP 0011 made the seams contracts; this driver's twin has two of them:

- the gimbal's pan and tilt axes through ``JOINT_MODEL`` (effort in: the firmware's position-loop torque; JointState out);
- the optics through ``CAMERA_MODEL`` (CameraCommand in: the exposure the firmware picked and the pose the gimbal holds;
  RgbdFrame out, which the firmware turns into the BGR bytes the camera sends).

Expected values come from the contracts and the plugged models, never from the twin's own output.
"""

from __future__ import annotations

import math
import time

import numpy
import pytest
from robot_models.interfaces.camera_model import CAMERA_MODEL, CameraModelPart
from robot_drivers.driver_rulers import DriverRulers
from robot_models.interfaces.joint_model import JOINT_MODEL, JointModelPart, joint_model_part
from robot_models.joint_model import RigidJointModel
from robot_msgs.sensor import JointState, RgbdFrame

from driver_obsbot import ObsbotConfig, make_camera
from driver_obsbot.firmware_twin import GimbalJoints, reset_twins, set_gimbal_joints, twin_device
from driver_obsbot.optics import pinhole_model, zoomed
from driver_obsbot.spec import GIMBAL_SPEC, SPEC


@pytest.fixture(autouse=True)
def _fresh_twins():
    reset_twins()
    yield
    reset_twins()


def _twin(device: str, **plugs):
    config = ObsbotConfig(device_path=device, mount=None, image_controls=None, warmup_frames=0, width=64, height=36,
                          rate_hz=1000.0)
    camera = make_camera(config, backend="firmware_twin", **plugs)
    camera.open()
    return camera


# ---- the spec declares both seams --------------------------------------------------------------------------------
def test_the_spec_declares_the_optics_seam_and_the_gimbal_spec_the_axis_seam():
    assert SPEC.inner is not None and SPEC.inner_contract is CAMERA_MODEL
    assert GIMBAL_SPEC.inner is not None and GIMBAL_SPEC.inner_contract is JOINT_MODEL
    assert isinstance(SPEC.inner(), CameraModelPart) and isinstance(GIMBAL_SPEC.inner(), JointModelPart)


# ---- the gimbal: JOINT_MODEL ---------------------------------------------------------------------------------------
def test_each_gimbal_axis_is_a_joint_model_part_named_for_its_axis():
    device = twin_device("twin:axes")
    pan, tilt = device.gimbal_axes()
    assert isinstance(pan, JointModelPart) and isinstance(tilt, JointModelPart)
    assert (pan.name, tilt.name) == ("pan", "tilt")
    assert pan.model is device.joints.pan and tilt.model is device.joints.tilt


def test_the_gimbal_reads_back_as_joint_states_where_the_pose_says():
    camera = _twin("twin:states")
    try:
        camera.move_to(pan_deg=12.0, tilt_deg=-6.0)
        time.sleep(0.2)  # 12 deg at 120 deg/s: 0.1 s
        camera.read()
        pan_state, tilt_state = twin_device("twin:states").gimbal_state()
    finally:
        camera.close()
    assert isinstance(pan_state, JointState) and isinstance(tilt_state, JointState)
    assert pan_state.name == ("pan",) and tilt_state.name == ("tilt",)
    assert math.degrees(pan_state.position[0]) == pytest.approx(12.0)
    assert math.degrees(tilt_state.position[0]) == pytest.approx(-6.0)


def test_a_plugged_joint_model_part_is_used_as_is_and_every_tick_reaches_it():
    """Switch the model in at the seam: a part built outside the twin is the axis, and the twin's loop ticks it (its
    model clock, ``header.stamp`` = ticks x period, moves; a move ends with the axis on target)."""

    pan_part = joint_model_part(RigidJointModel(damping_nm_s_rad=0.001), name="pan", period_s=0.001)
    camera = _twin("twin:plugged")
    try:
        set_gimbal_joints(GimbalJoints(pan=pan_part, tilt=RigidJointModel()), "twin:plugged")
        device = twin_device("twin:plugged")
        assert device.gimbal_axes()[0] is pan_part
        camera.move_to(pan_deg=10.0)
        time.sleep(0.2)
        camera.read()
    finally:
        camera.close()
    state = pan_part.read()
    assert state.header.stamp >= 0.1, "the firmware's loop ticked the plugged part for the move's 0.1 s and more"
    assert math.degrees(state.position[0]) == pytest.approx(10.0, abs=1e-3)


def test_axes_on_different_clocks_are_refused():
    set_gimbal_joints(GimbalJoints(pan=joint_model_part(RigidJointModel(), name="pan", period_s=0.001),
                                   tilt=joint_model_part(RigidJointModel(), name="tilt", period_s=0.002)), "twin:clocks")
    with pytest.raises(ValueError, match="period"):
        twin_device("twin:clocks").gimbal_axes()


# ---- the optics: CAMERA_MODEL --------------------------------------------------------------------------------------
def test_each_frame_is_the_camera_model_parts_frame_through_the_firmware():
    """The bytes the twin sends are the part's linear RGB float frame, flipped to BGR and quantised (round half up, in
    the frame's float32)."""

    camera = _twin("twin:frame")
    try:
        sent = camera.read().pixels
        part = twin_device("twin:frame").camera_part
        frame = part.read()
    finally:
        camera.close()
    assert isinstance(part, CameraModelPart) and isinstance(frame, RgbdFrame)
    assert frame.color.encoding == "32FC3" and frame.depth.encoding == "32FC1"
    expected = numpy.floor(frame.color.data[..., ::-1] * numpy.float32(255.0) + numpy.float32(0.5))
    assert numpy.array_equal(sent, expected.astype(numpy.uint8))


def test_the_digital_zoom_configures_the_parts_optics():
    """The zoom is the firmware's crop: it reaches the model as new optics (CameraInfo) through configure."""

    camera = _twin("twin:zoom")
    try:
        camera.move_to(zoom=50)
        time.sleep(0.5)  # 50 units at 200 /s: 0.25 s
        camera.read()
        optics = twin_device("twin:zoom").camera_part.settings()
    finally:
        camera.close()
    wanted = zoomed(pinhole_model(64, 36), 50)
    assert (optics.width, optics.height) == (64, 36)
    assert optics.k[0][0] == pytest.approx(wanted.fx) and optics.k[1][1] == pytest.approx(wanted.fy)


def test_the_exposure_the_firmware_picks_is_the_command_the_model_gets():
    camera = _twin("twin:exposure-command")
    try:
        camera.conf_set("auto_exposure", 1)
        camera.conf_set("exposure_time_absolute", 20)  # 2 ms in 100 us counts
        camera.read()
        command = twin_device("twin:exposure-command").last_camera_command
    finally:
        camera.close()
    assert command.settings.exposure_time == pytest.approx(0.002)


# ---- robot_models' shared rulers on the gimbal's seam (the optics' run in test_driver_rulers.py) -----------------
class TestObsbotGimbalInnerRulers(DriverRulers):
    """The JOINT_MODEL conformance suite on one gimbal axis as the twin builds it, and an axis that ignores its
    commands held red. WHY the outside rulers are switched off here: GIMBAL_SPEC shares SPEC's outside, which
    test_driver_rulers.py already runs; a DriverSpec has one inner seam, and this driver has two."""

    spec = GIMBAL_SPEC
    test_twin_conformance = None
    test_recorded_sessions_replay_identically = None
    test_a_doctored_recording_fails_the_replay = None
    test_a_twin_that_ignores_commands_fails_conformance = None
    test_the_twin_runs_on_the_standard_model = None  # SPEC's (the camera's standard CAMERA_MODEL), run there
    test_d4_robotdx = None  # the outside again: one part on the like_keras wire, run in test_driver_rulers.py
