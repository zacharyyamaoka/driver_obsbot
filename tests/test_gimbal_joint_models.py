"""A PTZ camera is two ordinary joint models plus a kinematics function to the lens pose (robot_models PEP 0013 step 2).

Zach (2026-12-10) picked the inner contract: "a plain function or callable, something going in and something coming
out". The OBSBOT's gimbal is no special ``GimbalJoints`` type any more: pan and tilt are each a joint model plugged by
axis (a robot_models ``JointModel``, a ``JOINT_MODEL`` part, or a stepped callable with robot_models'
``joint_model`` signature), :func:`~driver_obsbot.firmware_twin.lens_pose` turns the two joint angles into the optical
frame, and the optics get the firmware's ``CameraSettings`` and that pose as two ports (no ``CameraCommand``).

Expected values come from the joint physics, a rotation worked by hand and robot_models' own renderer, never from the
twin's own output.
"""

from __future__ import annotations

import math
import time
import warnings

import numpy
import pytest
from robot_models.interfaces.signatures import FreeRunning, SteppedRigidJoint, conforms, joint_model
from robot_models.joint_model import RigidJointModel
from robot_msgs.control import JointPhysics
from robot_msgs.geometry import Pose
from robot_msgs.sensor import CameraSettings

from driver_obsbot import ObsbotConfig, make_camera
from driver_obsbot.firmware_twin import (
    FrameCommand,
    GimbalJoints,
    GimbalPose,
    frame_command,
    gimbal_camera_pose,
    lens_pose,
    reset_twins,
    set_gimbal_joints,
    twin_device,
)
from driver_obsbot.optics import pinhole_model


@pytest.fixture(autouse=True)
def _fresh_twins():
    reset_twins()
    yield
    reset_twins()


def _twin(device: str):
    config = ObsbotConfig(device_path=device, mount=None, image_controls=None, warmup_frames=0, width=64, height=36,
                          rate_hz=1000.0)
    camera = make_camera(config, backend="firmware_twin")
    camera.open()
    return camera


def _stepped(name: str) -> SteppedRigidJoint:
    # WHY the loop's inertia: the firmware's deadbeat loop is tuned for 0.01 kg m^2 (LOOP_INERTIA_KG_M2), the same
    # rigid joint robot_models' RigidJointModel defaults to, so a stepped joint lands where the default one does.
    return SteppedRigidJoint(physics=JointPhysics(inertia_kg_m2=0.01), name=name)


# ---- two ordinary joint models, plugged by axis -------------------------------------------------------------------
def test_the_axes_are_plugged_one_by_one_with_no_gimbal_type():
    pan, tilt = RigidJointModel(), RigidJointModel(damping_nm_s_rad=0.001)
    with warnings.catch_warnings():
        warnings.simplefilter("error", DeprecationWarning)
        set_gimbal_joints(pan=pan, tilt=tilt, device_path="twin:by-axis")
        device = twin_device("twin:by-axis")
        assert (device.pan_joint, device.tilt_joint) == (pan, tilt)
        set_gimbal_joints(pan=RigidJointModel(), device_path="twin:by-axis")  # one axis: the other stays plugged
        assert device.tilt_joint is tilt


def test_gimbal_joints_is_deprecated_and_still_plugs_both_axes():
    pan = RigidJointModel()
    with pytest.warns(DeprecationWarning, match="GimbalJoints"):
        joints = GimbalJoints(pan=pan)
    with pytest.warns(DeprecationWarning, match="GimbalJoints"):
        set_gimbal_joints(joints, "twin:old")
    device = twin_device("twin:old")
    assert device.pan_joint is pan and isinstance(device.tilt_joint, RigidJointModel)


def test_a_stepped_callable_with_the_joint_model_signature_is_an_axis():
    pan = _stepped("pan")
    assert conforms(type(pan), joint_model)
    camera = _twin("twin:stepped")
    try:
        set_gimbal_joints(pan=pan, tilt=_stepped("tilt"), device_path="twin:stepped")
        camera.move_to(pan_deg=12.0, tilt_deg=-6.0)
        time.sleep(0.2)  # 12 deg at 120 deg/s: 0.1 s
        camera.read()
        device = twin_device("twin:stepped")
        pose = device.pose
        pan_state, tilt_state = device.gimbal_state()
    finally:
        camera.close()
    assert pan.model.position_rad == pytest.approx(math.radians(12.0))
    assert (pose.pan_deg, pose.tilt_deg) == (pytest.approx(12.0), pytest.approx(-6.0))
    assert pan_state.name == ("pan",) and math.degrees(tilt_state.position[0]) == pytest.approx(-6.0)


def test_a_stepped_axis_that_friction_holds_does_not_move():
    held = SteppedRigidJoint(physics=JointPhysics(inertia_kg_m2=0.01, coulomb_nm=1e9), name="pan")
    camera = _twin("twin:stepped-stuck")
    try:
        set_gimbal_joints(pan=held, device_path="twin:stepped-stuck")
        assert camera.move_to(pan_deg=20.0).pan_deg == 20.0  # the firmware took the command
        time.sleep(0.2)
        camera.read()
        assert twin_device("twin:stepped-stuck").pose.pan_deg == 0.0
    finally:
        camera.close()


def test_placing_the_twin_places_a_stepped_axis_at_rest():
    pan = _stepped("pan")
    set_gimbal_joints(pan=pan, device_path="twin:stepped-placed")
    device = twin_device("twin:stepped-placed")
    device.pose = GimbalPose(30.0, -10.0, 40.0)
    assert pan.model.position_rad == pytest.approx(math.radians(30.0)) and pan.model.velocity_rad_s == 0.0
    assert device.pose.pan_deg == pytest.approx(30.0) and device.zoom == 40.0


def test_what_is_no_joint_model_is_refused_by_axis():
    with pytest.raises(TypeError, match="pan.*joint_model"):
        set_gimbal_joints(pan=lambda command: command, device_path="twin:refuse")
    with pytest.raises(TypeError, match="tilt"):
        set_gimbal_joints(tilt=object(), device_path="twin:refuse")


def test_a_free_running_joint_is_refused_with_the_reason():
    """The gimbal's position loop is the firmware's, closed every tick; a joint on its own clock cannot be ticked."""
    with pytest.raises(TypeError, match="free-running"):
        set_gimbal_joints(pan=FreeRunning(_stepped("pan"), dt_s=0.001), device_path="twin:free")


# ---- the picture follows a gimbal of stepped joints ---------------------------------------------------------------
def test_the_picture_follows_a_stepped_gimbal_as_it_follows_the_default_one():
    frames = {}
    for label, plug in (("default", False), ("stepped", True)):
        camera = _twin(f"twin:follow-{label}")
        try:
            if plug:
                set_gimbal_joints(pan=_stepped("pan"), tilt=_stepped("tilt"), device_path=f"twin:follow-{label}")
            home = camera.read().pixels
            camera.move_to(pan_deg=20.0, tilt_deg=10.0)
            time.sleep(0.3)  # 20 deg at 120 deg/s: 0.17 s
            frames[label] = (home, camera.read().pixels)
        finally:
            camera.close()
    assert not numpy.array_equal(frames["stepped"][0], frames["stepped"][1]), "the turned gimbal shows another view"
    assert numpy.array_equal(frames["stepped"][1], frames["default"][1])


# ---- the kinematics: two joint angles to the lens pose ------------------------------------------------------------
def test_lens_pose_pans_about_the_optical_y_axis_then_tilts_about_the_turned_x():
    home = Pose.from_matrix(numpy.eye(4))
    panned = lens_pose(home, math.radians(90.0), 0.0).to_matrix()
    # optical frame: x right, y down, z forward. Pan +90 deg aims right: the lens now looks along home +x.
    assert numpy.allclose(panned[:3, 2], [1.0, 0.0, 0.0], atol=1e-12)
    tilted = lens_pose(home, 0.0, math.radians(90.0)).to_matrix()
    # tilt +90 deg aims up: the lens looks along home -y (y is down).
    assert numpy.allclose(tilted[:3, 2], [0.0, -1.0, 0.0], atol=1e-12)
    assert lens_pose(None, 0.3, 0.2) is None
    by_degrees = gimbal_camera_pose(home, GimbalPose(25.0, -5.0, 0.0)).to_matrix()
    assert numpy.allclose(by_degrees, lens_pose(home, math.radians(25.0), math.radians(-5.0)).to_matrix())


# ---- the optics: settings and pose, two ports ---------------------------------------------------------------------
def test_the_optics_get_settings_and_pose_as_two_ports_without_camera_command():
    command = frame_command(twin_device("twin:ports").firmware, pinhole_model(64, 36),
                            twin_device("twin:ports").scene, GimbalPose(10.0, 0.0, 0.0))
    assert isinstance(command, FrameCommand) and len(command) == 2
    settings, pose = command
    assert isinstance(settings, CameraSettings) and isinstance(pose, Pose)
    with warnings.catch_warnings():
        warnings.simplefilter("error", DeprecationWarning)  # a CameraCommand anywhere on the path would raise
        camera = _twin("twin:ports")
        try:
            camera.read()
        finally:
            camera.close()
    last = twin_device("twin:ports").last_camera_command
    assert isinstance(last.settings, CameraSettings) and (last.pose is None or isinstance(last.pose, Pose))
