"""The firmware twin over robot_models' physics (PEP 0008: "a twin copies software, a model approximates physics").

The twin keeps what runs on the camera (the control table, the gimbal's slewing position loop, the digital zoom crop,
the exposure it integrates with); the optics are a robot_models PinholeCameraModel (``model=``), what is in front of
the lens a robot_models Scene (``scene=``), and the gimbal's pan and tilt axes robot_models JointModels. Each test here
proves one plug is really in the loop: change the model and the twin's output changes the way the physics says.

Expected numbers come from the measured lens (families.OBSBOT: f = 790.7 px at 1280 wide, x(1 + 0.02883 zoom)), the
rigid-joint equations and the scene's geometry, never from the twin's own output.
"""

from __future__ import annotations

import math
import time

import numpy
import pytest
from robot_models.joint_model import JointModel, JointMotion, RigidJoint, RigidJointModel, step_rigid_joint
from robot_models.sensors.camera_model import IdealScene, PinholeCameraModel

from driver_obsbot import ObsbotConfig, make_camera
from driver_obsbot.firmware_twin import (
    GimbalJoints,
    GimbalPose,
    gimbal_camera_pose,
    position_loop_torque,
    reset_twins,
    set_gimbal_joints,
    set_model,
    set_scene,
    twin_device,
)
from driver_obsbot.optics import pinhole_model, zoomed
from driver_obsbot.types import PtzState


@pytest.fixture(autouse=True)
def _fresh_twins():
    reset_twins()
    yield
    reset_twins()


def _twin(device: str, **overrides):
    values = {"device_path": device, "mount": None, "image_controls": None, "warmup_frames": 0, "width": 64,
              "height": 36, "rate_hz": 1000.0}
    plugs = {name: overrides.pop(name) for name in ("model", "scene", "initial_pose") if name in overrides}
    values.update(overrides)
    camera = make_camera(ObsbotConfig(**values), backend="firmware_twin", **plugs)
    camera.open()
    return camera


# ---- the defaults are robot_models' models ----------------------------------------------------------------------
def test_the_default_plugs_are_robot_models_models():
    camera = _twin("twin:defaults")
    try:
        device = twin_device("twin:defaults")
        assert isinstance(device.scene, IdealScene)
        assert isinstance(device.joints.pan, RigidJointModel) and isinstance(device.joints.tilt, JointModel)
        optics = camera.camera_model
        assert isinstance(optics, PinholeCameraModel)
        assert optics.fx == pytest.approx(790.7 * 64 / 1280) and (optics.width, optics.height) == (64, 36)
    finally:
        camera.close()


def test_the_measured_lens_feeds_robot_models_pinhole_and_the_zoom_scales_it():
    lens = pinhole_model(1280, 720)
    assert (lens.fx, lens.fy, lens.cx, lens.cy) == (790.7, 790.7, 640.0, 360.0)
    at_fifty = zoomed(lens, 50)
    assert at_fifty.fx == pytest.approx(790.7 * (1 + 0.02883 * 50)) and (at_fifty.cx, at_fifty.cy) == (640.0, 360.0)


def test_the_plugs_refuse_what_is_not_a_robot_models_model():
    with pytest.raises(TypeError, match="Scene"):
        set_scene(object(), "twin:refuse")
    with pytest.raises(TypeError, match="PinholeCameraModel"):
        set_model(object(), "twin:refuse")
    with pytest.raises(TypeError, match="JointModel"):
        set_gimbal_joints(GimbalJoints(pan=object()), "twin:refuse")


# ---- the gimbal: the firmware's loop pushes torque into robot_models joints ---------------------------------------
def test_the_position_loop_lands_a_rigid_axis_on_its_setpoint():
    joint, motion = RigidJoint(inertia_kg_m2=0.01), JointMotion(position_rad=0.1, velocity_rad_s=-0.4)
    torque = position_loop_torque(motion.position_rad, motion.velocity_rad_s, 0.3, 0.02, inertia_kg_m2=0.01)
    landed = step_rigid_joint(joint, motion, torque, 0.02)
    assert landed.position_rad == pytest.approx(0.3)
    assert position_loop_torque(0.0, 0.0, 1.0, 0.0) == 0.0


def test_the_gimbal_reaches_its_target_through_the_joint_models():
    camera = _twin("twin:reach")
    try:
        camera.move_to(pan_deg=12.0, tilt_deg=-6.0)
        time.sleep(0.2)  # 12 deg at 120 deg/s: 0.1 s
        camera.read()
        pose = twin_device("twin:reach").pose
        assert (pose.pan_deg, pose.tilt_deg) == (pytest.approx(12.0), pytest.approx(-6.0))
    finally:
        camera.close()


def test_a_joint_that_friction_holds_does_not_move_though_the_firmware_commands_it():
    """The joint model is in the loop: a Coulomb level above anything the loop pushes keeps the axis still, while the
    firmware's commanded pose (what ptz reads back) is the new one."""

    camera = _twin("twin:stuck")
    try:
        set_gimbal_joints(GimbalJoints(pan=RigidJointModel(coulomb_nm=1e9), tilt=RigidJointModel()), "twin:stuck")
        assert camera.move_to(pan_deg=20.0).pan_deg == 20.0
        time.sleep(0.2)
        camera.read()
        assert twin_device("twin:stuck").pose.pan_deg == 0.0
    finally:
        camera.close()


def test_placing_the_twin_sets_the_joints_at_rest():
    device = twin_device("twin:placed")
    device.pose = GimbalPose(30.0, -10.0, 40.0)
    assert math.degrees(device.joints.pan.position_rad) == pytest.approx(30.0)
    assert device.joints.tilt.velocity_rad_s == 0.0 and device.zoom == 40.0


# ---- the optics and the scene -------------------------------------------------------------------------------------
def test_pan_turns_the_optical_frame_right_and_tilt_up():
    from robot_msgs.geometry import Pose

    turned = gimbal_camera_pose(Pose.identity(), GimbalPose(90.0, 0.0, 0.0)).to_matrix()
    assert numpy.allclose(turned[:3, 2], [1.0, 0.0, 0.0])  # forward (z) now points along the old x (right)
    raised = gimbal_camera_pose(Pose.identity(), GimbalPose(0.0, 90.0, 0.0)).to_matrix()
    assert numpy.allclose(raised[:3, 2], [0.0, -1.0, 0.0])  # forward now points along -y (up, y is down)
    assert gimbal_camera_pose(None, GimbalPose(10.0, 0.0, 0.0)) is None


def _frame_at(device: str, pan_deg: float, tilt_deg: float = 0.0) -> numpy.ndarray:
    camera = _twin(device, initial_pose=PtzState(pan_deg=pan_deg, tilt_deg=tilt_deg, zoom=0))
    try:
        return camera.read().pixels[..., 1]
    finally:
        camera.close()


def _card_level(home_row: float, home_col: float) -> int:
    """IdealScene's ramp where the home view draws a point of the card, (row + col) / (height + width) repeating every
    1, at auto exposure's full scale; independent of the twin (the 64x36 frame: height + width = 100)."""
    return int(math.floor(math.fmod((home_row + home_col) / 100.0, 1.0) * 255.0 + 0.5))


def test_at_home_the_twin_reads_robot_models_ramp_and_a_pan_changes_the_picture():
    """The default card is world-fixed (robot_models 0.7.0): at pan = tilt = 0 the frame is IdealScene's ramp, byte for
    byte, and at pan 40 deg it is a different frame. WHY rewritten (2026-12-10): this test asserted the card stayed fixed
    to the lens at pan 40, the regression from the old TiledScene that robot_models 0.7.0 removed on purpose."""

    rows, cols = numpy.mgrid[0:36, 0:64]
    expected_home = numpy.floor((rows + cols) / 100.0 * 255.0 + 0.5).astype(numpy.uint8)
    assert numpy.array_equal(_frame_at("twin:card-home", 0.0), expected_home)
    assert not numpy.array_equal(_frame_at("twin:card-panned", 40.0), expected_home)


@pytest.mark.parametrize("pan_deg, tilt_deg", [(10.0, 0.0), (-25.0, 0.0), (0.0, 8.0), (15.0, -12.0)])
def test_turning_the_gimbal_shifts_the_default_picture_by_the_lens_geometry(pan_deg, tilt_deg):
    """The default twin's picture follows the gimbal (it did with the old TiledScene, then regressed while the card
    was fixed to the lens). The optical axis (pixel cx, cy = 32, 18) of a camera panned right by pan and tilted up by
    tilt meets the card plane at x = d tan(pan), y = -d tan(tilt) / cos(pan): where the home view draws that point, at
    fx = fy = 790.7 * 64 / 1280, is the level the centre pixel must read."""

    focal = 790.7 * 64 / 1280
    pan, tilt = math.radians(pan_deg), math.radians(tilt_deg)
    home_col = 32.0 + focal * math.tan(pan)
    home_row = 18.0 - focal * math.tan(tilt) / math.cos(pan)
    frame = _frame_at(f"twin:turn{pan_deg}/{tilt_deg}", pan_deg, tilt_deg)
    assert abs(int(frame[18, 32]) - _card_level(home_row, home_col)) <= 1
    assert frame[18, 32] != _card_level(18.0, 32.0)  # and it is not the home picture's centre


def test_manual_exposure_scales_the_pixels_through_the_models_response():
    camera = _twin("twin:exposure")
    try:
        auto = camera.read().pixels.astype(float)
        camera.conf_set("auto_exposure", 1)
        camera.conf_set("exposure_time_absolute", 20)  # 2 ms: half of the 4 ms that reads full scale
        manual = camera.read().pixels.astype(float)
    finally:
        camera.close()
    assert manual.mean() == pytest.approx(auto.mean() / 2.0, abs=1.0)


WORLD = """
<mujoco>
  <worldbody>
    <camera name="obsbot" pos="0 0 0" xyaxes="1 0 0 0 0 1"/>
    <geom name="red" type="box" pos="1 2 0" size="0.4 0.1 0.4" rgba="1 0 0 1"/>
    <geom name="blue" type="box" pos="-1 2 0" size="0.4 0.1 0.4" rgba="0 0 1 1"/>
  </worldbody>
</mujoco>
"""


def test_a_mujoco_scene_is_aimed_by_the_gimbal():
    """The MJCF camera looks along world +y (x right = world +x): the red box is 26.6 deg right, the blue one 26.6 deg
    left. Panned 40 deg right, the red box sits near the centre and the blue one is out of the 78 deg field."""

    mujoco_world = pytest.importorskip("robot_models.mujoco_world")
    world = mujoco_world.MujocoWorld.from_xml(WORLD)
    camera = _twin("twin:world", scene=mujoco_world.MujocoScene(world, "obsbot"))
    try:
        ahead = camera.read().pixels
        assert ahead[18, 48, 2] == 255 and ahead[18, 16, 0] == 255, "red on the right, blue on the left (BGR)"
        camera.move_to(pan_deg=40.0)
        time.sleep(0.5)  # 40 deg at 120 deg/s: 0.33 s
        panned = camera.read().pixels
    finally:
        camera.close()
    assert panned[18, 22, 2] == 255, "the red box is near the centre (13 deg left of it)"
    assert not (panned[..., 0] == 255).any(), "the blue box left the picture"
