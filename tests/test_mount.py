"""The mount: picture turn and control mapping, its shared config, and the camera applying it.

No hardware.  The oracle for the control mapping is outside the code: image
shifts measured on the real camera -- hung upside down on 2026-11-13, and
upright in July (docs/Log.md, Finding 4, in API terms).
"""

from __future__ import annotations

import json
import math
import os
from itertools import permutations, product

import pytest

from driver_obsbot import camera as camera_module
from driver_obsbot.camera import PAN_SIGN, ObsbotPtzCamera
from driver_obsbot.discovery import camera_key
from driver_obsbot.mount import (
    IDENTITY,
    CameraMount,
    controls_from_shifts,
    default_mount_path,
    describe_controls,
    load_mounts,
    mount_for,
    save_mount,
)
from driver_obsbot.optics import aim_offset_deg, field_of_view_deg
from driver_obsbot.types import ARCSECONDS_PER_DEGREE, DeviceInfo, PtzLimits
from driver_obsbot.v4l2 import ControlDescriptor

#: Every signed 2x2 permutation matrix: the eight ways pan and tilt can map.
ALL_CONTROLS = [
    ((signs[0] if order == (0, 1) else 0, signs[0] if order == (1, 0) else 0),
     (signs[1] if order == (1, 0) else 0, signs[1] if order == (0, 1) else 0))
    for order in permutations((0, 1)) for signs in product((1, -1), repeat=2)
]

#: Base rolled clockwise by this much (seen from behind) -> the control mapping.
#: M = R(-angle): a clockwise roll is a clockwise rotation of the axes.
ROLLED_CONTROLS = {
    0: ((1, 0), (0, 1)),
    90: ((0, 1), (-1, 0)),
    180: ((-1, 0), (0, -1)),
    270: ((0, -1), (1, 0)),
}

DEVICE_LIMITS = PtzLimits(
    pan_min_deg=-120, pan_max_deg=130, pan_step_deg=1,
    tilt_min_deg=-30, tilt_max_deg=90, tilt_step_deg=2,
    zoom_min=0, zoom_max=100,
)


def test_eight_distinct_control_mappings():
    assert len(set(ALL_CONTROLS)) == 8
    for controls in ALL_CONTROLS:
        CameraMount(controls=controls)  # every one is valid


# ------------------------------------------------------------ matrix maths


def test_today_upside_down_shifts_give_the_180_degree_controls():
    # Measured 2026-11-13 in the delivered (already upright) 1280x720 picture.
    controls = controls_from_shifts(pan_shift=(+83.2, +1.2), tilt_shift=(-0.4, -84.7))
    assert controls == ((-1, 0), (0, -1))
    assert describe_controls(controls) == "inverted"


def test_julys_upright_shifts_give_the_identity():
    # docs/Log.md Finding 4 in API terms: +20 deg pan slid content 281 px left,
    # +15 deg tilt slid it 224 px down.
    controls = controls_from_shifts(pan_shift=(-281.0, 0.0), tilt_shift=(0.0, +224.0))
    assert controls == ((1, 0), (0, 1))
    assert CameraMount(controls=controls).is_identity


@pytest.mark.parametrize("roll_deg", sorted(ROLLED_CONTROLS))
def test_each_base_roll_is_recovered_from_its_image_shifts(roll_deg):
    expected = ROLLED_CONTROLS[roll_deg]
    angle = math.radians(-roll_deg)
    rotation = ((math.cos(angle), -math.sin(angle)), (math.sin(angle), math.cos(angle)))
    assert all(
        rotation[row][column] == pytest.approx(expected[row][column], abs=1e-12)
        for row in (0, 1) for column in (0, 1)
    )
    # Synthesise what a 5 deg nudge does to a correctly turned picture at about
    # 14 px per degree, with a little cross-axis noise.
    pixels_per_degree = 14.0
    shifts = []
    for device_axis in (0, 1):
        view_pan, view_tilt = expected[0][device_axis], expected[1][device_axis]
        dx = -view_pan * 5 * pixels_per_degree + 1.3
        dy = view_tilt * 5 * pixels_per_degree - 0.9
        shifts.append((dx, dy))
    assert controls_from_shifts(*shifts) == expected


@pytest.mark.parametrize("controls", ALL_CONTROLS)
def test_any_mapping_is_recovered_and_round_trips(controls):
    mount = CameraMount(controls=controls)
    shifts = [(-controls[0][axis] * 60.0, controls[1][axis] * 60.0) for axis in (0, 1)]
    assert controls_from_shifts(*shifts) == controls
    for pan, tilt in ((12.5, -3.0), (0.0, 47.0), (-130.0, 90.0)):
        assert mount.device_from_view(*mount.view_from_device(pan, tilt)) == (pan, tilt)
        assert mount.view_from_device(*mount.device_from_view(pan, tilt)) == (pan, tilt)


def test_turned_controls_in_words():
    assert describe_controls(ROLLED_CONTROLS[90]) == "turned 90° clockwise"
    assert describe_controls(ROLLED_CONTROLS[270]) == "turned 90° counter-clockwise"
    assert len({describe_controls(controls) for controls in ALL_CONTROLS}) == 8


def test_unreadable_measurements_raise():
    with pytest.raises(ValueError, match="same axis"):
        controls_from_shifts(pan_shift=(-80.0, 2.0), tilt_shift=(-75.0, 4.0))
    with pytest.raises(ValueError, match="too little"):
        controls_from_shifts(pan_shift=(-2.0, 1.0), tilt_shift=(0.0, 80.0))
    with pytest.raises(ValueError, match="too little"):
        controls_from_shifts(pan_shift=(-80.0, 0.0), tilt_shift=(0.5, -0.3))


def test_invalid_mounts_are_refused():
    for rotation in (45, -90, 360, "90", 90.5):
        with pytest.raises(ValueError):
            CameraMount(picture_rotation_deg=rotation)
    for controls in (((1, 1), (0, 1)), ((2, 0), (0, 1)), ((0, 0), (0, 1)),
                     ((1, 0), (1, 0)), ((1, 0, 0), (0, 1)), "identity", ((0.5, 0), (0, 1))):
        with pytest.raises(ValueError):
            CameraMount(controls=controls)
    # JSON brings lists; they normalise to the tuple form.
    assert CameraMount(controls=[[-1, 0], [0, -1]]).controls == ((-1, 0), (0, -1))


def test_view_limits_follow_the_permutation():
    turned = CameraMount(controls=ROLLED_CONTROLS[90])  # view pan = +device tilt
    limits = turned.view_limits(DEVICE_LIMITS)
    assert (limits.pan_min_deg, limits.pan_max_deg, limits.pan_step_deg) == (-30, 90, 2)
    # view tilt = -device pan: the range is negated and re-sorted
    assert (limits.tilt_min_deg, limits.tilt_max_deg, limits.tilt_step_deg) == (-130, 120, 1)
    assert (limits.zoom_min, limits.zoom_max) == (0, 100)

    inverted = CameraMount(controls=ROLLED_CONTROLS[180]).view_limits(DEVICE_LIMITS)
    assert (inverted.pan_min_deg, inverted.pan_max_deg) == (-130, 120)
    assert (inverted.tilt_min_deg, inverted.tilt_max_deg) == (-90, 30)
    assert IDENTITY.view_limits(DEVICE_LIMITS) == DEVICE_LIMITS


def test_view_size_swaps_for_a_quarter_turn():
    for rotation, size in ((0, (1280, 720)), (90, (720, 1280)), (180, (1280, 720)),
                           (270, (720, 1280))):
        assert CameraMount(picture_rotation_deg=rotation).view_size(1280, 720) == size


def test_the_picture_turn_and_the_controls_are_independent():
    # Today's mount: picture already upright from the firmware, controls inverted.
    today = CameraMount(picture_rotation_deg=0, controls=((-1, 0), (0, -1)))
    assert not today.is_identity
    assert today.view_size(1280, 720) == (1280, 720)
    assert CameraMount(picture_rotation_deg=180).controls == IDENTITY.controls


# ----------------------------------------------------------------- config


def test_config_round_trips_in_the_documented_shape(tmp_path):
    path = tmp_path / "mounts.json"
    today = CameraMount(controls=((-1, 0), (0, -1)))
    save_mount("port:1-2", today, path=path, label="OBSBOT Tiny 4K (USB2.1) S/N 1-2")
    assert json.loads(path.read_text()) == {
        "port:1-2": {"picture_rotation_deg": 0, "controls": [[-1, 0], [0, -1]],
                     "label": "OBSBOT Tiny 4K (USB2.1) S/N 1-2"},
    }
    assert load_mounts(path) == {"port:1-2": today}
    assert mount_for("port:1-2", path=path) == today
    assert mount_for("port:9-9", path=path) is IDENTITY


def test_saving_one_camera_keeps_the_others_and_the_label(tmp_path):
    path = tmp_path / "nested" / "mounts.json"
    save_mount("port:1-2", CameraMount(picture_rotation_deg=90), path=path, label="first")
    save_mount("serial:RMOW123", IDENTITY, path=path)
    save_mount("port:1-2", CameraMount(picture_rotation_deg=180), path=path)
    data = json.loads(path.read_text())
    assert data["port:1-2"] == {"picture_rotation_deg": 180, "controls": [[1, 0], [0, 1]],
                                "label": "first"}
    assert "serial:RMOW123" in data
    assert sorted(os.listdir(path.parent)) == ["mounts.json"]  # no temporary left behind


def test_a_failed_write_leaves_the_old_file_whole(tmp_path, monkeypatch):
    path = tmp_path / "mounts.json"
    save_mount("port:1-2", IDENTITY, path=path)
    before = path.read_text()

    def refuse(_source, _target):
        raise OSError("disk full")

    monkeypatch.setattr(os, "replace", refuse)
    with pytest.raises(OSError, match="disk full"):
        save_mount("port:1-2", CameraMount(picture_rotation_deg=90), path=path)
    assert path.read_text() == before
    assert sorted(os.listdir(tmp_path)) == ["mounts.json"]


def test_a_broken_config_never_stops_a_camera(tmp_path):
    path = tmp_path / "mounts.json"
    assert load_mounts(tmp_path / "missing.json") == {}
    for garbage in ("{not json", "[1, 2]", '"text"', ""):
        path.write_text(garbage)
        assert load_mounts(path) == {}
        assert mount_for("port:1-2", path=path) is IDENTITY
    path.write_text(json.dumps({
        "port:1-1": {"picture_rotation_deg": 45},
        "port:1-2": {"picture_rotation_deg": 180, "controls": [[-1, 0], [0, -1]]},
        "port:1-3": "upside down",
        "port:1-4": {"controls": [[1, 1], [0, 1]]},
    }))
    assert load_mounts(path) == {"port:1-2": CameraMount(180, ((-1, 0), (0, -1)))}
    # Saving over a broken file starts it afresh rather than failing.
    path.write_text("{not json")
    save_mount("port:1-2", IDENTITY, path=path)
    assert load_mounts(path) == {"port:1-2": IDENTITY}


def test_the_config_lives_under_xdg_config_home(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path))
    assert default_mount_path() == tmp_path / "obsbot-ptz-camera" / "mounts.json"
    monkeypatch.delenv("XDG_CONFIG_HOME")
    monkeypatch.setenv("HOME", str(tmp_path / "home"))
    assert default_mount_path() == tmp_path / "home" / ".config" / "obsbot-ptz-camera" / \
        "mounts.json"


# ------------------------------------------------------------- camera key


def _fake_sysfs_camera(sysfs, node, port, serial=""):
    usb = sysfs / "devices" / "usb1" / port
    interface = usb / f"{port}:1.0"
    interface.mkdir(parents=True)
    for name, value in (("serial", serial), ("version", " 2.10"), ("product", "OBSBOT Tiny 4K")):
        (usb / name).write_text(value + "\n")
    link = sysfs / "class" / "video4linux" / node
    link.mkdir(parents=True)
    (link / "device").symlink_to(interface)
    return DeviceInfo(device_path=f"/dev/{node}", model_name="OBSBOT Tiny 4K: OBSBOT Tiny 4K",
                      vendor_id="3564", product_id="fef4", serial=serial or None)


def test_camera_key_is_the_serial_else_the_port(tmp_path):
    _fake_sysfs_camera(tmp_path, "video14", "1-2")
    _fake_sysfs_camera(tmp_path, "video20", "3-1", serial="RMOW123")
    assert camera_key("/dev/video14", sysfs=tmp_path) == "port:1-2"
    assert camera_key("/dev/video20", sysfs=tmp_path) == "serial:RMOW123"


def test_the_viewer_and_the_driver_agree_on_the_key(tmp_path):
    from driver_obsbot.viewer import identify

    for node, port, serial in (("video14", "1-2", ""), ("video20", "3-1", "RMOW123")):
        device = _fake_sysfs_camera(tmp_path, node, port, serial)
        assert identify(device, sysfs=tmp_path).key == camera_key(device.device_path,
                                                                  sysfs=tmp_path)


# ------------------------------------------------- the camera applying it


def test_rotation_helper_turns_clockwise():
    numpy = pytest.importorskip("numpy")
    pytest.importorskip("cv2")
    # 2 rows x 3 columns, each pixel tagged with its (row, column).
    pixels = numpy.zeros((2, 3, 3), dtype=numpy.uint8)
    for row in range(2):
        for column in range(3):
            pixels[row, column] = (row, column, 7)
    assert ObsbotPtzCamera.rotate_picture(pixels, 0) is pixels
    clockwise = ObsbotPtzCamera.rotate_picture(pixels, 90)
    assert clockwise.shape == (3, 2, 3)
    # Clockwise: the top-left pixel goes to the top-right, the bottom-left to the top-left.
    assert tuple(clockwise[0, 1]) == (0, 0, 7)
    assert tuple(clockwise[0, 0]) == (1, 0, 7)
    half = ObsbotPtzCamera.rotate_picture(pixels, 180)
    assert tuple(half[0, 0]) == (1, 2, 7)
    counter = ObsbotPtzCamera.rotate_picture(pixels, 270)
    assert counter.shape == (3, 2, 3)
    assert tuple(counter[2, 0]) == (0, 0, 7)  # top-left goes to the bottom-left
    with pytest.raises(ValueError):
        ObsbotPtzCamera.rotate_picture(pixels, 45)


class _FakeCapture:
    def __init__(self, pixels):
        self.pixels = pixels

    def read(self):
        return True, self.pixels

    def release(self):
        pass


class _FakeControls:
    """A V4L2 control plane in raw units: arc-seconds and the driver's pan sign."""

    def __init__(self):
        self.values = {"pan_absolute": 0, "tilt_absolute": 0, "zoom_absolute": 0}
        self.writes: list[tuple[str, int]] = []

    def describe(self, name):
        bounds = {"pan_absolute": (-468000, 468000, 3600),
                  "tilt_absolute": (-324000, 324000, 7200),
                  "zoom_absolute": (0, 100, 1)}[name]
        return ControlDescriptor(name, name, *bounds, default=0, flags=0)

    def get(self, name):
        return self.values[name]

    def set(self, name, value):
        self.writes.append((name, value))
        self.values[name] = value
        return value

    def open(self):
        pass

    def close(self):
        pass


def test_read_delivers_the_turned_picture():
    numpy = pytest.importorskip("numpy")
    pytest.importorskip("cv2")
    camera = ObsbotPtzCamera("/dev/null", width=4, height=2,
                             mount=CameraMount(picture_rotation_deg=90))
    camera._capture = _FakeCapture(numpy.zeros((2, 4, 3), dtype=numpy.uint8))
    frame = camera.read()
    assert (frame.width, frame.height) == (2, 4) == camera.frame_size
    assert (camera.width, camera.height) == (4, 2)  # the device mode stays as negotiated
    assert not frame.pixels.flags.writeable
    camera.mount = None
    assert camera.read().width == 4 and camera.frame_size == (4, 2)


def test_pose_and_commands_are_in_the_view_frame():
    camera = ObsbotPtzCamera("/dev/null", mount=CameraMount(controls=((-1, 0), (0, -1))))
    controls = _FakeControls()
    camera._controls = controls
    controls.values["pan_absolute"] = round(PAN_SIGN * 10 * ARCSECONDS_PER_DEGREE)  # device +10
    assert camera.ptz.pan_deg == -10 and camera.ptz.tilt_deg == 0

    # Only the pan axis is written when only pan is asked for.
    after = camera.move_to(pan_deg=20)
    assert controls.writes == [("pan_absolute", round(PAN_SIGN * -20 * ARCSECONDS_PER_DEGREE))]
    assert after.pan_deg == 20
    # Clamped against the device's travel: view tilt -200 is device tilt +200 -> +90.
    camera.move_by(tilt_deg=-200)
    assert controls.values["tilt_absolute"] == 90 * 3600
    assert camera.ptz.tilt_deg == -90
    assert camera.limits.tilt_min_deg == -90 and camera.limits.tilt_max_deg == 90


def test_a_quarter_turned_mapping_writes_the_other_axis():
    camera = ObsbotPtzCamera("/dev/null", mount=CameraMount(controls=ROLLED_CONTROLS[90]))
    controls = _FakeControls()
    camera._controls = controls
    camera.move_to(pan_deg=30)  # view pan = +device tilt
    assert controls.writes == [("tilt_absolute", 30 * 3600)]
    camera.move_to(tilt_deg=15)  # view tilt = -device pan
    assert controls.writes[-1] == ("pan_absolute", round(PAN_SIGN * -15 * 3600))
    assert camera.ptz.pan_deg == pytest.approx(30) and camera.ptz.tilt_deg == pytest.approx(15)
    camera.center()
    assert camera.ptz.pan_deg == 0 and camera.ptz.tilt_deg == 0


def test_identity_mount_changes_nothing():
    camera = ObsbotPtzCamera("/dev/null", mount=None)
    controls = _FakeControls()
    camera._controls = controls
    camera.move_to(pan_deg=12)
    assert controls.writes == [("pan_absolute", round(PAN_SIGN * 12 * 3600))]
    assert camera.ptz.pan_deg == 12
    assert camera.limits.pan_min_deg == -130 and camera.limits.tilt_step_deg == 2


def test_auto_loads_the_shared_mount_at_open(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path))
    save_mount("port:7-1", CameraMount(controls=((-1, 0), (0, -1))))
    monkeypatch.setattr(camera_module, "V4l2ControlPlane", lambda _path: _FakeControls())
    monkeypatch.setattr(camera_module, "camera_key", lambda path: "port:7-1")

    automatic = ObsbotPtzCamera("/dev/video99")
    assert automatic.mount is IDENTITY  # nothing is read before open
    automatic.open_controls()
    assert automatic.mount.controls == ((-1, 0), (0, -1))

    explicit = ObsbotPtzCamera("/dev/video99", mount=None)
    explicit.open_controls()
    assert explicit.mount is IDENTITY

    chosen = CameraMount(picture_rotation_deg=270)
    overridden = ObsbotPtzCamera("/dev/video99")
    overridden.mount = chosen  # set by hand: auto no longer reloads at open
    overridden.open_controls()
    assert overridden.mount is chosen

    with pytest.raises(ValueError):
        ObsbotPtzCamera(mount="upside down")


# ------------------------------------------------------------------ optics


def test_a_quarter_turned_picture_points_the_same_way():
    """Same physical direction -> same angle, before and after a 90 deg turn."""

    zoom = 35
    # 300 px right of centre in the device's 1280x720 picture ...
    upright = aim_offset_deg(640 + 300, 360, frame_width=1280, frame_height=720, zoom=zoom)
    # ... lands 300 px below centre once turned clockwise into a 720x1280 picture
    # (a point (x, y) moves to (height - y, x)).
    turned = aim_offset_deg(720 - 360, 640 + 300, frame_width=720, frame_height=1280,
                            zoom=zoom, focal_width=1280)
    assert turned[0] == pytest.approx(0.0)
    assert turned[1] == pytest.approx(-upright[0])
    # Without focal_width the narrower picture would be read as a wider lens.
    wrong = aim_offset_deg(720 - 360, 640 + 300, frame_width=720, frame_height=1280, zoom=zoom)
    assert abs(wrong[1]) > abs(upright[0]) + 5

    horizontal, vertical = field_of_view_deg(zoom, 1280, 720)
    turned_h, turned_v = field_of_view_deg(zoom, 720, 1280, focal_width=1280)
    assert (turned_h, turned_v) == pytest.approx((vertical, horizontal))
    assert field_of_view_deg(zoom, 1280, 720, focal_width=1280) == (horizontal, vertical)


def test_drag_uses_the_device_width_for_the_lens():
    from driver_obsbot.viewer import drag_to_aim

    # A 720-px-wide turned picture shown 360 px wide; a 50 px drag is 100 picture px.
    turned = drag_to_aim(50, 0, shown_width=360, frame_width=720, zoom=20,
                         picture_follows=False, focal_width=1280)
    # The same 100 picture px in the unturned 1280-px picture shown at 640.
    upright = drag_to_aim(50, 0, shown_width=640, frame_width=1280, zoom=20,
                          picture_follows=False)
    assert turned == pytest.approx(upright)
    default = drag_to_aim(50, 0, shown_width=360, frame_width=720, zoom=20,
                          picture_follows=False)
    assert default[0] > turned[0] * 1.5  # no focal_width -> the old (unturned) reading
