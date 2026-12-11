"""One suite, both backends: the twin must behave as the real OBSBOT does.

Zach (2026-12-10): every driver has "the real thing and a simulated version that behaves the same, including
setting config and having it accept/reject/update internally as the device does".

Every test here runs on ``twin`` always and on ``real`` only with ``DRIVER_OBSBOT_REAL=1`` (conftest.py). The
same assertion on both: a test that passes on the twin and fails on the real camera is a twin bug (or a wrong row
in controls.TINY_4K, which ``test_control_table_matches_the_device`` names). Real runs use the control plane only
(it is shared with whoever streams; docs/log/Log.md, Finding 3), restore every control they touch, and skip the
stream tests when another process holds the stream (obsbot_node, normally).

The expected numbers come from controls.TINY_4K and the uvcvideo rules it cites, never from the twin's output.
"""

from __future__ import annotations

import errno
import inspect

import pytest

from conftest import real_enabled
from driver_obsbot import ObsbotConfig, make_camera
from driver_obsbot.camera import _MASTERS, ObsbotPtzCamera
from driver_obsbot.controls import BY_NAME, MASTERS, PTZ_CONTROLS, TINY_4K, kernel_write_value
from driver_obsbot.twin import LIMITS, ObsbotPtzCameraTwin, reset_twins
from driver_obsbot.types import ImageControls, PtzState
from driver_obsbot.v4l2 import ControlUnavailableError, V4l2ControlError

BACKENDS = ["twin", "real"]


def _device_for(backend: str) -> str | None:
    if backend == "twin":
        return "twin:conformance"
    import os

    return os.environ.get("DRIVER_OBSBOT_DEVICE") or None


@pytest.fixture(params=BACKENDS)
def backend(request) -> str:
    if request.param == "real" and not real_enabled():
        pytest.skip("real OBSBOT: set DRIVER_OBSBOT_REAL=1 to run the real half")
    if request.param == "twin":
        reset_twins()
    yield request.param
    if request.param == "twin":
        reset_twins()


def _config(backend: str, **overrides) -> ObsbotConfig:
    # mount=None: the identity mount on both (the rig's real camera is mounted upside down in mounts.json,
    # the twin never reads that file); image_controls=None: opening must not re-baseline a live picture.
    values = dict(device_path=_device_for(backend), mount=None, image_controls=None, warmup_frames=0,
                  width=640, height=360, rate_hz=15.0)
    values.update(overrides)
    return ObsbotConfig(**values)


@pytest.fixture
def camera(backend):
    """A control-plane-only camera; every writable control and the pose restored afterwards."""

    camera = make_camera(_config(backend), backend=backend)
    camera.open_controls()
    saved = {name: camera.conf_get(name) for name in camera.conf_names()}
    yield camera
    camera.close()
    restore = make_camera(_config(backend), backend=backend)
    restore.open_controls()
    try:
        for name in sorted(saved, key=lambda n: n not in MASTERS):
            try:
                restore.conf_set(name, saved[name])
            except V4l2ControlError:
                continue  # inactive again under its restored master, or an off-menu firmware value
    finally:
        restore.close()


# ---- the API is one API --------------------------------------------------------------------------------------
def test_same_constructor_with_the_same_defaults():
    real = inspect.signature(ObsbotPtzCamera.__init__).parameters
    twin = inspect.signature(ObsbotPtzCameraTwin.__init__).parameters
    for name, parameter in real.items():
        assert name in twin, f"the twin lacks constructor argument {name!r}"
        assert twin[name].default == parameter.default, name
        assert twin[name].kind == parameter.kind, name
    # model / scene: the robot_models physics plugs (PEP 0008), twin only by nature; usb: the identity it answers (seeded)
    assert set(twin) - set(real) == {"initial_pose", "model", "scene", "usb"}, \
        "twin-only arguments are named here on purpose"


def test_same_public_methods():
    def public(cls):
        return {name for name in dir(cls) if not name.startswith("_")}

    missing = public(ObsbotPtzCamera) - public(ObsbotPtzCameraTwin)
    assert not missing, f"the twin lacks {sorted(missing)}"


def test_masters_list_in_camera_matches_the_table():
    assert set(_MASTERS) == set(MASTERS)


def test_bad_arguments_fail_the_same_way_on_both():
    for cls in (ObsbotPtzCamera, ObsbotPtzCameraTwin):
        with pytest.raises(ValueError, match="width and height"):
            cls(width=0)
        with pytest.raises(ValueError, match="rate_hz"):
            cls(rate_hz=0)
        with pytest.raises(ValueError, match="mount"):
            cls(mount="upside-down")
        with pytest.raises(KeyError, match="unknown control"):
            cls(controls={"brightnes": 3})


def test_closed_camera_refuses_the_same_way_on_both():
    for cls in (ObsbotPtzCamera, ObsbotPtzCameraTwin):
        camera = cls(device_path="twin:closed" if cls is ObsbotPtzCameraTwin else "/dev/null-not-opened")
        with pytest.raises(RuntimeError, match="camera is not open"):
            camera.conf_get("brightness")
        with pytest.raises(RuntimeError, match="camera is not open"):
            camera.move_to(pan_deg=1.0)
        observation = camera.observe()
        assert observation.status == "error" and observation.reason == "camera is not open"


# ---- the control table -----------------------------------------------------------------------------------------
def test_every_control_is_exposed(camera):
    assert set(camera.conf_names()) == set(BY_NAME)


def test_control_table_matches_the_device(camera):
    """On the real camera this VERIFIES controls.TINY_4K: a mismatch names the row to fix."""

    mismatches = []
    for spec in TINY_4K:
        descriptor = camera.conf_describe(spec.name)
        got = (descriptor.control_type, descriptor.minimum, descriptor.maximum, descriptor.step,
               descriptor.default)
        want = (spec.control_type, spec.minimum, spec.maximum, spec.step, spec.default)
        if got != want:
            mismatches.append(f"{spec.name}: device (type,min,max,step,default)={got}, table={want}")
        if descriptor.is_menu and camera.conf_menu(spec.name) != spec.menu_items:
            mismatches.append(f"{spec.name}: device menu {camera.conf_menu(spec.name)}, table {spec.menu_items}")
    assert not mismatches, "\n".join(mismatches)


def test_unknown_control_is_a_key_error(camera):
    with pytest.raises(KeyError, match="unknown control 'brightnes'"):
        camera.conf_get("brightnes")
    with pytest.raises(KeyError, match="unknown control"):
        camera.conf_set("brightnes", 1)


# ---- accept, clamp, quantise, refuse -----------------------------------------------------------------------------
def test_in_range_value_is_accepted_as_is(camera):
    assert camera.conf_set("brightness", 37) == 37
    assert camera.conf_get("brightness") == 37


def test_out_of_range_integer_is_clamped_not_refused(camera):
    assert camera.conf_set("brightness", 1000) == 100
    assert camera.conf_set("brightness", -5) == 0
    assert camera.conf_set("gain", 0) == 1  # gain's minimum is 1, not 0


def test_off_step_value_is_rounded_to_the_nearest_step_from_minimum(camera):
    # pan steps 3600 arc-seconds (1 deg) from -468000: 5000 -> 3600, 1800 (half) -> 3600 (half up), 1799 -> 0
    assert camera.conf_set("pan_absolute", 5000) == 3600
    assert camera.conf_set("pan_absolute", 1800) == 3600
    assert camera.conf_set("pan_absolute", 1799) == 0
    # tilt steps 7200 (2 deg) from -324000: 3600 is exactly half a step -> up to 7200
    assert camera.conf_set("tilt_absolute", 3600) == 7200
    assert camera.conf_set("zoom_absolute", 250) == 100


def test_boolean_is_clamped_to_zero_or_one(camera):
    assert camera.conf_set("white_balance_automatic", 5) == 1
    assert camera.conf_set("white_balance_automatic", -3) == 0


def test_menu_index_the_device_does_not_list_is_refused(camera):
    before = camera.conf_get("auto_exposure")
    for hole in (0, 2):  # auto_exposure spans 0..3 but lists 1 (manual) and 3 (aperture priority)
        with pytest.raises(V4l2ControlError) as refused:
            camera.conf_set("auto_exposure", hole)
        assert refused.value.errno == errno.EINVAL
        assert not isinstance(refused.value, ControlUnavailableError)
    assert camera.conf_get("auto_exposure") == before, "a refused write changes nothing"


def test_menu_index_out_of_range_is_clamped_by_the_driver_first(camera):
    # The driver clamps into [0, 3] before the kernel sees it: 9 -> 3 (listed), -1 -> 0 (a hole: refused).
    assert camera.conf_set("auto_exposure", 9) == 3
    with pytest.raises(V4l2ControlError):
        camera.conf_set("auto_exposure", -1)


def test_inactive_control_is_refused_until_its_master_is_manual(camera):
    camera.conf_set("white_balance_automatic", 1)
    assert camera.conf_describe("white_balance_temperature_k").inactive
    with pytest.raises(ControlUnavailableError) as refused:
        camera.conf_set("white_balance_temperature_k", 4000)
    assert refused.value.errno == errno.EACCES and "turn that off first" in str(refused.value)

    camera.conf_set("white_balance_automatic", 0)
    descriptor = camera.conf_describe("white_balance_temperature_k")
    assert descriptor.writable and not descriptor.inactive
    assert camera.conf_set("white_balance_temperature_k", 4000) == 4000
    assert camera.conf_set("white_balance_temperature_k", 99999) == 6500


def test_exposure_time_needs_manual_exposure(camera):
    camera.conf_set("auto_exposure", 3)
    with pytest.raises(ControlUnavailableError):
        camera.conf_set("exposure_time_absolute", 200)
    camera.conf_set("auto_exposure", 1)
    assert camera.conf_set("exposure_time_absolute", 200) == 200
    assert camera.conf_set("exposure_time_absolute", 0) == 1


def test_a_value_persists_on_the_device_across_objects(camera, backend):
    camera.conf_set("contrast", 61)
    other = make_camera(_config(backend), backend=backend)
    other.open_controls()
    try:
        assert other.conf_get("contrast") == 61, "the camera's firmware keeps it, not the object"
    finally:
        other.close()


def test_conf_table_is_json_ready_and_complete(camera):
    import json

    table = camera.conf_table()
    assert set(table) == set(BY_NAME)
    assert table["auto_exposure"]["menu"] == {"1": "Manual Mode", "3": "Aperture Priority Mode"}
    assert table["pan_absolute"]["step"] == 3600
    json.dumps(table)


# ---- PTZ in degrees rides the same controls ----------------------------------------------------------------------
def test_raw_pan_is_the_device_sign_and_ptz_is_degrees_aimed_right(camera):
    camera.conf_set("pan_absolute", 72000)  # raw +20 deg aims LEFT (DATASHEET §1)
    assert camera.ptz.pan_deg == -20.0
    camera.move_to(pan_deg=15.0)
    assert camera.conf_get("pan_absolute") == -54000


def test_move_to_clamps_and_quantises_as_the_controls_do(camera):
    pose = camera.move_to(pan_deg=500.0, tilt_deg=1.0, zoom=250)
    assert pose == PtzState(pan_deg=130.0, tilt_deg=2.0, zoom=100)  # tilt 1 deg: half a 2-deg step, rounds up
    assert camera.move_by(pan_deg=-10.0) == PtzState(pan_deg=120.0, tilt_deg=2.0, zoom=100)
    assert camera.center() == PtzState(pan_deg=0.0, tilt_deg=0.0, zoom=0)


def test_limits_are_read_from_the_controls(camera):
    assert camera.limits == LIMITS


# ---- config: ObsbotConfig is applied on open, and the device decides --------------------------------------------
def _open_or_skip(camera) -> None:
    try:
        camera.open()
    except RuntimeError as exc:
        if "streaming interface" in str(exc):
            camera.close()
            pytest.skip(f"another process holds the stream: {exc}")
        raise


def test_config_controls_are_applied_on_open_masters_first(camera, backend):
    config = _config(backend, controls={"white_balance_temperature_k": 4100, "white_balance_automatic": 0,
                                        "brightness": 500})
    configured = make_camera(config, backend=backend)
    _open_or_skip(configured)
    try:
        assert configured.conf_get("white_balance_automatic") == 0
        assert configured.conf_get("white_balance_temperature_k") == 4100
        assert configured.conf_get("brightness") == 100, "clamped by the device, not by the config"
    finally:
        configured.close()


def test_config_value_the_device_refuses_fails_the_open_and_leaves_it_closed(camera, backend):
    config = _config(backend, controls={"auto_exposure": 2})
    configured = make_camera(config, backend=backend)
    with pytest.raises(V4l2ControlError):
        configured.open()
    assert not configured.is_open
    with pytest.raises(RuntimeError, match="camera is not open"):
        configured.conf_get("brightness")


def test_image_controls_rebaseline_the_firmware_on_open(camera, backend):
    camera.conf_set("brightness", 100)  # the railed-at-100 failure (docs/log/Log.md, Finding 1)
    configured = make_camera(_config(backend, image_controls=ImageControls.neutral()), backend=backend)
    _open_or_skip(configured)
    try:
        assert configured.read_image_controls().brightness == 50
    finally:
        configured.close()


def test_frames_come_out_at_the_delivered_size(camera, backend):
    pytest.importorskip("numpy")
    if backend == "real":
        pytest.importorskip("cv2")
    streaming = make_camera(_config(backend), backend=backend)
    _open_or_skip(streaming)
    try:
        observation = streaming.observe(with_pose=True)
        assert observation.ok, observation.reason
        frame = observation.frame
        assert (frame.width, frame.height) == streaming.frame_size
        assert frame.pixels.shape == (frame.height, frame.width, 3)
        assert not frame.pixels.flags.writeable
        assert frame.ptz is not None
    finally:
        streaming.close()


# ---- the twin's kernel rule, against hand-computed uvcvideo arithmetic (no device needed) ----------------------
def test_kernel_rule_matches_hand_arithmetic():
    pan = BY_NAME["pan_absolute"]
    assert kernel_write_value(pan, -468000) == -468000
    assert kernel_write_value(pan, 468000) == 468000
    assert kernel_write_value(pan, -120240) == -118800  # -33.4 deg: (347760 + 1800) // 3600 = 97 steps
    menu = BY_NAME["auto_exposure"]
    with pytest.raises(OSError) as out_of_range:
        kernel_write_value(menu, 7)
    assert out_of_range.value.errno == errno.ERANGE
    with pytest.raises(OSError) as hole:
        kernel_write_value(menu, 2)
    assert hole.value.errno == errno.EINVAL
    assert set(PTZ_CONTROLS) <= set(BY_NAME)
