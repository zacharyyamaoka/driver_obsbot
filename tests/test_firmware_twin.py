"""The firmware twin's pure core: ``step(firmware_state, command, dt) -> (firmware_state, reply)``.

Every expectation here comes from controls.TINY_4K and the uvcvideo rules it cites (clamp, round to the step from
the minimum, menu holes, inactive under an automatic master), never from the twin's own output. The I/O shell
(``TwinControlPlane`` and ``FirmwareTwin``) is covered by test_conformance.py, which runs the same assertions on the
real camera.
"""

from __future__ import annotations

import dataclasses
import errno

import pytest

from driver_obsbot.controls import BY_NAME, TINY_4K
from driver_obsbot.firmware_twin import (
    ControlInfo,
    ControlValue,
    Fault,
    FirmwareState,
    GetControl,
    GimbalPose,
    MenuEntry,
    QueryControl,
    QueryMenu,
    SetControl,
    SlewRates,
    commanded_pose,
    power_up,
    slew_toward,
    step,
)
from driver_obsbot.v4l2 import CONTROL_IDS, V4L2_CTRL_FLAG_INACTIVE


def _set(state: FirmwareState, name: str, value: int):
    return step(state, SetControl(CONTROL_IDS[name], value))


def _get(state: FirmwareState, name: str) -> int:
    _, reply = step(state, GetControl(CONTROL_IDS[name]))
    assert isinstance(reply, ControlValue)
    return reply.value


def test_power_up_holds_every_rows_initial_value():
    state = power_up()
    for spec in TINY_4K:
        assert _get(state, spec.name) == spec.initial, spec.name


def test_state_command_and_reply_are_frozen_data():
    state = power_up()
    for value in (state, SetControl(1, 2), GetControl(1), QueryControl(1), QueryMenu(1, 0), Fault(errno.EINVAL, "x"),
                  ControlValue(1, 2)):
        assert dataclasses.is_dataclass(value)
        with pytest.raises(dataclasses.FrozenInstanceError):
            setattr(value, dataclasses.fields(value)[0].name, 0)
    with pytest.raises(TypeError):
        state.values["brightness"] = 1  # the mapping inside is read-only too


def test_step_never_mutates_its_input():
    before = power_up()
    after, reply = _set(before, "brightness", 7)
    assert _get(before, "brightness") == BY_NAME["brightness"].initial
    assert _get(after, "brightness") == 7 and reply == ControlValue(CONTROL_IDS["brightness"], 7)


def test_set_replies_with_what_the_firmware_now_holds():
    # integer: rounds to the nearest step from the minimum (half up), then clamps
    state, reply = _set(power_up(), "pan_absolute", 1800)
    assert reply.value == 3600 and _get(state, "pan_absolute") == 3600
    _, reply = _set(power_up(), "brightness", 140)
    assert reply.value == 100
    _, reply = _set(power_up(), "gain", -5)
    assert reply.value == 1
    # boolean: clamps to 0..1
    _, reply = _set(power_up(), "white_balance_automatic", 7)
    assert reply.value == 1


def test_menu_hole_and_out_of_range_menu_are_faults_and_change_nothing():
    state = power_up()
    after, reply = _set(state, "auto_exposure", 2)  # spans 0..3, lists 1 and 3
    assert reply == Fault(errno.EINVAL, "Invalid argument") and after == state
    after, reply = _set(state, "auto_exposure", 9)
    assert reply.errno == errno.ERANGE and after == state


def test_inactive_control_is_refused_until_its_master_is_manual():
    state = power_up()  # white_balance_automatic = 1
    _, info = step(state, QueryControl(CONTROL_IDS["white_balance_temperature_k"]))
    assert isinstance(info, ControlInfo) and info.flags & V4L2_CTRL_FLAG_INACTIVE
    _, reply = _set(state, "white_balance_temperature_k", 4300)
    assert reply == Fault(errno.EACCES, "Permission denied")
    manual, _ = _set(state, "white_balance_automatic", 0)
    _, info = step(manual, QueryControl(CONTROL_IDS["white_balance_temperature_k"]))
    assert not info.flags & V4L2_CTRL_FLAG_INACTIVE
    _, reply = _set(manual, "white_balance_temperature_k", 4300)
    assert reply.value == 4300


def test_query_control_reports_the_row():
    spec = BY_NAME["tilt_absolute"]
    _, info = step(power_up(), QueryControl(spec.control_id))
    assert info == ControlInfo(spec.control_id, spec.control_type, spec.driver_name, spec.minimum, spec.maximum,
                               spec.step, spec.default, 0)


def test_query_menu_lists_only_what_the_device_lists():
    control_id = CONTROL_IDS["power_line_frequency"]
    _, entry = step(power_up(), QueryMenu(control_id, 2))
    assert entry == MenuEntry(control_id, 2, "60 Hz")
    _, missing = step(power_up(), QueryMenu(control_id, 3))
    assert missing.errno == errno.EINVAL
    _, not_a_menu = step(power_up(), QueryMenu(CONTROL_IDS["brightness"], 0))
    assert not_a_menu.errno == errno.EINVAL


def test_unknown_control_id_is_einval():
    for command in (QueryControl(0x1234), GetControl(0x1234), SetControl(0x1234, 1), QueryMenu(0x1234, 0)):
        _, reply = step(power_up(), command)
        assert reply.errno == errno.EINVAL


def test_commanded_pose_is_the_raw_value_in_degrees_with_the_model_sign():
    state, _ = _set(power_up(), "pan_absolute", 36000)  # raw +10 deg: the Tiny 4K's raw +pan aims LEFT
    state, _ = _set(state, "tilt_absolute", -14400)
    state, _ = _set(state, "zoom_absolute", 40)
    assert commanded_pose(state, pan_sign=-1, tilt_sign=1) == GimbalPose(-10.0, -4.0, 40.0)


def test_the_gimbal_slews_toward_the_target_at_its_rate():
    # WHY renamed (2026-12-10, robot_models PEP 0008): the slew was the "plant" (SlewingGimbal); it is the firmware's
    # setpoint generator, and the axes under it are robot_models joint models (test_physics_plugs.py).
    rates = SlewRates(pan_tilt_deg_per_s=100.0, zoom_per_s=50.0)
    target = GimbalPose(30.0, -10.0, 100.0)
    pose = slew_toward(GimbalPose(0.0, 0.0, 0.0), target, 0.1, rates)
    assert pose == GimbalPose(10.0, -10.0, 5.0)
    assert slew_toward(pose, target, 10.0, rates) == target
