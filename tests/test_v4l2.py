"""Tests for the zero-dependency V4L2 control plane.

The ioctl request codes are the part most likely to be silently wrong — a bad
code fails at runtime on hardware, not at import — so they are pinned here
against values verified on a real OBSBOT Tiny 4K.
"""

from __future__ import annotations

import errno
import struct

import pytest

from driver_obsbot.v4l2 import (
    CONTROL_IDS,
    V4L2_CTRL_FLAG_DISABLED,
    V4L2_CTRL_FLAG_INACTIVE,
    V4L2_CTRL_FLAG_READ_ONLY,
    VIDIOC_G_CTRL,
    VIDIOC_QUERYCTRL,
    VIDIOC_S_CTRL,
    ControlDescriptor,
    V4l2ControlError,
    V4l2ControlPlane,
    _ioc,
)


def test_ioctl_request_codes_match_values_verified_on_hardware():
    """Pinned against a real Tiny 4K on 2026-07-28.

    These encode direction, payload size, type and number.  Getting the payload
    size wrong yields a code that the kernel rejects with EINVAL.
    """

    assert VIDIOC_G_CTRL == 0xC008561B
    assert VIDIOC_S_CTRL == 0xC008561C
    assert VIDIOC_QUERYCTRL == 0xC0445624


def test_ioc_macro_matches_the_kernel_layout():
    # _IOWR('V', 27, 8) — direction 3, size 8, type 'V', number 27.
    assert _ioc(3, "V", 27, 8) == (3 << 30) | (8 << 16) | (ord("V") << 8) | 27


def test_struct_layouts_are_the_sizes_the_kernel_expects():
    assert struct.calcsize("ii") == 8  # struct v4l2_control
    assert struct.calcsize("II32siiiiI8x") == 68  # struct v4l2_queryctrl


def test_control_ids_match_the_uvc_abi():
    """These are kernel ABI constants; a typo silently addresses another control."""

    assert CONTROL_IDS["brightness"] == 0x00980900
    assert CONTROL_IDS["contrast"] == 0x00980901
    assert CONTROL_IDS["saturation"] == 0x00980902
    assert CONTROL_IDS["gain"] == 0x00980913
    assert CONTROL_IDS["pan_absolute"] == 0x009A0908
    assert CONTROL_IDS["tilt_absolute"] == 0x009A0909
    assert CONTROL_IDS["zoom_absolute"] == 0x009A090D


def test_unknown_control_names_fail_loudly_with_the_known_set():
    plane = V4l2ControlPlane("/dev/null")
    with pytest.raises(KeyError, match="unknown control"):
        plane._control_id("definitely_not_a_control")


def test_using_a_closed_plane_raises_rather_than_silently_no_opping():
    plane = V4l2ControlPlane("/dev/video-does-not-exist")
    with pytest.raises(V4l2ControlError) as caught:
        plane.get("brightness")
    assert caught.value.errno == errno.EBADF


def test_opening_a_missing_device_explains_what_to_check():
    plane = V4l2ControlPlane("/dev/video-does-not-exist")
    with pytest.raises(V4l2ControlError, match="cannot open"):
        plane.open()


def test_descriptor_flag_decoding():
    """Inactive is the common case and must not be confused with disabled."""

    inactive = ControlDescriptor(
        name="white_balance_temperature_k", driver_name="White Balance Temperature",
        minimum=2800, maximum=6500, step=100, default=5000,
        flags=V4L2_CTRL_FLAG_INACTIVE,
    )
    assert inactive.inactive and not inactive.disabled and not inactive.read_only
    assert not inactive.writable

    ordinary = ControlDescriptor(
        name="pan_absolute", driver_name="Pan, Absolute",
        minimum=-468000, maximum=468000, step=3600, default=0, flags=0,
    )
    assert ordinary.writable

    for flag in (V4L2_CTRL_FLAG_DISABLED, V4L2_CTRL_FLAG_READ_ONLY, V4L2_CTRL_FLAG_INACTIVE):
        assert not ControlDescriptor(
            name="x", driver_name="x", minimum=0, maximum=1, step=1, default=0, flags=flag
        ).writable
