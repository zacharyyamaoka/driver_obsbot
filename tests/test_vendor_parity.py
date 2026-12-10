"""D1: the real driver reads what the vendor tool reads (``v4l2-ctl --list-ctrls``).

The real half (``test_real_*``) runs only with ``DRIVER_OBSBOT_REAL=1`` (conftest.py): it runs v4l2-ctl on the
camera and compares every row with the driver's ``conf_table()``. Reads only. The parser tests below run always, on
a sample in v4l2-ctl's own output format (v4l-utils 1.26; values taken from docs/log/Log.md's device read and from
the twin's table for the rows Log.md does not have — a FORMAT sample, not a device dump).
"""

from __future__ import annotations

import os
import shutil
import subprocess

import pytest

from driver_obsbot.vendor_tool import compare, parse_list_ctrls

SAMPLE = """
User Controls

                     brightness 0x00980900 (int)    : min=0 max=100 step=1 default=50 value=100
        white_balance_automatic 0x0098090c (bool)   : default=1 value=1
                           gain 0x00980913 (int)    : min=1 max=48 step=1 default=1 value=12
           power_line_frequency 0x00980918 (menu)   : min=0 max=2 default=1 value=3 (Unknown)
      white_balance_temperature 0x0098091a (int)    : min=2800 max=6500 step=1 default=5000 value=5000 flags=inactive
                some_vendor_xu 0x0a046d01 (int)    : min=0 max=1 step=1 default=0 value=0

Camera Controls

                   pan_absolute 0x009a0908 (int)    : min=-468000 max=468000 step=3600 default=0 value=0
"""


def test_rows_are_matched_by_v4l2_id_not_by_name():
    rows = parse_list_ctrls(SAMPLE)
    assert rows["white_balance_temperature_k"].vendor_name == "white_balance_temperature"
    assert rows["white_balance_temperature_k"].inactive is True
    assert rows["brightness"].value == 100 and rows["pan_absolute"].step == 3600
    assert rows["white_balance_automatic"].minimum is None  # v4l2-ctl prints no range for a bool
    assert rows["power_line_frequency"].value == 3  # "(Unknown)": off the menu, as the rig's camera reports
    assert "0x0a046d01" in rows  # an id the driver does not know is kept, named by its id


def test_compare_names_each_difference_and_skips_what_the_tool_omits():
    rows = parse_list_ctrls(SAMPLE)
    table = {
        "brightness": dict(minimum=0, maximum=100, step=1, default=50, value=50, inactive=False),
        "white_balance_automatic": dict(minimum=0, maximum=1, step=1, default=1, value=1, inactive=False),
        "gain": dict(minimum=1, maximum=48, step=1, default=1, value=12, inactive=False),
        "power_line_frequency": dict(minimum=0, maximum=2, step=1, default=1, value=3, inactive=False),
        "white_balance_temperature_k": dict(minimum=2800, maximum=6500, step=1, default=5000, value=5000,
                                            inactive=False),
        "pan_absolute": dict(minimum=-468000, maximum=468000, step=3600, default=0, value=0, inactive=False),
        "zoom_absolute": dict(minimum=0, maximum=100, step=1, default=0, value=0, inactive=False),
    }
    assert compare(rows, table) == [
        "brightness.value: v4l2-ctl 100, driver 50",
        "white_balance_temperature_k.inactive: v4l2-ctl True, driver False",
        "zoom_absolute: the driver reads it, v4l2-ctl does not list it",
    ]


def test_real_driver_reads_match_v4l2_ctl():
    """D1 on hardware: every control the driver knows, read both ways, identical. Reads only."""

    if shutil.which("v4l2-ctl") is None:
        pytest.skip("v4l2-ctl is not installed (sudo apt install v4l-utils)")
    from driver_obsbot import ObsbotConfig, make_camera

    camera = make_camera(ObsbotConfig(device_path=os.environ.get("DRIVER_OBSBOT_DEVICE") or None, mount=None,
                                      image_controls=None), backend="real")
    camera.open_controls()
    try:
        text = subprocess.run(["v4l2-ctl", "-d", camera.device_path, "--list-ctrls"], check=True,
                              capture_output=True, text=True, timeout=10).stdout
        table = camera.conf_table()
    finally:
        camera.close()
    assert compare(parse_list_ctrls(text), table) == []
