"""Real-device tests are opt-in.

WHY: the OBSBOT is a shared rig camera; another session takes rig snapshots
with it, and a plain `pytest` here used to open the real stream in bursts and
block them (2026-11-13). Run the hardware tests deliberately, when the rig is free:

    cd ~/driver_obsbot
    export OBSBOT_HARDWARE_TESTS=1
    uv run --isolated --with-editable '.[viewer]' --with 'pytest>=8' pytest -q
"""

from __future__ import annotations

import os

import pytest

#: Modules whose every test opens the real camera (stream or gimbal).
HARDWARE_MODULES = {
    "test_hardware.py",
    "test_click_to_aim_hardware.py",
    "test_viewer_xvfb.py",
    "test_agent_hardware.py",
}
#: Single tests elsewhere that touch the real device or its microphone.
HARDWARE_TEST_PREFIXES = ("test_real_",)
HARDWARE_TESTS = {"test_diagnose_on_the_attached_camera_emits_valid_records"}


def pytest_collection_modifyitems(config, items):
    if os.environ.get("OBSBOT_HARDWARE_TESTS") == "1":
        return
    skip = pytest.mark.skip(reason="real OBSBOT test; set OBSBOT_HARDWARE_TESTS=1 to run it")
    for item in items:
        module = item.path.name
        if (module in HARDWARE_MODULES or item.name.startswith(HARDWARE_TEST_PREFIXES)
                or item.name in HARDWARE_TESTS):
            item.add_marker(skip)
