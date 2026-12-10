"""Real-device tests are opt-in: ``DRIVER_OBSBOT_REAL=1``.

WHY: the OBSBOT is a shared rig camera; another session takes rig snapshots
with it, and a plain `pytest` here used to open the real stream in bursts and
block them (2026-11-13). Run the hardware tests deliberately, when the rig is free
(the real half of test_conformance.py writes controls and moves the gimbal, then
restores them):

    DRIVER_OBSBOT_REAL=1 uv run --project ~/driver_obsbot --group dev pytest -q ~/driver_obsbot/tests

``OBSBOT_HARDWARE_TESTS=1`` (the bam_ws package's switch) is still honoured.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

import pytest

# WHY agg: the gallery examples end in plt.show() (every card draws its result), and test_d3_like_keras runs one; with a
# display, matplotlib's default backend opens a window and blocks the test until someone closes it.
os.environ.setdefault("MPLBACKEND", "agg")

# The tests import net_harness as a top-level module (as in bam_ws).
sys.path.insert(0, str(Path(__file__).resolve().parent))


def real_enabled() -> bool:
    return os.environ.get("DRIVER_OBSBOT_REAL") == "1" or os.environ.get("OBSBOT_HARDWARE_TESTS") == "1"


#: Modules whose every test opens the real camera (stream or gimbal).
HARDWARE_MODULES = {
    "test_hardware.py",
    "test_click_to_aim_hardware.py",
}
#: Single tests elsewhere that touch the real device.
HARDWARE_TEST_PREFIXES = ("test_real_",)
HARDWARE_TESTS: set[str] = {
    # reads the real /sys and the attached camera's control plane (test_diagnostics.py, lifted from bam_ws)
    "test_diagnose_on_the_attached_camera_emits_valid_records",
}


def pytest_collection_modifyitems(config, items):
    if real_enabled():
        return
    skip = pytest.mark.skip(reason="real OBSBOT test; set DRIVER_OBSBOT_REAL=1 to run it")
    for item in items:
        module = item.path.name
        if (module in HARDWARE_MODULES or item.name.startswith(HARDWARE_TEST_PREFIXES)
                or item.name in HARDWARE_TESTS):
            item.add_marker(skip)
