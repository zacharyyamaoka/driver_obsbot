"""Rung D3: the OBSBOT part as a like_keras component. Runs examples/plot_02_like_keras_component.py as written.

The oracle is robot_components' component (``robot_components.hardware.part_component``, generated from robot_models' CAMERA_RGB
contract): the example must read a frame through its ``read`` port and change the exposure through its ``configure``
port, alone (``update``) and wired in a System run by a like_keras Deployment, with the settings read back.
"""

from __future__ import annotations

import runpy
from pathlib import Path

import pytest

EXAMPLE = Path(__file__).resolve().parents[1] / "examples" / "plot_02_like_keras_component.py"


def test_the_like_keras_component_reads_a_frame_and_configures_through_its_port(capsys):
    pytest.importorskip("robot_components.hardware")
    from robot_components.hardware import part_class
    from robot_models.interfaces import CAMERA_RGB

    names = runpy.run_path(str(EXAMPLE), run_name="d3_example")
    printed = capsys.readouterr().out
    assert type(names["component"]) is part_class(CAMERA_RGB), "the component is robot_components' CAMERA_RGB class"
    assert "read: bgr8 320x180" in printed
    assert "configured: auto_exposure False exposure_time 0.002" in printed
    final = names["final"]
    assert final.auto_exposure is False and final.exposure_time == pytest.approx(0.02), "configured through the port"
    assert len(names["tuner"].seen) >= 2, "the settings before and after the configure both came back on the port"
