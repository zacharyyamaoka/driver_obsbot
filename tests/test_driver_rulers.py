"""robot_models' shared driver rulers (PEP 0008) on this driver: one class, the spec is driver_obsbot.spec.SPEC.

What it collects: the CAMERA_RGB conformance suite on the firmware twin's part (ObsbotPart), every real recording in
docs/evidence replayed identically on the firmware twin, a doctored recording held red, and a firmware twin whose step
answers writes without holding them held red. The rulers are robot_models'; nothing here re-implements one.
"""

from __future__ import annotations

from robot_models.interfaces.driver_rulers import DriverRulers

from driver_obsbot.spec import SPEC


class TestObsbotRulers(DriverRulers):
    spec = SPEC
