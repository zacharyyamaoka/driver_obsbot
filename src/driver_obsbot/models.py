"""The earlier module name of the camera-family registry; everything here is :mod:`driver_obsbot.families`.

WHY renamed (2026-12-10): "model" now means a physics model (robot_models PEP 0008); a product line is a family.
``from driver_obsbot.models import OBSBOT, EMEET_PIXY, PtzModel, model_for, model_of_device`` keeps working.
"""

from __future__ import annotations

from .families import (  # noqa: F401 - re-exported under the earlier module name
    EMEET_PIXY,
    FAMILIES,
    MODELS,
    OBSBOT,
    REFERENCE_WIDTH_PX,
    CameraFamily,
    LensModel,
    PtzModel,
    family_for,
    family_of_device,
    model_for,
    model_of_device,
)

__all__ = ["EMEET_PIXY", "MODELS", "OBSBOT", "REFERENCE_WIDTH_PX", "LensModel", "PtzModel", "model_for",
           "model_of_device"]
