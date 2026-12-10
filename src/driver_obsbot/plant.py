"""The plug between the OBSBOT's firmware twin and the physical world: the gimbal's motion and the scene it sees.

Zach (2026-12-10): the physics behind a twin "belongs to robot models not sim2real". So the driver defines only
what its firmware twin NEEDS from the world, as two protocols, and ships the smallest stand-ins so the twin runs:

- :class:`GimbalPlant`: where the gimbal actually points after ``dt`` seconds of driving toward the pose the
  firmware commanded (``step(pose, target, dt) -> pose``, pure).
- :class:`SceneRenderer`: what the lens sees from a pose (``render(pose, width, height) -> pixels``).

**MOVES TO robot_models**: :class:`SlewingGimbal` (a constant-rate kinematic slew) and :class:`TiledScene` (a
synthetic checkerboard world) are physics, not driver. robot_models has no PTZ gimbal or camera-scene model yet
(2026-12-10: grep for Plant / gimbal / ptz there finds only ``homing.protocols.HomingPlant``); this lane may not add
one (the brief: only the moteus lane writes robot_models). When robot_models grows a gimbal plant and a scene, they
plug in here through ``firmware_twin.set_plant`` / ``set_scene`` and these two classes go.

The firmware twin (``firmware_twin.py``) never imports anything below the protocols: it calls ``plant.step`` and
``scene.render``, nothing else.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Protocol, runtime_checkable


@dataclass(frozen=True)
class GimbalPose:
    """Where the gimbal points: degrees, positive pan aims RIGHT, positive tilt aims UP (the driver's convention,
    after the device sign); ``zoom`` in the device's 0..100 units, continuous while it moves."""

    pan_deg: float
    tilt_deg: float
    zoom: float


@runtime_checkable
class GimbalPlant(Protocol):
    """The gimbal's physics: the pose after driving ``dt`` seconds from ``pose`` toward ``target``. Pure."""

    def step(self, pose: GimbalPose, target: GimbalPose, dt: float) -> GimbalPose: ...


@runtime_checkable
class SceneRenderer(Protocol):
    """What the camera sees from ``pose``: an (height, width, 3) uint8 BGR array (CameraFrame's order), read-only."""

    def render(self, pose: GimbalPose, width: int, height: int) -> Any: ...


def _toward(value: float, goal: float, rate: float, dt: float) -> float:
    step = rate * dt
    return goal if abs(goal - value) <= step else value + step * (1 if goal > value else -1)


@dataclass(frozen=True)
class SlewingGimbal:
    """MOVES TO robot_models. Each axis slews at a constant rate to its target, independently: the smallest model
    that makes a picture taken too early show the old view (what ``settle`` waits out). Rates are the twin's
    long-standing defaults, not a measurement (DATASHEET.md has no slew rate)."""

    pan_tilt_deg_per_s: float = 120.0
    zoom_per_s: float = 200.0

    def step(self, pose: GimbalPose, target: GimbalPose, dt: float) -> GimbalPose:
        dt = max(0.0, dt)
        return GimbalPose(
            pan_deg=_toward(pose.pan_deg, target.pan_deg, self.pan_tilt_deg_per_s, dt),
            tilt_deg=_toward(pose.tilt_deg, target.tilt_deg, self.pan_tilt_deg_per_s, dt),
            zoom=_toward(pose.zoom, target.zoom, self.zoom_per_s, dt),
        )


@dataclass(frozen=True)
class TiledScene:
    """MOVES TO robot_models. A world of ``tile_deg`` tiles seen through a ``field_of_view_deg`` lens that
    magnifies with zoom, so a test can see a move. Needs numpy."""

    field_of_view_deg: float = 80.0
    tile_deg: float = 10.0

    def render(self, pose: GimbalPose, width: int, height: int) -> Any:
        import numpy

        magnify = 1.0 + round(pose.zoom) / 50.0
        degrees_per_px = self.field_of_view_deg / width / magnify
        xs = pose.pan_deg + (numpy.arange(width) - width / 2) * degrees_per_px
        ys = pose.tilt_deg - (numpy.arange(height) - height / 2) * degrees_per_px
        tiles = (numpy.floor(xs / self.tile_deg)[None, :] + numpy.floor(ys / self.tile_deg)[:, None]) % 2
        pixels = numpy.empty((height, width, 3), dtype=numpy.uint8)
        pixels[..., 0] = (60 + 120 * tiles).astype(numpy.uint8)
        pixels[..., 1] = numpy.clip(128 + xs, 0, 255).astype(numpy.uint8)[None, :]
        pixels[..., 2] = numpy.clip(128 + ys, 0, 255).astype(numpy.uint8)[:, None]
        pixels.setflags(write=False)
        return pixels


__all__ = ["GimbalPlant", "GimbalPose", "SceneRenderer", "SlewingGimbal", "TiledScene"]
