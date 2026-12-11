"""``IdleCameraComponent``: robot_components' CameraComponent for a read-only, idle camera (its own module, so importing
driver_obsbot_owner needs no robot_components until a system is built).

WHY a subclass, and why ``current_state`` stays silent: an idle camera takes no frame, so there is no Image to publish.
The read-only part still answers each read with an Image of NO pixels (driver_obsbot.msgs.idle_image: the pose the
gimbal holds, stamped now), which the diagnostics heartbeat folds in, so the component is operational and ok while the
camera answers its control reads and fails when it stops. That empty Image is dropped from the port: publishing it
would tell a subscriber there is a picture (and like_keras' wire v0, CONTRACT §7.1, carries every array as flat float64,
so no bgr8 Image decodes on the far side yet; found 2026-12-11). A part that reads real frames passes them on unchanged.
"""

from __future__ import annotations

from typing import Any

from robot_components import CameraComponent
from robot_msgs.sensor import Image


def is_idle(reading: Any) -> bool:
    return isinstance(reading, Image) and reading.data.size == 0 and "idle" in reading.header.meta


class IdleCameraComponent(CameraComponent):
    """A CameraComponent whose no-pixel idle readings feed its heartbeat but never its ``current_state`` port."""

    def observe(self, reading: Any, inputs: dict[str, Any], publish: set[str], *, changed: bool) -> dict[str, Any]:
        values = super().observe(reading, inputs, publish, changed=changed)
        if is_idle(reading):
            values["current_state"] = None
            self.state.current_state = None  # WHY: a get_state must not hand the empty Image out either
        return values


__all__ = ["IdleCameraComponent", "is_idle"]
