"""``ObsbotConfig``: this driver's own configuration type, and ``make_camera`` to build either backend.

robotparts PEP 0008 §4: "The driver package defines its own ``Config`` type and never reads robotparts.
The arrow is part -> driver config, one way." A part's ``driver_config()`` builds one of these; this
module imports nothing from robotparts.

Zach (2026-12-09): "the CONFIG though that should actually be coming from the robot part!!!"

What is here is what a caller may set on the camera. Whether a VALUE is acceptable is the device's call,
not this type's: ``controls`` names are checked here (a typo fails at once), their values are checked by
the camera when it opens (``conf_set``: clamped, quantised or refused, on the real camera and on the
twin alike).
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import asdict, dataclass, field, fields
from typing import Any, Literal

from .types import ImageControls, PixelFormat

Backend = Literal["real", "firmware_twin", "twin"]
#: The backends by their names. WHY "firmware_twin" (Zach, 2026-12-10: "its a firmware twin thats the precise name
#: for this"): the twin copies what runs ON the camera; the physics under it (the optics, the scene, the gimbal's
#: axes) are robot_models' models, plugged in (firmware_twin.py).
BACKENDS: tuple[str, ...] = ("real", "firmware_twin")
#: Earlier backend names still accepted, and what they mean now.
BACKEND_ALIASES: dict[str, str] = {"twin": "firmware_twin"}

#: The real driver's default (camera.NEUTRAL_IMAGE_CONTROLS), repeated so this module stays import-light.
_NEUTRAL = ImageControls.neutral()


@dataclass(frozen=True)
class ObsbotConfig:
    """How to open one OBSBOT, on either backend.

    - ``device_path``: ``/dev/videoN`` (real), any ``twin:<name>`` (firmware twin), or None for the first
      OBSBOT found (real) / ``twin:obsbot`` (firmware twin).
    - ``width`` / ``height`` / ``pixel_format`` / ``rate_hz``: the stream mode asked for.
    - ``image_controls``: written on every open (the camera's firmware remembers railed values:
      docs/log/Log.md, Finding 1). None leaves the firmware's values alone, as obsbot_node does.
    - ``controls``: raw V4L2 control values (``conf_set`` names and units) written after the image
      controls, automatic masters first. A refused value fails the open.
    - ``warmup_frames``, ``mount``: as :class:`~driver_obsbot.camera.ObsbotPtzCamera`.
    """

    device_path: str | None = None
    width: int = 1920
    height: int = 1080
    pixel_format: PixelFormat = "MJPG"
    rate_hz: float = 30.0
    image_controls: ImageControls | None = _NEUTRAL
    controls: Mapping[str, int] = field(default_factory=dict)
    warmup_frames: int = 10
    mount: Any = "auto"

    def __post_init__(self) -> None:
        from .camera import check_control_names

        if self.width <= 0 or self.height <= 0:
            raise ValueError(f"width and height must be > 0, got {self.width}x{self.height}")
        if self.rate_hz <= 0:
            raise ValueError(f"rate_hz must be > 0, got {self.rate_hz}")
        if self.pixel_format not in ("MJPG", "YUYV"):
            raise ValueError(f'pixel_format must be "MJPG" or "YUYV", got {self.pixel_format!r}')
        # WHY a read-only copy: the config is frozen; a caller's dict mutated later must not change it.
        object.__setattr__(self, "controls", _FrozenDict(check_control_names(self.controls)))

    def camera_kwargs(self) -> dict[str, Any]:
        """The constructor arguments both backends take."""

        values = {f.name: getattr(self, f.name) for f in fields(self)}
        values["controls"] = dict(self.controls)
        return values

    def to_dict(self) -> dict[str, Any]:
        """JSON-ready (``mount`` only when it is "auto" or None)."""

        values = self.camera_kwargs()
        values["image_controls"] = None if self.image_controls is None else {
            k: v for k, v in asdict(self.image_controls).items() if v is not None}
        if values["mount"] not in ("auto", None):
            raise ValueError("to_dict() carries mount only as \"auto\" or None")
        return values

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> ObsbotConfig:
        known = {f.name for f in fields(cls)}
        unknown = sorted(set(data) - known)
        if unknown:
            raise ValueError(f"unknown ObsbotConfig keys {unknown}; known: {sorted(known)}")
        values = dict(data)
        if isinstance(values.get("image_controls"), Mapping):
            values["image_controls"] = ImageControls(**values["image_controls"])
        return cls(**values)


class _FrozenDict(dict):
    """A dict that refuses changes (keeps ObsbotConfig frozen all the way down)."""

    def _refuse(self, *_args: Any, **_kwargs: Any) -> None:
        raise TypeError("ObsbotConfig.controls is read-only; build a new config")

    __setitem__ = __delitem__ = clear = pop = popitem = setdefault = update = _refuse  # type: ignore[assignment]

    def __hash__(self) -> int:  # type: ignore[override]
        return hash(tuple(sorted(self.items())))


def make_camera(config: ObsbotConfig | None = None, *, backend: Backend = "real", **twin_only: Any) -> Any:
    """The camera for ``config`` on ``backend`` ("real" or "firmware_twin"; "twin" still works), not yet opened.

    Both answer the same calls (open/close, observe/read, move_to/move_by/center, ptz/limits,
    conf_get/conf_set, ...). ``twin_only`` passes twin-only arguments (``initial_pose``; ``model`` / ``scene``, the
    robot_models physics plugs).
    """

    config = config or ObsbotConfig()
    backend = BACKEND_ALIASES.get(backend, backend)
    if backend == "real":
        if twin_only:
            raise TypeError(f"{sorted(twin_only)} are twin-only arguments")
        from .camera import ObsbotPtzCamera

        return ObsbotPtzCamera.from_config(config)
    if backend == "firmware_twin":
        from .firmware_twin import FirmwareTwin

        return FirmwareTwin(**config.camera_kwargs(), **twin_only)
    raise ValueError(f"backend must be one of {BACKENDS}, got {backend!r}")
