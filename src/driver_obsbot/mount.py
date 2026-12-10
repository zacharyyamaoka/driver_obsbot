"""How a camera is mounted: the picture turn and the control mapping, per camera.

Standard library only, like the control plane.

Zach, 2026-11-13: "always make it feel like the camera is looking at the scene
vertically even if the base has been moved (so the controls stay the same, but
the image is changed so that it feels like you are looking at it vertically)."

Two corrections, kept **independent** because the hardware does not couple
them.  Measured 2026-11-13 with the camera hung upside down: the OBSBOT
firmware already flips the delivered picture upright, but not the gimbal axes.
In the delivered 1280x720 picture a +6 deg pan slid the content by
(+83.2, +1.2) px and a +6 deg tilt by (-0.4, -84.7) px -- both backwards from an
upright mount (docs/Log.md, Finding 4: +pan slides content left, +tilt slides it
down).  So that mount needs no picture turn but a 180 deg control correction.

* ``picture_rotation_deg`` -- the clockwise turn the driver applies to every
  frame (0, 90, 180, 270).
* ``controls`` -- a signed permutation ``M`` with ``view = M @ device`` for
  ``(pan, tilt)`` in degrees, where *device* is the gimbal in the driver's own
  convention (:data:`~driver_obsbot.camera.PAN_SIGN`) and *view* is what a
  caller of :class:`~driver_obsbot.ObsbotPtzCamera` sees: positive pan
  slides the delivered picture's content left, positive tilt slides it down.

The mount is one shared config per camera, so the viewer, the agent CLI and a
frame tap all apply the same transform: ``mounts.json`` under
``$XDG_CONFIG_HOME/obsbot-ptz-camera/``, keyed by
:func:`~driver_obsbot.discovery.camera_key`::

    {"port:1-2": {"picture_rotation_deg": 0, "controls": [[-1, 0], [0, -1]],
                  "label": "OBSBOT Tiny 4K (USB2.1) S/N 1-2"}}
"""

from __future__ import annotations

import json
import os
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from .types import PtzLimits

Controls = tuple[tuple[int, int], tuple[int, int]]

PICTURE_ROTATIONS = (0, 90, 180, 270)

#: Image shift below which a nudge is not read as motion.  A 4 deg nudge moves
#: the picture about 55 px at zoom 0 in a 1280-px frame (optics.py), and phase
#: correlation reads a still scene within about 1.5 px.
MIN_READABLE_SHIFT_PX = 8.0

_IDENTITY_CONTROLS: Controls = ((1, 0), (0, 1))


def _validated_controls(controls: Any) -> Controls:
    try:
        rows = tuple(tuple(int(value) for value in row) for row in controls)
        exact = all(float(value) == int(value) for row in controls for value in row)
    except (TypeError, ValueError):
        raise ValueError(f"controls must be a 2x2 matrix, got {controls!r}") from None
    if len(rows) != 2 or any(len(row) != 2 for row in rows) or not exact:
        raise ValueError(f"controls must be a 2x2 integer matrix, got {controls!r}")
    columns = tuple(zip(*rows, strict=True))
    for line in (*rows, *columns):
        if sorted(abs(value) for value in line) != [0, 1]:
            raise ValueError(
                f"controls must be a signed permutation (one +1 or -1 in every row and "
                f"column), got {controls!r}"
            )
    return (rows[0], rows[1])  # type: ignore[return-value]


@dataclass(frozen=True)
class CameraMount:
    """One camera's mount: the picture turn, and which way its controls run."""

    picture_rotation_deg: int = 0
    controls: Controls = _IDENTITY_CONTROLS

    def __post_init__(self) -> None:
        try:
            rotation = int(self.picture_rotation_deg)
        except (TypeError, ValueError):
            rotation = -1
        if rotation not in PICTURE_ROTATIONS or rotation != self.picture_rotation_deg:
            raise ValueError(
                f"picture_rotation_deg must be one of {PICTURE_ROTATIONS}, "
                f"got {self.picture_rotation_deg!r}"
            )
        object.__setattr__(self, "picture_rotation_deg", rotation)
        object.__setattr__(self, "controls", _validated_controls(self.controls))

    @property
    def is_identity(self) -> bool:
        return self.picture_rotation_deg == 0 and self.controls == _IDENTITY_CONTROLS

    def view_from_device(self, pan_deg: float, tilt_deg: float) -> tuple[float, float]:
        """``view = M @ device``."""

        (a, b), (c, d) = self.controls
        return (a * pan_deg + b * tilt_deg, c * pan_deg + d * tilt_deg)

    def device_from_view(self, pan_deg: float, tilt_deg: float) -> tuple[float, float]:
        """``device = Mᵀ @ view`` -- a signed permutation is its own inverse's transpose."""

        (a, b), (c, d) = self.controls
        return (a * pan_deg + c * tilt_deg, b * pan_deg + d * tilt_deg)

    def device_axis(self, view_axis: int) -> tuple[int, int]:
        """``(device axis, sign)`` that view axis ``view_axis`` (0 pan, 1 tilt) moves."""

        row = self.controls[view_axis]
        axis = 0 if row[0] else 1
        return axis, row[axis]

    def view_limits(self, device: PtzLimits) -> PtzLimits:
        """The device's travel limits in the view frame.

        Each view axis takes the range and step of the device axis it drives,
        negated and re-sorted when the mapping runs it backwards.
        """

        ranges = (
            (device.pan_min_deg, device.pan_max_deg, device.pan_step_deg),
            (device.tilt_min_deg, device.tilt_max_deg, device.tilt_step_deg),
        )
        view = []
        for view_axis in (0, 1):
            axis, sign = self.device_axis(view_axis)
            low, high, step = ranges[axis]
            bounds = sorted((sign * low, sign * high))
            view.append((bounds[0], bounds[1], step))
        return PtzLimits(
            pan_min_deg=view[0][0],
            pan_max_deg=view[0][1],
            pan_step_deg=view[0][2],
            tilt_min_deg=view[1][0],
            tilt_max_deg=view[1][1],
            tilt_step_deg=view[1][2],
            zoom_min=device.zoom_min,
            zoom_max=device.zoom_max,
        )

    def view_size(self, width: int, height: int) -> tuple[int, int]:
        """Size of the delivered picture for a ``width`` x ``height`` device frame."""

        if self.picture_rotation_deg in (90, 270):
            return (height, width)
        return (width, height)

    def as_json(self) -> dict[str, Any]:
        return {
            "picture_rotation_deg": self.picture_rotation_deg,
            "controls": [list(row) for row in self.controls],
        }

    @classmethod
    def from_json(cls, data: Any) -> CameraMount:
        if not isinstance(data, dict):
            raise ValueError(f"a mount must be a JSON object, got {data!r}")
        return cls(
            picture_rotation_deg=data.get("picture_rotation_deg", 0),
            controls=data.get("controls", _IDENTITY_CONTROLS),
        )


IDENTITY = CameraMount()

#: Every signed permutation, in words for a person (the viewer's Controls row).
#: The turns name how the camera's base is rolled, seen from behind the camera:
#: base rolled clockwise -> the gimbal's +tilt aims the view right and its +pan
#: aims the view down, which is M = ((0, 1), (-1, 0)), a clockwise rotation.
CONTROLS_IN_WORDS: dict[Controls, str] = {
    ((1, 0), (0, 1)): "normal",
    ((-1, 0), (0, -1)): "inverted",
    ((0, 1), (-1, 0)): "turned 90° clockwise",
    ((0, -1), (1, 0)): "turned 90° counter-clockwise",
    ((-1, 0), (0, 1)): "pan reversed",
    ((1, 0), (0, -1)): "tilt reversed",
    ((0, 1), (1, 0)): "pan and tilt swapped",
    ((0, -1), (-1, 0)): "pan and tilt swapped and reversed",
}


def describe_controls(controls: Controls) -> str:
    return CONTROLS_IN_WORDS[_validated_controls(controls)]


def _unit_axis(shift: tuple[float, float], name: str) -> tuple[int, int]:
    """View change for a +device nudge that slid the picture by ``shift``, snapped.

    Content sliding left (dx < 0) is a positive view pan; sliding down (dy > 0)
    is a positive view tilt.
    """

    dx, dy = (float(value) for value in shift)
    view_pan, view_tilt = -dx, dy
    if (view_pan * view_pan + view_tilt * view_tilt) ** 0.5 < MIN_READABLE_SHIFT_PX:
        raise ValueError(
            f"the {name} nudge moved the picture only ({dx:+.1f}, {dy:+.1f}) px, too little "
            f"to read (needs {MIN_READABLE_SHIFT_PX:.0f} px)"
        )
    if abs(view_pan) >= abs(view_tilt):
        return (1 if view_pan > 0 else -1, 0)
    return (0, 1 if view_tilt > 0 else -1)


def controls_from_shifts(
    pan_shift: tuple[float, float], tilt_shift: tuple[float, float]
) -> Controls:
    """The control mapping from how the picture slid for a +pan and a +tilt nudge.

    ``pan_shift`` and ``tilt_shift`` are the ``(dx, dy)`` image shifts, in the
    already-rotated picture, for a positive *device* pan and a positive device
    tilt nudge (phase correlation of before -> after).  Column ``j`` of the
    result is the view change per unit of device axis ``j``.
    """

    pan_column = _unit_axis(pan_shift, "pan")
    tilt_column = _unit_axis(tilt_shift, "tilt")
    controls = (
        (pan_column[0], tilt_column[0]),
        (pan_column[1], tilt_column[1]),
    )
    try:
        return _validated_controls(controls)
    except ValueError:
        raise ValueError(
            f"pan and tilt both moved the picture along the same axis (pan {pan_shift}, "
            f"tilt {tilt_shift}); the measurement cannot tell the controls apart"
        ) from None


# --------------------------------------------------------------------- config


def default_mount_path() -> Path:
    base = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config")
    return base / "obsbot-ptz-camera" / "mounts.json"


def _read_raw(path: Path) -> dict[str, Any]:
    try:
        data = json.loads(path.read_text())
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def load_mounts(path: Path | None = None) -> dict[str, CameraMount]:
    """Every saved mount by camera key; a missing or broken file is ``{}``, never an error.

    WHY never raise: the mount is read on every camera open, and a hand-edited
    file with a typo must not stop the camera from streaming. A bad entry is
    skipped and that camera falls back to the identity mount.
    """

    mounts: dict[str, CameraMount] = {}
    for key, entry in _read_raw(path or default_mount_path()).items():
        try:
            mounts[str(key)] = CameraMount.from_json(entry)
        except (TypeError, ValueError):
            continue
    return mounts


def save_mount(
    key: str, mount: CameraMount, path: Path | None = None, label: str | None = None
) -> None:
    """Write one camera's mount, keeping every other camera's entry as it was.

    Atomic (temporary file + ``os.replace``), so a reader in another process
    never sees half a file.  ``label=None`` keeps the label already saved.
    """

    path = path or default_mount_path()
    data = _read_raw(path)
    previous = data.get(key)
    entry = mount.as_json()
    if label is not None:
        entry["label"] = label
    elif isinstance(previous, dict) and "label" in previous:
        entry["label"] = previous["label"]
    data[key] = entry

    path.parent.mkdir(parents=True, exist_ok=True)
    handle, temporary = tempfile.mkstemp(prefix=path.name + ".", suffix=".tmp", dir=path.parent)
    try:
        with os.fdopen(handle, "w") as stream:
            json.dump(data, stream, indent=2)
            stream.write("\n")
        os.replace(temporary, path)
    except BaseException:
        try:
            os.unlink(temporary)
        except OSError:
            pass
        raise


def mount_for(key: str, path: Path | None = None) -> CameraMount:
    """The saved mount for camera ``key``, or :data:`IDENTITY` when none is saved."""

    return load_mounts(path).get(key, IDENTITY)
