"""The OBSBOT driver as robot_models' shared driver rulers see it: one ``DriverSpec`` (robot_models PEP 0008).

    from driver_obsbot.spec import SPEC
    print(SPEC.case().name, [path.name for path in SPEC.sessions()])

tests/test_driver_rulers.py inherits ``robot_models.interfaces.driver_rulers.DriverRulers`` with this spec and gets the
D2+ rulers every driver shares: the CAMERA_RGB conformance suite on the firmware twin's part, every recorded real
session replayed identically, a doctored recording held red, and a twin whose firmware ignores its writes held red.

WHY this driver's own replay (``replay=``) and not robot_models' outside-level one: the OBSBOT's recordings are at the
V4L2 control level (``replay.Exchange``: each conf_set's clamp, step, menu hole, inactive refusal; the service's move
log), which is where the device's answers are; robot_models' format records ``configure`` on the outside.
"""

from __future__ import annotations

import itertools
from pathlib import Path
from typing import Any

from robot_models.interfaces import CAMERA_RGB
from robot_models.interfaces.driver_spec import DriverSpec
from robot_msgs.sensor import CameraSettings

from .config import ObsbotConfig
from .firmware_twin import ControlValue, FirmwareState, SetControl, step, twin_device
from .part import ObsbotPart
from .replay import doctored, read_recording, replay_on_firmware_twin

#: The real recordings (D2): the service's move log and any recorded control session. Only in a checkout.
EVIDENCE = Path(__file__).resolve().parents[2] / "docs" / "evidence"
SESSION_GLOB = "obsbot-*-real-*.jsonl"

_FRESH = itertools.count()


def twin_part() -> ObsbotPart:
    """A fresh part over its own simulated OBSBOT (a device path of its own, so no check sees another's writes), at a
    small stream size and a fast rate so the suite runs in seconds."""

    config = ObsbotConfig(device_path=f"twin:rulers-{next(_FRESH)}", width=64, height=36, rate_hz=1000.0,
                          mount=None, image_controls=None, warmup_frames=0)
    return ObsbotPart("obsbot", config=config)


def real_part() -> ObsbotPart:
    """The real camera behind the same outside (listed for the driver's own gated tests; the rulers never run it)."""

    return ObsbotPart("obsbot", config=ObsbotConfig(mount=None, image_controls=None, warmup_frames=0), backend="real")


def replay_recording(path: Path) -> list[str]:
    """Every request of one real recording that a fresh firmware twin answers differently ([] = identical)."""

    return replay_on_firmware_twin(read_recording(path), device_path=f"twin:replay-{next(_FRESH)}")


def replay_doctored() -> list[str]:
    """The first real recording with its first answer changed: the replay must name it."""

    recordings = sorted(EVIDENCE.glob(SESSION_GLOB))
    if not recordings:
        raise LookupError(f"no real recording in {EVIDENCE} to doctor")
    return replay_on_firmware_twin(doctored(read_recording(recordings[0])), device_path=f"twin:doctored-{next(_FRESH)}")


def ignoring_writes(state: FirmwareState, command: Any, dt: float = 0.0) -> tuple[FirmwareState, Any]:
    """A broken firmware step: it answers every write as held and holds nothing (every other request as the real
    step does)."""

    if isinstance(command, SetControl):
        return state, ControlValue(command.control_id, command.value)
    return step(state, command, dt)


def ignore_firmware_writes(part: ObsbotPart) -> None:
    """``mutate_twin``: swap the part's simulated device's firmware step for :func:`ignoring_writes`."""

    device = twin_device(part.camera.device_path)
    with device.lock:
        device.firmware_step = ignoring_writes


SPEC = DriverSpec(
    name="driver_obsbot",
    contract=CAMERA_RGB,
    parts={"twin": twin_part, "real": real_part},
    replay_bundle=EVIDENCE,
    session_glob=SESSION_GLOB,
    replay=replay_recording,
    doctored_replay=replay_doctored,
    mutate_twin=ignore_firmware_writes,
    # WHY this change: the suite's derived one (half the exposure time) is refused, rightly: exposure is inactive under
    # the camera's default aperture-priority auto exposure. Manual exposure at 20 ms (200 counts) is held as is.
    change=CameraSettings(auto_exposure=False, exposure_time=0.02),
    notes={"replay": "V4L2-level recordings (replay.Exchange) and the obsbot-net move log, docs/evidence/"},
)

__all__ = ["EVIDENCE", "SESSION_GLOB", "SPEC", "ignore_firmware_writes", "ignoring_writes", "real_part",
           "replay_doctored", "replay_recording", "twin_part"]
