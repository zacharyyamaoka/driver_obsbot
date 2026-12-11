"""The OBSBOT driver as robot_models' shared driver rulers see it: one ``DriverSpec`` (robot_models PEP 0008).

    from driver_obsbot.spec import SPEC
    print(SPEC.case().name, [path.name for path in SPEC.sessions()])

tests/test_driver_rulers.py inherits ``robot_models.interfaces.driver_rulers.DriverRulers`` with this spec and gets the
D2+ rulers every driver shares: the CAMERA_RGB conformance suite on the firmware twin's part, every recorded real
session replayed identically, a doctored recording held red, and a twin whose firmware ignores its writes held red.

WHY this driver's own replay (``replay=``) and not robot_models' outside-level one: the OBSBOT's recordings are at the
V4L2 control level (``replay.Exchange``: each conf_set's clamp, step, menu hole, inactive refusal; the service's move
log), which is where the device's answers are; robot_models' format records ``configure`` on the outside.

The INNER seams (robot_models PEP 0011; Zach, 2026-12-10: "there is a contract between the driver and the physics model.
That allows us to just switch in and out the model and the driver doesn't care"): ``SPEC.inner`` is the optics behind
``CAMERA_MODEL`` as the twin builds them, and :data:`GIMBAL_SPEC` (the same driver, its other seam) one gimbal axis
behind ``JOINT_MODEL``. WHY two specs: a ``DriverSpec`` names one inner seam, and the OBSBOT's twin pushes on two.
"""

from __future__ import annotations

import dataclasses
import itertools
from pathlib import Path
from typing import Any

from robot_models.interfaces import CAMERA_RGB
from robot_models.interfaces.camera_model import CAMERA_MODEL
from robot_models.interfaces.driver_spec import DriverSpec
from robot_models.interfaces.joint_model import JOINT_MODEL
from robot_models.joint_model import RigidJointModel
from robot_models.sensors.camera_model import IdealScene
from robot_msgs.sensor import CameraSettings

from .config import ObsbotConfig
from .firmware_twin import ControlValue, FirmwareState, SetControl, axis_part, optics_part, step, twin_device
from .optics import pinhole_model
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


def twin_optics_part() -> Any:
    """The twin's default optics behind ``CAMERA_MODEL``, as a fresh simulated device builds them: the family's
    measured lens at the rulers' small stream size, looking at the default ``IdealScene``."""

    return optics_part(pinhole_model(64, 36), IdealScene())


def twin_gimbal_axis_part() -> Any:
    """The twin's default pan axis behind ``JOINT_MODEL``, as a fresh simulated device builds it."""

    return axis_part(RigidJointModel(), "pan")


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
    inner=twin_optics_part,
    inner_contract=CAMERA_MODEL,
    # WHY this refusal: CameraInfo is changed as a whole value, so the suite cannot derive one; the pinhole model renders
    # plumb_bob distortion only, and an equidistant (fisheye) lens is optics it must refuse, changing nothing.
    inner_refused=dataclasses.replace(pinhole_model(64, 36).camera_info(frame_id="obsbot_optical"),
                                      distortion_model="equidistant"),
)

def d1_codec() -> Any:
    """``DriverSpec.messages``: this driver's D1 codec (:func:`driver_obsbot.codec.codec`), or None where robot_drivers
    (the rulers' package, not a runtime dependency) is not installed.

    WHY optional: the driver's own environment pins a robot_models whose DriverSpec predates ``messages``; the registry's
    gate runs these rulers with robot_drivers on top (``robot-drivers status --run``), where D1 is judged."""

    try:
        from .codec import codec  # noqa: PLC0415
        return codec()
    except ModuleNotFoundError as missing:
        if (missing.name or "").split(".")[0] != "robot_drivers":
            raise
        return None


if "messages" in {field.name for field in dataclasses.fields(DriverSpec)}:
    SPEC = dataclasses.replace(SPEC, messages=d1_codec())

#: The same driver as its gimbal's seam sees it: one axis behind JOINT_MODEL (tests/test_inner_seams.py runs its rulers).
GIMBAL_SPEC = dataclasses.replace(SPEC, name="driver_obsbot gimbal", inner=twin_gimbal_axis_part,
                                  inner_contract=JOINT_MODEL, inner_change=None, inner_refused=None)

__all__ = ["EVIDENCE", "GIMBAL_SPEC", "SESSION_GLOB", "SPEC", "d1_codec", "ignore_firmware_writes", "ignoring_writes",
           "real_part", "replay_doctored", "replay_recording", "twin_gimbal_axis_part", "twin_optics_part", "twin_part"]
