"""D2's harness: record a real session of control requests and replies, replay it on the firmware twin, and name
every request the twin answers differently.

A session is JSON lines, one :class:`Exchange` each: the request (``conf_set name value``, ``conf_get name`` or a
gimbal ``goto``), what the device answered (the value it holds afterwards, or the refusal: exception type + errno).
D2 passes when the firmware twin answers every request identically: each accept, reject and clamp. Physics is NOT
compared: a ``goto``'s reply is the COMMANDED pose the control plane reads back at once (``ptz``), never where the
gimbal has slewed to, and frames are not recorded.

``tools/record_session.py`` records one on the real camera (:data:`PROBES`, every value restored afterwards).
``exchanges_from_moves_log`` reads the obsbot-net service's move log (``moves.jsonl``), the only real recording on
disk on 2026-12-10: real gimbal moves, each with the pose before and the pose read back after. That log does not
record the request itself, so its replay takes the read-back pose as the request: it can show "accepted as is",
never a clamp or a refusal.
"""

from __future__ import annotations

import json
from collections.abc import Iterable, Sequence
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Literal

Op = Literal["set", "get", "goto"]


@dataclass(frozen=True)
class Exchange:
    """One request and the device's answer. ``reply`` is None when refused; then ``error`` / ``errno`` say how."""

    op: Op
    name: str | None = None  # the control (set / get)
    request: Any = None  # set: the raw value written; goto: {"pan_deg", "tilt_deg", "zoom"}
    reply: Any = None  # set / get: the raw value held afterwards; goto: the commanded pose read back
    error: str | None = None  # the exception's type name: V4l2ControlError, ControlUnavailableError, KeyError
    errno: int | None = None
    before: Any = None  # goto: the pose the gimbal was commanded to before (placed first on replay)

    def to_json(self) -> str:
        return json.dumps(asdict(self), sort_keys=True)

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> Exchange:
        return cls(**data)


def _pose(state: Any) -> dict[str, float]:
    return {"pan_deg": float(state.pan_deg), "tilt_deg": float(state.tilt_deg), "zoom": int(state.zoom)}


def run_exchange(camera: Any, exchange: Exchange) -> Exchange:
    """Send ``exchange``'s request to ``camera`` (controls open) and return what it answered, as an Exchange."""

    try:
        if exchange.op == "set":
            reply = camera.conf_set(exchange.name, exchange.request)
        elif exchange.op == "get":
            reply = camera.conf_get(exchange.name)
        elif exchange.op == "goto":
            if exchange.before is not None:
                camera.move_to(**exchange.before)
            reply = _pose(camera.move_to(**exchange.request))
        else:
            raise ValueError(f"unknown op {exchange.op!r}")
    except (OSError, KeyError) as refused:
        return Exchange(exchange.op, exchange.name, exchange.request, None, type(refused).__name__,
                        getattr(refused, "errno", None), exchange.before)
    return Exchange(exchange.op, exchange.name, exchange.request, reply, None, None, exchange.before)


def _answer(exchange: Exchange) -> str:
    if exchange.error is None:
        return repr(exchange.reply)
    return exchange.error + ("" if exchange.errno is None else f" errno {exchange.errno}")


def replay(exchanges: Iterable[Exchange], camera: Any) -> list[str]:
    """Every exchange the camera answers differently from the recording, one sentence each; [] = identical."""

    differences = []
    for index, recorded in enumerate(exchanges):
        answered = run_exchange(camera, recorded)
        if (answered.reply, answered.error, answered.errno) != (recorded.reply, recorded.error, recorded.errno):
            what = " ".join(str(part) for part in (recorded.op, recorded.name, recorded.request) if part is not None)
            differences.append(f"#{index} {what}: recorded {_answer(recorded)}; replayed {_answer(answered)}")
    return differences


def read_session(path: Path) -> list[Exchange]:
    return [Exchange.from_dict(json.loads(line)) for line in path.read_text().splitlines() if line.strip()]


def write_session(path: Path, exchanges: Sequence[Exchange]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(exchange.to_json() + "\n" for exchange in exchanges))


def exchanges_from_moves_log(lines: Iterable[str]) -> list[Exchange]:
    """The obsbot-net move log's ``goto`` rows as exchanges (request = the pose read back; see the module doc).
    Its ``v4l2`` rows are moves the service SAW another process make (``external``), not requests: skipped."""

    found = []
    for line in lines:
        if not line.strip():
            continue
        row = json.loads(line)
        if row.get("op") != "goto":
            continue
        after = {"pan_deg": float(row["to"]["pan_deg"]), "tilt_deg": float(row["to"]["tilt_deg"]),
                 "zoom": int(row["to"]["zoom"])}
        before = {"pan_deg": float(row["from"]["pan_deg"]), "tilt_deg": float(row["from"]["tilt_deg"]),
                  "zoom": int(row["from"]["zoom"])}
        found.append(Exchange("goto", request=after, reply=after, before=before))
    return found


def read_recording(path: Path) -> list[Exchange]:
    """Any recording in docs/evidence as exchanges: a control session (``Exchange`` rows) or the service's move log
    (rows with ``from`` / ``to``, read by :func:`exchanges_from_moves_log`)."""

    lines = [line for line in path.read_text().splitlines() if line.strip()]
    if lines and "to" in json.loads(lines[0]):
        return exchanges_from_moves_log(lines)
    return [Exchange.from_dict(json.loads(line)) for line in lines]


def doctored(exchanges: Sequence[Exchange]) -> list[Exchange]:
    """``exchanges`` with the first answer changed to one the device did not give: a refusal recorded as accepted, a
    value or pose recorded off by a little. The replay must name it (robot_models' DriverRulers holds it red)."""

    changed = list(exchanges)
    for index, exchange in enumerate(changed):
        if exchange.error is not None:
            changed[index] = Exchange(exchange.op, exchange.name, exchange.request, exchange.request, None, None,
                                      exchange.before)
        elif isinstance(exchange.reply, dict):
            changed[index] = Exchange(exchange.op, exchange.name, exchange.request,
                                      {**exchange.reply, "pan_deg": exchange.reply["pan_deg"] + 0.5}, None, None,
                                      exchange.before)
        elif isinstance(exchange.reply, int):
            changed[index] = Exchange(exchange.op, exchange.name, exchange.request, exchange.reply + 1, None, None,
                                      exchange.before)
        else:
            continue
        return changed
    raise ValueError("nothing in this recording has an answer to doctor")


def replay_on_firmware_twin(exchanges: Sequence[Exchange], device_path: str = "twin:replay") -> list[str]:
    """:func:`replay` on a firmware twin fresh from power-up at ``device_path`` (controls only, no stream)."""

    from .config import ObsbotConfig, make_camera
    from .firmware_twin import reset_twin

    reset_twin(device_path)
    camera = make_camera(ObsbotConfig(device_path=device_path, mount=None, image_controls=None),
                         backend="firmware_twin")
    camera.open_controls()
    try:
        return replay(exchanges, camera)
    finally:
        camera.close()
        reset_twin(device_path)


#: What tools/record_session.py asks the real camera: each class of answer once or more (accept as is, clamp,
#: round to the step, menu hole, inactive under its master, unknown name), then reads back. Masters are set to
#: manual and back inside the list, so the inactive cases are asked in both states.
PROBES: tuple[Exchange, ...] = (
    Exchange("get", "brightness"),
    Exchange("set", "brightness", 37),
    Exchange("set", "brightness", 140),
    Exchange("set", "brightness", -5),
    Exchange("set", "gain", 0),
    Exchange("set", "gain", 49),
    Exchange("set", "hue", 101),
    Exchange("set", "sharpness", 101),
    Exchange("set", "backlight_compensation", 19),
    Exchange("set", "pan_absolute", 1800),
    Exchange("set", "pan_absolute", 5399),
    Exchange("set", "pan_absolute", 500000),
    Exchange("set", "tilt_absolute", 3600),
    Exchange("set", "tilt_absolute", -400000),
    Exchange("set", "zoom_absolute", 101),
    Exchange("set", "pan_absolute", 0),
    Exchange("set", "tilt_absolute", 0),
    Exchange("set", "zoom_absolute", 0),
    Exchange("set", "power_line_frequency", 3),
    Exchange("set", "power_line_frequency", 1),
    Exchange("set", "auto_exposure", 0),
    Exchange("set", "auto_exposure", 2),
    Exchange("set", "white_balance_temperature_k", 4300),
    Exchange("set", "white_balance_automatic", 0),
    Exchange("set", "white_balance_temperature_k", 4305),
    Exchange("set", "white_balance_temperature_k", 9000),
    Exchange("set", "white_balance_automatic", 1),
    Exchange("set", "exposure_time_absolute", 200),
    Exchange("set", "auto_exposure", 1),
    Exchange("set", "exposure_time_absolute", 200),
    Exchange("set", "exposure_time_absolute", 99999),
    Exchange("set", "auto_exposure", 3),
    Exchange("set", "focus_absolute", 10),
    Exchange("set", "focus_automatic_continuous", 0),
    Exchange("set", "focus_absolute", 10),
    Exchange("set", "focus_automatic_continuous", 1),
    Exchange("set", "exposure", 1),
)

__all__ = ["PROBES", "Exchange", "doctored", "exchanges_from_moves_log", "read_recording", "read_session", "replay",
           "replay_on_firmware_twin", "run_exchange", "write_session"]
