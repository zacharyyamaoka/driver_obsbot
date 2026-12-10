"""D2: the firmware twin replays a recorded real session and answers every request identically.

Recordings live in docs/evidence/. On 2026-12-10 the only real one is the obsbot-net service's move log
(obsbot-moves-real-2026-11-15.jsonl: 10 real gimbal moves from bam_ws's live service, 8 of them requested through it;
it records the pose read back, not the request, so it can show accept-as-is only). A full conf session (tools/record_session.py, replay.PROBES:
clamps, steps, menu holes, inactive) has not been recorded yet; any docs/evidence/obsbot-session-real-*.jsonl is
replayed here automatically once it exists.
"""

from __future__ import annotations

from pathlib import Path

import pytest

from driver_obsbot import ObsbotConfig, make_camera
from driver_obsbot.firmware_twin import reset_twins
from driver_obsbot.replay import Exchange, exchanges_from_moves_log, read_session, replay, run_exchange

EVIDENCE = Path(__file__).resolve().parents[1] / "docs" / "evidence"
MOVES = EVIDENCE / "obsbot-moves-real-2026-11-15.jsonl"
SESSIONS = sorted(EVIDENCE.glob("obsbot-session-real-*.jsonl"))


@pytest.fixture
def twin():
    reset_twins()
    camera = make_camera(ObsbotConfig(device_path="twin:replay", mount=None, image_controls=None),
                         backend="firmware_twin")
    camera.open_controls()
    yield camera
    camera.close()
    reset_twins()


def test_the_real_move_log_replays_identically_on_the_firmware_twin(twin):
    exchanges = exchanges_from_moves_log(MOVES.read_text().splitlines())
    assert len(exchanges) == 8, "every requested move (op goto) is replayed; the 2 external v4l2 rows are not requests"
    assert replay(exchanges, twin) == []


@pytest.mark.parametrize("session", SESSIONS, ids=[path.name for path in SESSIONS])
def test_a_recorded_conf_session_replays_identically(twin, session):
    assert replay(read_session(session), twin) == []


def test_the_harness_catches_a_wrong_answer(twin):
    """The ruler can fail: a doctored recording (a clamp recorded as accepted, a refusal recorded as accepted)."""

    doctored = [Exchange("set", "brightness", 140, reply=140),
                Exchange("set", "auto_exposure", 2, reply=2),
                Exchange("set", "brightness", 60, reply=60)]
    differences = replay(doctored, twin)
    assert len(differences) == 2
    assert differences[0].startswith("#0 set brightness 140: recorded 140; replayed 100")
    assert differences[1] == "#1 set auto_exposure 2: recorded 2; replayed V4l2ControlError errno 22"


def test_an_exchange_round_trips_through_json(twin):
    observed = run_exchange(twin, Exchange("set", "white_balance_temperature_k", 4300))
    assert observed.error == "ControlUnavailableError" and observed.errno == 13 and observed.reply is None
    assert Exchange.from_dict(__import__("json").loads(observed.to_json())) == observed
