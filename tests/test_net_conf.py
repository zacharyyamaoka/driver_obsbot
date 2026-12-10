"""Config over the network: conf_list / conf_get / conf_set through the Service, and through the real gateway
and the ``obsbot-net conf`` CLI on a real socket, on the twin. The camera decides acceptance; the network only
carries the answer.
"""

from __future__ import annotations

import json

import pytest

from driver_obsbot.dora_node import CameraService, NodeConfig
from driver_obsbot.net import cli
from driver_obsbot.net.protocol import OPS, CameraCommand, CameraReply, parse_known
from driver_obsbot.twin import ObsbotPtzCameraTwin, reset_twins
from net_harness import LoopbackGraph

pytest.importorskip("numpy")
pytest.importorskip("cv2")

DEVICE = "twin:conf"


@pytest.fixture(autouse=True)
def _fresh_twins():
    reset_twins()
    yield
    reset_twins()


def _service(tmp_path) -> CameraService:
    return CameraService(NodeConfig(device=DEVICE, width=320, height=180, rate_hz=10.0, tap_dir=tmp_path / "tap",
                                    tap_always=True, moves_log=tmp_path / "moves.jsonl", twin=True),
                         camera_factory=ObsbotPtzCameraTwin, log=lambda _t: None)


def _reply(outputs) -> dict:
    replies = [json.loads(payload) for kind, payload, _ in outputs if kind == "reply"]
    assert len(replies) == 1, outputs
    return replies[0]


# ---- wire format -------------------------------------------------------------------------------------------
def test_conf_commands_validate():
    assert {"conf_list", "conf_get", "conf_set"} <= set(OPS)
    with pytest.raises(ValueError, match="needs control"):
        CameraCommand(op="conf_get", sender="x")
    with pytest.raises(ValueError, match="integer value"):
        CameraCommand(op="conf_set", sender="x", control="brightness", value=1.5)
    with pytest.raises(ValueError, match="integer value"):
        CameraCommand(op="conf_set", sender="x", control="brightness", value=True)
    text = CameraCommand(op="conf_set", sender="x", control="brightness", value=40).to_json()
    assert CameraCommand.from_json(text).value == 40


def test_a_reply_with_conf_keys_still_parses_for_an_older_reader():
    # An older reader knows only the obsbot-net/1 keys it was built with; parse_known drops the rest.
    reply = json.loads(CameraReply(seq=1, sender="x", op="conf_get", accepted=True, control="gain",
                                   value=3).to_json())
    older_keys = {"seq", "sender", "op", "accepted", "reason", "pan_deg", "tilt_deg", "zoom",
                  "settle_until_wall", "moves_seq", "wall", "version"}
    assert set(reply) - older_keys == {"control", "value", "controls"}
    assert parse_known(CameraReply, reply).value == 3


# ---- the Service (no dora) -----------------------------------------------------------------------------------
def test_service_conf_set_clamps_and_reports_what_the_camera_holds(tmp_path):
    service = _service(tmp_path)
    try:
        reply = _reply(service.handle(CameraCommand(op="conf_set", sender="t", seq=1, control="brightness",
                                                    value=300)))
        assert reply["accepted"] and reply["value"] == 100
        assert "holds 100 (asked 300)" in reply["reason"]
        reply = _reply(service.handle(CameraCommand(op="conf_get", sender="t", seq=2, control="brightness")))
        assert reply["value"] == 100
    finally:
        service.close()


def test_service_conf_set_refusals_keep_the_camera(tmp_path):
    service = _service(tmp_path)
    try:
        hole = _reply(service.handle(CameraCommand(op="conf_set", sender="t", seq=1, control="auto_exposure",
                                                   value=2)))
        assert not hole["accepted"] and "refused by the camera" in hole["reason"]
        inactive = _reply(service.handle(CameraCommand(op="conf_set", sender="t", seq=2,
                                                       control="white_balance_temperature_k", value=4000)))
        assert not inactive["accepted"] and "not writable" in inactive["reason"]
        unknown = _reply(service.handle(CameraCommand(op="conf_get", sender="t", seq=3, control="nope")))
        assert not unknown["accepted"] and "unknown control 'nope'" in unknown["reason"]
        assert service.control is not None, "a refused value is not a lost camera"
    finally:
        service.close()


def test_service_conf_set_on_pan_is_a_logged_move_not_an_external_one(tmp_path):
    service = _service(tmp_path)
    try:
        service.poll_pose()
        outputs = service.handle(CameraCommand(op="conf_set", sender="t", seq=1, control="pan_absolute",
                                               value=72000, reason="raw test"))
        reply = _reply(outputs)
        assert reply["accepted"] and reply["value"] == 72000
        assert reply["pan_deg"] == -20.0 and reply["moves_seq"] == 1
        state = json.loads(next(payload for kind, payload, _ in outputs if kind == "state"))
        assert state["last_move"]["by"] == "t" and state["last_move"]["op"] == "conf_set"
        assert state["last_move"]["external"] is False
        service.poll_pose()
        assert service.moves_seq == 1, "the node's own write is never counted again as external"
    finally:
        service.close()


def test_service_conf_list_is_the_whole_table(tmp_path):
    service = _service(tmp_path)
    try:
        reply = _reply(service.handle(CameraCommand(op="conf_list", sender="t", seq=1)))
        assert reply["accepted"] and len(reply["controls"]) == 17
        assert reply["controls"]["white_balance_temperature_k"]["inactive"] is True
    finally:
        service.close()


# ---- through the gateway and the CLI ---------------------------------------------------------------------------
def _run_cli(capsys, graph, *argv):
    code = cli.main(["--socket", str(graph.socket_path), "--sender", "pytest", *argv])
    return code, json.loads(capsys.readouterr().out)


def test_cli_conf_set_get_and_list(tmp_path, capsys):
    with LoopbackGraph(tmp_path) as graph:
        code, result = _run_cli(capsys, graph, "conf", "set", "brightness", "300")
        assert code == cli.EXIT_OK and result["ok"]
        assert (result["control"], result["requested"], result["value"]) == ("brightness", 300, 100)

        code, result = _run_cli(capsys, graph, "conf", "get", "brightness")
        assert code == cli.EXIT_OK and result["value"] == 100

        code, result = _run_cli(capsys, graph, "conf", "list")
        assert code == cli.EXIT_OK and result["controls"]["pan_absolute"]["step"] == 3600


def test_cli_conf_refusal_is_exit_two_with_the_reason(tmp_path, capsys):
    with LoopbackGraph(tmp_path) as graph:
        code, result = _run_cli(capsys, graph, "conf", "set", "auto_exposure", "2")
        assert code == cli.EXIT_REFUSED and not result["ok"]
        assert "Invalid argument" in result["error"]
        code, result = _run_cli(capsys, graph, "conf", "set", "white_balance_automatic", "0")
        assert code == cli.EXIT_OK
        code, result = _run_cli(capsys, graph, "conf", "set", "white_balance_temperature_k", "4000")
        assert code == cli.EXIT_OK and result["value"] == 4000
        code, result = _run_cli(capsys, graph, "conf", "set", "brightness", "bright")
        assert code == cli.EXIT_REFUSED and "integer VALUE" in result["error"]


def test_cli_conf_set_negative_value_moves_the_gimbal(tmp_path, capsys):
    with LoopbackGraph(tmp_path) as graph:
        code, result = _run_cli(capsys, graph, "conf", "set", "pan_absolute", "-36000")
        assert code == cli.EXIT_OK and result["value"] == -36000 and result["moves_seq"] == 1
        code, status = _run_cli(capsys, graph, "goto", "--zoom", "0", "--no-image", "--settle", "0")
        assert status["pan_deg"] == 10.0  # raw -10 deg aims RIGHT: +10 in the API
