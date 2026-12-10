"""obsbot-net end to end without dora: the CLI and client on a real socket, the real gateway, the node's
service on the twin (net_harness.LoopbackGraph). Plus the wire format and the LAN listener's limits.
"""

from __future__ import annotations

import json
import socket
import time

import pytest

from net_harness import LoopbackGraph
from driver_obsbot.net import cli
from driver_obsbot.net.client import CameraClient, CameraLinkError
from driver_obsbot.net.gateway import CameraGateway, _peer_allowed, _plain
from driver_obsbot.net.protocol import CameraCommand, gateway_address, lan_listen

pytest.importorskip("numpy")
pytest.importorskip("cv2")


# ---- wire format ---------------------------------------------------------------------------------
def test_commands_validate_before_they_reach_the_node():
    with pytest.raises(ValueError):
        CameraCommand(op="fire", sender="x")
    with pytest.raises(ValueError):
        CameraCommand(op="goto", sender="x")  # nothing to go to
    with pytest.raises(ValueError):
        CameraCommand(op="goto", sender="", pan_deg=1.0)  # a move names who sent it
    with pytest.raises(ValueError):
        CameraCommand.from_json('{"op": "goto", "sender": "x", "pan_deg": 1, "lease": "mine"}')
    text = CameraCommand(op="goto", sender="x", seq=3, pan_deg=1.5).to_json()
    assert CameraCommand.from_json(text).pan_deg == 1.5 and "zoom" not in json.loads(text)


def test_gateway_address_defaults_and_overrides(tmp_path):
    assert gateway_address({"OBSBOT_NET_SOCKET": str(tmp_path / "s")}) == ("unix", tmp_path / "s")
    assert gateway_address({"OBSBOT_NET_TCP": "127.0.0.1:5000"}) == ("tcp", ("127.0.0.1", 5000))


def test_lan_listener_binds_a_private_address_and_allows_lan_peers_only():
    assert lan_listen({}) is None
    (host, port), networks = lan_listen({"OBSBOT_NET_LAN": "192.168.1.65:47911"})
    assert (host, port) == ("192.168.1.65", 47911)
    assert _peer_allowed(("192.168.1.66", 50000), networks)
    assert _peer_allowed(("127.0.0.1", 50000), networks)
    assert not _peer_allowed(("192.168.2.9", 50000), networks)
    assert not _peer_allowed(("8.8.8.8", 50000), networks)
    for wildcard_or_public in ("0.0.0.0:47911", "8.8.8.8:47911"):
        with pytest.raises(ValueError):
            lan_listen({"OBSBOT_NET_LAN": wildcard_or_public})
    with pytest.raises(ValueError):
        lan_listen({"OBSBOT_NET_LAN": "192.168.1.65:1", "OBSBOT_NET_LAN_ALLOW": "0.0.0.0/0"})


def test_tcp_gateway_refuses_a_non_loopback_bind():
    with pytest.raises(RuntimeError):
        CameraGateway(("tcp", ("192.168.1.65", 47999))).listen()


def test_dora_metadata_is_made_json_safe():
    import datetime

    meta = _plain({"timestamp": datetime.datetime(2026, 11, 15), "width": 960, "x": object()})
    json.dumps(meta)
    assert meta["width"] == 960 and meta["timestamp"].startswith("2026-11-15")


# ---- end to end ------------------------------------------------------------------------------------
def _run_cli(capsys, graph, *argv):
    code = cli.main(["--socket", str(graph.socket_path), "--sender", "pytest", *argv])
    out = capsys.readouterr().out
    return code, out


def test_status_json_carries_age_and_exits_zero(tmp_path, capsys):
    with LoopbackGraph(tmp_path) as graph:
        deadline = time.monotonic() + 5  # health is 1 Hz: the first one may predate the stream
        while time.monotonic() < deadline:
            code, out = _run_cli(capsys, graph, "status", "--json")
            result = json.loads(out)
            if result["health"]["level"] == "ok":
                break
            time.sleep(0.3)
        assert code == 0 and result["ok"] is True
        assert result["age_s"] is not None and result["age_s"] < 2.0
        assert result["health"]["level"] == "ok"
        assert (result["pan_deg"], result["tilt_deg"], result["zoom"]) == (0.0, 0.0, 0)


def test_status_is_stale_when_the_node_stops_publishing(tmp_path, capsys):
    with LoopbackGraph(tmp_path) as graph:
        time.sleep(0.5)
        graph.stop.set()  # the node goes quiet; the gateway keeps its cached (aging) status
        graph.thread.join()
        time.sleep(0.4)
        code, out = _run_cli(capsys, graph, "status", "--json", "--max-age", "0.2")
        assert code == cli.EXIT_STALE and json.loads(out)["ok"] is False


def test_no_gateway_is_exit_three(tmp_path, capsys):
    code = cli.main(["--socket", str(tmp_path / "nothing.sock"), "status", "--json"])
    assert code == cli.EXIT_NO_LINK
    assert json.loads(capsys.readouterr().out)["ok"] is False


def test_snapshot_from_the_gateway_cache(tmp_path, capsys):
    with LoopbackGraph(tmp_path) as graph:
        out_path = tmp_path / "snap.jpg"
        code, out = _run_cli(capsys, graph, "snapshot", "--out", str(out_path))
        result = json.loads(out)
        assert code == 0 and result["image"] == str(out_path)
        assert out_path.read_bytes()[:2] == b"\xff\xd8"
        assert result["source"] == "gateway cache"


def test_full_snapshot_goes_to_the_node(tmp_path, capsys):
    with LoopbackGraph(tmp_path, capture="1280x720@10") as graph:
        code, out = _run_cli(capsys, graph, "snapshot", "--full", "--out", str(tmp_path / "f.jpg"))
        result = json.loads(out)
        assert code == 0 and (result["width"], result["height"]) == (1280, 720)


def test_goto_returns_a_picture_taken_after_the_gimbal_settled(tmp_path, capsys):
    with LoopbackGraph(tmp_path) as graph:
        started = time.time()
        code, out = _run_cli(capsys, graph, "goto", "--pan", "30", "--tilt", "-10", "--zoom",
                             "20", "--settle", "0.6", "--out", str(tmp_path / "g.jpg"))
        result = json.loads(out)
        assert code == 0 and result["ok"]
        assert (result["pan_deg"], result["tilt_deg"], result["zoom"]) == (30.0, -10.0, 20)
        assert result["captured_wall"] > started + 0.5  # after the settle, never the old view
        assert result["frame_pan_deg"] == 30.0
        moves = [json.loads(line) for line in (tmp_path / "moves.jsonl").read_text().splitlines()]
        assert moves[-1]["by"] == "pytest"


def test_look_and_zoom_are_relative(tmp_path, capsys):
    with LoopbackGraph(tmp_path) as graph:
        _run_cli(capsys, graph, "look", "right", "--degrees", "12", "--no-image")
        code, out = _run_cli(capsys, graph, "zoom", "in", "--no-image")
        result = json.loads(out)
        assert code == 0 and result["zoom"] == 20 and result["moves_seq"] == 2


def test_bad_command_line_is_refused_not_relayed(tmp_path):
    with LoopbackGraph(tmp_path) as graph:
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.connect(str(graph.socket_path))
        client = CameraClient("pytest", sock=sock)
        client.send_raw('{"op": "goto", "sender": "pytest"}')  # nothing to go to
        reply = client.wait_reply(-1, 3.0)
        assert reply is not None and not reply.accepted and "bad command" in reply.reason
        client.close()
        assert graph.service.moves_seq == 0


def test_image_subscribers_get_the_stream(tmp_path):
    with LoopbackGraph(tmp_path) as graph:
        client = CameraClient("viewer", ("unix", graph.socket_path), images=True)
        seen: list[int] = []
        client.on_image = lambda meta, jpeg: seen.append(meta["seq"])
        deadline = time.monotonic() + 3
        while len(seen) < 5 and time.monotonic() < deadline:
            client.pump(0.1)
        client.close()
        assert len(seen) >= 5 and seen == sorted(seen)


def test_two_clients_and_last_writer_wins(tmp_path):
    with LoopbackGraph(tmp_path) as graph:
        first = CameraClient("agent-a", ("unix", graph.socket_path))
        second = CameraClient("agent-b", ("unix", graph.socket_path))
        assert first.request("goto", pan_deg=10.0).accepted
        assert second.request("goto", pan_deg=-10.0).accepted  # no lease: never refused
        first.close()
        second.close()
        assert graph.service.last_move["by"] == "agent-b"
        assert graph.service.moves_seq == 2


def test_lan_listener_serves_a_tcp_client(tmp_path):
    lan = (("127.0.0.1", 0), ())  # port 0: any free port; loopback is always allowed
    with LoopbackGraph(tmp_path, lan=lan) as graph:
        port = graph.gateway.lan_server.getsockname()[1]
        client = CameraClient("lan-peer", ("tcp", ("127.0.0.1", port)))
        assert client.wait_status(3.0)
        meta, jpeg = client.snapshot()
        assert jpeg[:2] == b"\xff\xd8" and meta["width"] == 640
        client.close()


def test_client_without_gateway_raises_link_error(tmp_path):
    with pytest.raises(CameraLinkError):
        CameraClient("x", ("unix", tmp_path / "none.sock"))


def test_a_missing_lan_address_never_takes_the_local_socket_down(tmp_path):
    lan = (("192.0.2.1", 47998), ())  # TEST-NET-1: not an address of this host, so the bind fails
    gateway = CameraGateway(("unix", tmp_path / "g.sock"), lan=lan, log=lambda _t: None)
    gateway.listen()
    try:
        assert gateway.lan_server is None and (tmp_path / "g.sock").exists()
        socket.socket(socket.AF_UNIX).connect(str(tmp_path / "g.sock"))
    finally:
        gateway.close()



def test_goto_reports_the_pose_after_the_move_not_a_stale_state(capsys):
    """2026-11-15 Windows check: 'goto 0/0/0 --no-image' printed pan 10, the state cached before the move (the reply
    said 0; the state line after it had not been read yet). The reply's pose wins over any older state."""

    from driver_obsbot.net.protocol import CameraReply

    class StaleClient:
        state = {"pan_deg": 10.0, "tilt_deg": 0.0, "zoom": 0, "moves_seq": 5, "wall": 1000.0}

        def wait_status(self, timeout):
            return True

        def request(self, op, timeout, **fields):
            return CameraReply(seq=1, sender="t", op=op, accepted=True, pan_deg=0.0, tilt_deg=0.0, zoom=0,
                               settle_until_wall=1001.8, moves_seq=6, wall=1001.0)

    arguments = cli.build_parser().parse_args(["goto", "--pan", "0", "--tilt", "0", "--zoom", "0", "--no-image"])
    assert cli.command_goto(StaleClient(), arguments) == 0
    result = json.loads(capsys.readouterr().out)
    assert (result["pan_deg"], result["tilt_deg"], result["zoom"], result["moves_seq"]) == (0.0, 0.0, 0, 6)


def test_main_leaves_no_watchdog_or_signal_handler_behind(tmp_path, capsys):
    """cli.main called in-process (as these tests and any embedding caller do) must not leave its os._exit watchdog
    armed or its SIGINT/SIGTERM handlers installed: under load the suite ran past the watchdog's deadline and the
    timer killed the whole pytest process with exit 3 (2026-12-10)."""
    import signal
    import threading

    before = {signal.SIGINT: signal.getsignal(signal.SIGINT), signal.SIGTERM: signal.getsignal(signal.SIGTERM)}
    timers_before = {thread for thread in threading.enumerate() if isinstance(thread, threading.Timer)}
    assert cli.main(["--socket", str(tmp_path / "nothing.sock"), "status", "--json"]) == cli.EXIT_NO_LINK
    capsys.readouterr()
    left = [thread for thread in threading.enumerate()
            if isinstance(thread, threading.Timer) and thread not in timers_before and thread.is_alive()]
    for thread in left:
        thread.join(timeout=1.0)
    assert not [thread for thread in left if thread.is_alive()], "the watchdog timer outlived main()"
    assert {name: signal.getsignal(name) for name in before} == before, "main() left its signal handlers installed"
