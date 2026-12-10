"""obsbot_node's service on the camera's twin: what the dora node publishes and does, with no dora and no
camera. The rules under test are the ones other sessions depend on:

- a start or restart never moves the camera or rewrites its image controls (the arm cell's view);
- the Data Recorder's tap keeps obsbot-tap's bytes and sidecar (FrameTap, written atomically);
- every move is logged with its sender, and a move made around the node is detected as external;
- no picture (stream held elsewhere) still leaves pan / tilt / zoom working, and health says why.
"""

from __future__ import annotations

import json
import time

import pytest

from driver_obsbot.dora_node import CameraService, NodeConfig
from driver_obsbot.net.protocol import CameraCommand
from driver_obsbot.twin import ObsbotPtzCameraTwin, reset_twins, twin_device
from driver_obsbot.types import PtzState

numpy = pytest.importorskip("numpy")
cv2 = pytest.importorskip("cv2")

DEVICE = "twin:test"


def _service(tmp_path, **overrides) -> CameraService:
    config = dict(device=DEVICE, width=640, height=360, rate_hz=15.0, tap_dir=tmp_path / "tap",
                  tap_always=True, moves_log=tmp_path / "moves.jsonl", twin=True)
    config.update(overrides)
    calls: list[dict] = []

    def factory(device_path=None, **kwargs):
        calls.append({"device_path": device_path, **kwargs})
        return ObsbotPtzCameraTwin(device_path, **kwargs)

    service = CameraService(NodeConfig(**config), camera_factory=factory, log=lambda _t: None)
    service.factory_calls = calls
    return service


def _wait(predicate, timeout=8.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.05)
    return False


def _outputs(service, kind):
    return [output for output in service.tick() if output[0] == kind]


@pytest.fixture(autouse=True)
def _fresh_twins():
    reset_twins()
    yield
    reset_twins()


def test_start_never_moves_the_camera_nor_touches_image_controls(tmp_path):
    # The camera already looks somewhere on purpose (the arm cell); a node (re)start keeps it there.
    device = twin_device(DEVICE)
    device.pan, device.tilt, device.zoom = -30.0, -26.0, 0.0
    device.target = [-30.0, -26.0, 0.0]
    service = _service(tmp_path)
    service.start()
    try:
        assert _wait(lambda: service._latest is not None)
        service._next_state = 0.0
        state = json.loads(_outputs(service, "state")[0][1])
        assert (state["pan_deg"], state["tilt_deg"], state["zoom"]) == (-30.0, -26.0, 0)
        assert device.target == [-30.0, -26.0, 0.0]
        assert state["moves_seq"] == 0 and state["last_move"] is None
        # Both camera objects were opened with image_controls=None (no re-baselining on start).
        assert service.factory_calls and all(call["image_controls"] is None
                                             for call in service.factory_calls)
    finally:
        service.close()


def test_image_topic_is_a_960_capped_jpeg_with_dora_hub_metadata(tmp_path):
    service = _service(tmp_path, width=1920, height=1080, rate_hz=10.0)
    service.start()
    try:
        assert _wait(lambda: service._latest is not None, timeout=15)
        service._next_image = 0.0
        (_, jpeg, meta), = _outputs(service, "image")
        assert jpeg[:2] == b"\xff\xd8" and jpeg[-2:] == b"\xff\xd9"
        assert (meta["encoding"], meta["primitive"]) == ("jpeg", "image")
        assert (meta["width"], meta["height"]) == (960, 540)
        decoded = cv2.imdecode(numpy.frombuffer(jpeg, numpy.uint8), cv2.IMREAD_COLOR)
        assert decoded.shape == (540, 960, 3)
        assert {"wall", "seq", "pan_deg", "tilt_deg", "zoom"} <= set(meta)
    finally:
        service.close()


def test_tap_keeps_obsbot_taps_files_and_sidecar(tmp_path):
    service = _service(tmp_path, width=1920, height=1080, rate_hz=10.0)
    service.start()
    try:
        tap = tmp_path / "tap" / "obsbot.jpg"
        assert _wait(lambda: tap.exists() and tap.with_suffix(".json").exists(), timeout=15)
        side = json.loads(tap.with_suffix(".json").read_text())
        # obsbot-tap's sidecar keys, exactly (tap.py; the recorder reads only the jpg, others the json)
        assert set(side) == {"wall", "width", "height", "pan_deg", "tilt_deg", "zoom", "device",
                             "usb_port", "seq"}
        assert (side["width"], side["height"]) == (960, 540)
        data = tap.read_bytes()
        assert data[:2] == b"\xff\xd8" and data[-2:] == b"\xff\xd9"  # SOI/EOI: the recorder's check
        assert not list(tap.parent.glob(".obsbot.jpg.*")), "atomic writes leave no temp files"
    finally:
        service.close()


def test_a_move_is_logged_with_its_sender_and_answered_with_settle_time(tmp_path):
    service = _service(tmp_path)
    service.start()
    try:
        service.handle(CameraCommand(op="goto", sender="zach", seq=7, pan_deg=25.0,
                                     tilt_deg=-10.0, zoom=30, reason="look at the claw"))
        reply = _reply(service, 7)
        assert reply["accepted"] and reply["seq"] == 7 and reply["sender"] == "zach"
        assert (reply["pan_deg"], reply["tilt_deg"], reply["zoom"]) == (25.0, -10.0, 30)
        assert reply["settle_until_wall"] > time.time()
        assert reply["moves_seq"] == 1
        state = json.loads(service.state_json())
        assert state["last_move"]["by"] == "zach" and state["last_move"]["external"] is False
        logged = [json.loads(line) for line in (tmp_path / "moves.jsonl").read_text().splitlines()]
        assert logged[-1]["from"] == {"pan_deg": 0.0, "tilt_deg": 0.0, "zoom": 0}
        assert logged[-1]["to"] == {"pan_deg": 25.0, "tilt_deg": -10.0, "zoom": 30}
        assert logged[-1]["reason"] == "look at the claw"
    finally:
        service.close()


def test_move_by_and_center(tmp_path):
    service = _service(tmp_path)
    service.start()
    try:
        service.handle(CameraCommand(op="goto", sender="t", seq=1, pan_deg=10.0, tilt_deg=4.0))
        _reply(service, 1)
        service.handle(CameraCommand(op="move_by", sender="t", seq=2, pan_deg=-20.0))
        reply = _reply(service, 2)
        assert _wait(lambda: abs(service.control.ptz.pan_deg - (-10.0)) < 0.5)
        assert reply["accepted"]
        service.handle(CameraCommand(op="center", sender="t", seq=3))
        reply = _reply(service, 3)
        assert (reply["pan_deg"], reply["tilt_deg"], reply["zoom"]) == (0.0, 0.0, 0)
        assert reply["moves_seq"] == 3
    finally:
        service.close()


def test_a_move_around_the_node_is_logged_as_external(tmp_path):
    service = _service(tmp_path)
    service.start()
    try:
        service.poll_pose()
        # obsbot-agent / the viewer / a rig script writes V4L2 directly: another object, same device.
        other = ObsbotPtzCameraTwin(DEVICE)
        other.open_controls()
        other.move_to(pan_deg=40.0)
        assert _wait(lambda: (service.poll_pose() or True) and service.moves_seq == 1)
        assert service.last_move["external"] is True and service.last_move["by"] == "external"
        assert service.last_move["to"]["pan_deg"] > 0.6
    finally:
        service.close()


def test_full_snapshot_is_the_capture_resolution_after_the_request(tmp_path):
    service = _service(tmp_path, width=1280, height=720)
    service.start()
    try:
        assert _wait(lambda: service._latest is not None)
        asked = time.time()
        reply = json.loads(service.handle(CameraCommand(op="snapshot", sender="s", seq=9,
                                                        full=True))[0][1])
        assert reply["accepted"]
        found = []
        assert _wait(lambda: found.extend(o for o in service.tick() if o[0] == "snapshot") or found)
        _, jpeg, meta = found[0]
        assert (meta["width"], meta["height"], meta["full"]) == (1280, 720, True)
        assert meta["request_seq"] == 9 and meta["sender"] == "s"
        assert meta["wall"] > asked - 0.1
    finally:
        service.close()


def test_no_picture_when_the_stream_is_held_but_ptz_still_works(tmp_path):
    holder = ObsbotPtzCameraTwin(DEVICE)
    holder.open()  # another app streams first
    service = _service(tmp_path)
    service.start()
    try:
        time.sleep(0.5)
        service._next_health = 0.0
        health = json.loads(_outputs(service, "health")[0][1])
        assert health["level"] == "warn" and not health["streaming"]
        service.handle(CameraCommand(op="goto", sender="t", seq=1, pan_deg=15.0))
        reply = _reply(service, 1)
        assert reply["accepted"] and reply["pan_deg"] == 15.0
        refused = json.loads(service.handle(CameraCommand(op="snapshot", sender="t", seq=2,
                                                          full=True))[0][1])
        assert not refused["accepted"] and "no stream" in refused["reason"]
        holder.close()  # the other app lets go: the node takes the stream within its retry
        assert _wait(lambda: service.capture is not None, timeout=6)
        assert _wait(lambda: service._latest is not None)
    finally:
        holder.close()
        service.close()


def test_health_is_error_with_no_camera(tmp_path):
    def missing(*_args, **_kwargs):
        raise RuntimeError("no OBSBOT capture device found")

    class Missing:
        def __init__(self, *_a, **_k):
            pass

        def open_controls(self):
            missing()

        def close(self):
            pass

    service = CameraService(NodeConfig(device=None, tap_dir=tmp_path, moves_log=None),
                            camera_factory=Missing, log=lambda _t: None)
    service.start()
    try:
        service._next_health = 0.0
        health = json.loads(_outputs(service, "health")[0][1])
        assert (health["level"], health["code"]) == ("error", "NoCamera")
        service.handle(CameraCommand(op="goto", sender="t", seq=1, pan_deg=1.0))
        reply = _reply(service, 1)
        assert not reply["accepted"] and "no camera" in reply["reason"]
    finally:
        service.close()


def test_twin_keeps_the_drivers_api(tmp_path):
    """The twin answers what the node and obsbot-agent call on the real driver."""

    from driver_obsbot.camera import ObsbotPtzCamera

    for name in ("open", "open_controls", "close", "observe", "read", "move_to", "move_by",
                 "center", "ptz", "limits", "frame_size", "mount"):
        assert hasattr(ObsbotPtzCamera, name) and hasattr(ObsbotPtzCameraTwin, name), name
    twin = ObsbotPtzCameraTwin(initial_pose=PtzState(pan_deg=-30, tilt_deg=-26, zoom=0))
    twin.open_controls()
    assert twin.ptz == PtzState(pan_deg=-30, tilt_deg=-26, zoom=0)
    assert twin.move_to(pan_deg=500) == PtzState(pan_deg=130, tilt_deg=-26, zoom=0)  # clamped


class SlowTwin(ObsbotPtzCameraTwin):
    """A gimbal whose control transfers take 1.5 s (a USB hiccup, a busy hub): the stall to survive."""

    def move_to(self, **kwargs):
        time.sleep(1.5)
        return super().move_to(**kwargs)


def _reply(service, seq, timeout=5.0):
    """The reply to ``seq``: from handle()'s return, or later from the service's outbox."""

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        for output in service.drain():
            if output[0] == "reply" and json.loads(output[1])["seq"] == seq:
                return json.loads(output[1])
        time.sleep(0.02)
    raise AssertionError(f"no reply to {seq}")


def test_a_slow_move_never_stalls_frames_or_status(tmp_path):
    """2026-11-15 Windows check: the camera's status read stale right after a goto. A move must run off the dora
    loop: handle() returns at once, state / health / image keep flowing while the gimbal's controls are busy, and
    the reply (with the pose AFTER the move) comes when the move is done."""

    service = CameraService(NodeConfig(device=DEVICE, width=640, height=360, rate_hz=15.0,
                                       tap_dir=tmp_path / "tap", tap_always=True, moves_log=None, twin=True),
                            camera_factory=SlowTwin, log=lambda _t: None)
    service.start()
    try:
        assert _wait(lambda: service._latest is not None)
        started = time.monotonic()
        immediate = service.handle(CameraCommand(op="goto", sender="t", seq=1, pan_deg=12.0))
        assert time.monotonic() - started < 0.3, "handle() blocked on the move"
        assert not [o for o in immediate if o[0] == "reply"], "a move's reply waits for the move"
        kinds: set[str] = set()
        while time.monotonic() - started < 1.2:  # the move is still running
            service._next_state = service._next_health = service._next_image = 0.0
            kinds |= {output[0] for output in service.tick()}
            time.sleep(0.1)
        assert {"state", "health", "image"} <= kinds
        reply = _reply(service, 1)
        assert reply["accepted"] and reply["pan_deg"] == 12.0
    finally:
        service.close()
