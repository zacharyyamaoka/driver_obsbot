"""``driver_obsbot.layout`` and ``from_device``: one plugged OBSBOT as the read-only, idle part a plug-in launcher wraps in
robot_drivers.component() (robot_drivers PEP 0006), proved on the firmware twin and on fakes; no real camera is opened.

The rulers: layout() names the device by PEP 0006's name and returns one camera row or a "not scanned" note, bounded;
from_device() builds the part and opens nothing; the read-only part opens the control plane only (no stream), writes
nothing, never moves the gimbal and refuses configure; inside the stock CameraComponent it publishes current_state,
current_config and diagnostics; RobotDx's own subscriber reads it through the launcher's generic path.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import time
from pathlib import Path

import pytest
from robot_msgs.control import Usb
from robot_msgs.sensor import CameraConfig

from driver_obsbot.discovery import TINY_4K_DESCRIPTOR
from driver_obsbot.layout import CAMERA_PART, TWIN_ADDRESS, Seams, camera_part, device_key, layout, resolve
from driver_obsbot.firmware_twin import twin_device

TWIN_KEY = "usb:3564:fef4@twin"
PLUGGED = [Usb(0x3564, 0xFEF4, port_path="1-4"), Usb(0x328F, 0x00C0, serial="PX1", port_path="3-2.1"),
           Usb(0x1209, 0x2323, serial="272813EF", port_path="1-3")]


def _seams(**overrides) -> Seams:
    values = dict(discover=lambda: list(PLUGGED), capture_node=lambda port: f"/dev/video{len(port)}",
                  descriptor=lambda node: TINY_4K_DESCRIPTOR)
    return Seams(**{**values, **overrides})


# ------------------------------------------------------------------------------------------------------------ layout


def test_device_key_is_pep_0006s_name_serial_without_port_else_port():
    assert device_key(Usb(0x3564, 0xFEF4, port_path="1-4")) == "usb:3564:fef4@1-4"  # the Tiny 4K reports no serial
    assert device_key(Usb(0x328F, 0x00C0, serial="PX1", port_path="3-2.1")) == "usb:328f:00c0:PX1"
    assert device_key(TWIN_ADDRESS) == TWIN_KEY


@pytest.mark.parametrize("device", ["usb:3564:fef4@1-4", "1-4", Usb(0x3564, 0xFEF4, port_path="1-4")])
def test_resolve_takes_every_spelling_of_one_camera(device):
    assert resolve(device, _seams()) == PLUGGED[0]


def test_resolve_by_serial_and_refuses_a_device_this_driver_does_not_claim():
    assert resolve("px1", _seams()) == PLUGGED[1]
    with pytest.raises(LookupError, match="no OBSBOT at 1-3"):
        resolve("1-3", _seams())  # an fdcanusb: plugged, never ours


def test_layout_is_one_camera_row_named_by_the_device():
    result = layout("1-4", seams=_seams())
    assert result.note == "" and result.key == "usb:3564:fef4@1-4" and result.node == "/dev/video3"
    (row,) = result.children
    assert (row.path, row.kind, row.via, row.part, row.name) == ("", "camera", "", CAMERA_PART, "OBSBOT Tiny 4K")
    assert row.args == {"device": "/dev/video3", "backend": "real"}
    json.dumps(row.args)  # JSON-plain: the host builds the part from it


def test_layout_of_the_twin_needs_no_hardware():
    result = layout("twin")
    assert result.key == TWIN_KEY and result.children[0].args == {"device": "twin:obsbot", "backend": "firmware_twin"}


def test_layout_notes_why_instead_of_raising():
    assert layout("9-9", seams=_seams()).note.startswith("not scanned: no OBSBOT at 9-9")
    no_node = layout("1-4", seams=_seams(capture_node=lambda port: None))
    assert no_node.children == () and "no capture node" in no_node.note


def test_layout_is_bounded_by_its_timeout():
    def wedged(port):
        time.sleep(5)

    started = time.monotonic()
    result = layout("1-4", timeout_s=0.2, seams=_seams(capture_node=wedged))
    assert time.monotonic() - started < 1.0
    assert result.children == () and "did not answer within 0.2 s" in result.note


# ------------------------------------------------------------------------------------------------------------ the part


def test_the_read_only_part_never_streams_never_writes_and_refuses_configure():
    part = camera_part("OBSBOT Tiny 4K", device="twin:obsbot", backend="firmware_twin")
    try:
        before = part._controls()
        for _ in range(3):
            image = part.read()
        assert image.data.size == 0 and "idle" in image.header.meta and "ptz.pan_deg" in image.header.meta
        assert part.camera._streaming is False  # the twin's open() flag: no stream was ever started
        assert [u.name for u in part.utilities()] == ["check_comms", "identify"]
        assert part.run("check_comms").ok
        with pytest.raises(KeyError, match="offers no utility 'reset'"):
            part.run("reset")  # reset reopens and writes controls back: not offered
        with pytest.raises(ValueError, match="read-only"):
            part.configure(CameraConfig(auto_exposure=False))
        assert part._controls() == before
        assert part.identity()["model"] == "OBSBOT Tiny 4K"
    finally:
        part.close()


def _idle_again(part, timeout_s: float = 5.0):
    """The viewer window runs out: wait until the part's stream has closed."""

    deadline = time.monotonic() + timeout_s
    while part.viewing and time.monotonic() < deadline:
        time.sleep(0.01)
    assert not part.viewing, "the viewer stream never closed"


def _snapshot_of(part, timeout_s: float = 10.0):
    """identify only starts the snapshot (off the deployment's tick); poll reads until one carries it."""

    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        image = part.read()
        if image.data.size:
            return image
        time.sleep(0.01)
    raise AssertionError("no snapshot arrived")


def test_identify_is_one_snapshot_then_idle_again_and_never_moves_the_gimbal(monkeypatch):
    """A viewer's one ask for pixels (the contract's "Identify (snapshot)", RealSense's idle part d01883f): a separate
    short stream opens, one frame is kept, the stream closes; every later read carries that frame, still marked idle,
    and the gimbal and every control are as they were."""

    import driver_obsbot.part as part_module

    monkeypatch.setattr(part_module, "VIEW_WINDOW_S", 0.2)
    part = camera_part("OBSBOT Tiny 4K", device="twin:obsbot", backend="firmware_twin")
    try:
        before, pose = part._controls(), part.camera.ptz
        assert part.read().data.size == 0
        assert part.run("identify").ok
        image = _snapshot_of(part)
        _idle_again(part)
        assert image.data.ndim == 3 and image.data.shape[2] == 3 and image.encoding == "bgr8"
        assert image.header.meta["stream"] == "idle" and "snapshot_stamp" in image.header.meta
        assert part.read().data.shape == image.data.shape  # carried by every read until the next identify
        assert part.camera._streaming is False, "the part's own camera never streams"
        assert twin_device("twin:obsbot").streamer is None, "the snapshot's stream was released"
        assert part._controls() == before and part.camera.ptz == pose, "identify moved or reconfigured the camera"
        again = part.run("identify")  # cheap and the same, as RobotDx's frame watcher asks every 2 s while a page beats
        assert again.ok and again.values["width"] == image.data.shape[1], again
        _snapshot_of(part)
        assert part._controls() == before and part.camera.ptz == pose
    finally:
        part.close()


def test_identify_never_blocks_the_deployments_tick(monkeypatch):
    """2026-12-11 (the watcher, live): a 1080p snapshot taken inside identify held the component's tick ("31 ticks
    skipped" on the PIXY's row). identify only starts it; the frame arrives on a later read."""

    part = camera_part("OBSBOT Tiny 4K", device="twin:obsbot", backend="firmware_twin")
    slow = part._open_view

    def open_slowly():
        time.sleep(0.5)
        return slow()

    monkeypatch.setattr(part, "_open_view", open_slowly)
    try:
        started = time.monotonic()
        result = part.run("identify")
        assert result.ok and result.values["pending"] is True
        assert time.monotonic() - started < 0.1, "identify waited for the snapshot"
        assert part.run("identify").values["pending"] is True  # one stream at a time: a second ask joins the first
        assert part.read().data.size == 0  # reads stay idle and quick meanwhile
        assert _snapshot_of(part).data.size
    finally:
        part.close()


def test_a_viewer_that_keeps_asking_sees_new_frames_from_one_stream(monkeypatch):
    """The viewer window (part.py docstring, 2026-12-11): asks within VIEW_WINDOW_S keep ONE stream open and reads carry
    each new frame; with no ask it closes and the part is idle again (the twin's streamer released)."""

    import driver_obsbot.part as part_module

    # WHY 5 s: one twin frame took over 2 s on a host at load 80 (2026-12-11); the asks below come every 0.1 s
    monkeypatch.setattr(part_module, "VIEW_WINDOW_S", 5.0)
    part = camera_part("OBSBOT Tiny 4K", device="twin:obsbot", backend="firmware_twin")
    opens = []
    real_open = part._open_view
    monkeypatch.setattr(part, "_open_view", lambda: opens.append(1) or real_open())
    try:
        deadline = time.monotonic() + 10
        while not part.read().data.size and time.monotonic() < deadline:
            assert part.run("identify").ok  # a viewer asks while it waits for the first frame too
            time.sleep(0.05)
        seqs = set()
        deadline = time.monotonic() + 10
        while len(seqs) < 3 and time.monotonic() < deadline:
            time.sleep(0.1)
            assert part.run("identify").ok
            seqs.add(part.read().header.meta["snapshot_seq"])
        assert len(opens) == 1 and len(seqs) >= 3
        _idle_again(part, timeout_s=20.0)
        assert twin_device("twin:obsbot").streamer is None
    finally:
        part.close()


def test_a_failed_snapshot_is_the_next_identifys_answer(monkeypatch):
    part = camera_part("OBSBOT Tiny 4K", device="twin:obsbot", backend="firmware_twin")

    def busy():
        raise RuntimeError("could not open twin:obsbot for capture. Another process may hold the streaming interface")

    monkeypatch.setattr(part, "_open_view", busy)
    try:
        assert part.run("identify").ok  # started
        deadline = time.monotonic() + 5
        while (answer := part.run("identify")).ok and time.monotonic() < deadline:
            time.sleep(0.01)
        assert not answer.ok and "Another process may hold" in answer.message, answer
    finally:
        part.close()


# ------------------------------------------------------------------------------------------------------------ from_device


def test_from_device_builds_the_part_and_opens_nothing():
    from driver_obsbot import from_device

    part = from_device("twin")
    assert part.read_only and part._camera is None  # a launcher builds its deployment before anything opens
    try:
        part.read()
        assert part._camera is not None and part.camera._streaming is False
    finally:
        part.close()
    with pytest.raises(LookupError, match="not scanned: no OBSBOT at 9-9"):
        from_device("9-9", seams=_seams())


def test_the_gimbal_never_moves_under_a_running_component():
    """The stock CameraComponent (what robot_drivers.component() gives a camera/rgb part) over the read-only part:
    current_state / current_config / diagnostics publish, the pose and every control stay as they were."""

    lk = pytest.importorskip("like_keras")
    robot_components = pytest.importorskip("robot_components")
    from driver_obsbot import from_device

    part = from_device("twin")
    component = robot_components.CameraComponent(driver=part)
    with lk.System("obsbot_twin_test") as system:
        system.add(component, "self")
    deployment = lk.Deployment(system)
    deployment.place(system.self, hz=20)
    deployment.start()
    try:
        time.sleep(0.6)
        state = system.self.state
        before = part._controls()
        time.sleep(0.4)
        assert state.status == "operational"
        assert state.current_state.data.size == 0 and state.current_state.header.meta["stream"] == "idle"
        assert isinstance(state.current_config, CameraConfig)
        assert state.diagnostics is not None and state.diagnostics.level in ("ok", "warn")  # warn: stock frame_rate
        assert part._controls() == before
        assert part.camera._streaming is False
    finally:
        deployment.stop()
        part.close()


ROBOTDX_SUBSCRIBER = Path("/home/bam/io-monitor/plugins/component_subscriber.py")
LAUNCHER_PYTHON = Path("/home/bam/robot_drivers/.venv/bin/python")


@pytest.mark.skipif(not (ROBOTDX_SUBSCRIBER.exists() and LAUNCHER_PYTHON.exists()),
                    reason="RobotDx (io-monitor) or robot_drivers' env is not checked out here")
def test_robotdx_reads_the_camera_through_the_launchers_generic_path():
    """RobotDx's own subscriber builds ``driver_obsbot:from_device`` through robot_drivers.component() (no code per
    driver) in robot_drivers' env, as the launcher does, and reads the row: component status, state and settings (the
    Image crosses the wire since like_keras A76, ff10b20)."""

    table = {"plugin": "obsbot", "contract": "camera/rgb", "wait_s": 3.0,
             "parts": [{"entity": "obsbot", "title": "OBSBOT Tiny 4K", "driver": "driver_obsbot:from_device",
                        "args_list": ["twin"], "hz": 5}]}
    env = {**os.environ, "PYTHONPATH": str(Path(__file__).parents[1] / "src")}
    run = subprocess.run([str(LAUNCHER_PYTHON), str(ROBOTDX_SUBSCRIBER), "--component", json.dumps(table), "diagnose"],
                         capture_output=True, text=True, timeout=120, env=env)
    assert run.returncode == 0, run.stderr
    lines = [json.loads(line) for line in run.stdout.splitlines()]
    component = next(line for line in lines if line.get("name") == "OBSBOT Tiny 4K: component")
    assert component["level"] in ("ok", "warn") and component["mode"] == "operational", component
    reading = next(line for line in lines if line.get("record") == "reading")
    assert reading["value"]["header"]["meta"]["stream"] == "idle"
    assert "settings" in reading["sources"]
