"""``driver_obsbot.layout`` and ``driver_obsbot_owner``: one plugged OBSBOT as ONE read-only, idle like_keras deployment
(robot_drivers PEP 0006), proved on the firmware twin and on fakes; no real camera is opened.

The rulers: layout() names the device by PEP 0006's name and returns one camera row or a "not scanned" note, bounded;
the read-only part opens the control plane only (no stream), writes nothing and refuses configure; the owner exposes
self__current_state / current_config / diagnostics, is ok + operational while the camera answers, links
<runtime>/like_keras/<device key>.sock, refuses a second owner with exit 2 and stops cleanly on SIGTERM.
"""

from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest
from robot_msgs.control import Usb
from robot_msgs.sensor import CameraSettings

from driver_obsbot.discovery import TINY_4K_DESCRIPTOR
from driver_obsbot.layout import CAMERA_PART, TWIN_ADDRESS, Seams, camera_part, device_key, layout, resolve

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
        assert [u.name for u in part.utilities()] == ["check_comms"]
        assert part.run("check_comms").ok
        with pytest.raises(KeyError, match="offers no utility 'reset'"):
            part.run("reset")  # reset reopens and writes controls back: not offered
        with pytest.raises(ValueError, match="read-only"):
            part.configure(CameraSettings(auto_exposure=False))
        assert part._controls() == before
        assert part.identity()["model"] == "OBSBOT Tiny 4K"
    finally:
        part.close()


# ------------------------------------------------------------------------------------------------------------ the owner

owner = pytest.importorskip("driver_obsbot_owner")
pytest.importorskip("like_keras")
pytest.importorskip("robot_components")


def test_the_sheet_lists_one_camera_row_exposing_three_ports():
    deployment = owner.camera_deployment("twin")
    try:
        sheet = deployment.describe()
    finally:
        deployment.stop()
    system = "obsbot_usb_3564_fef4_twin"
    assert {name: entry["impl"] for name, entry in sheet["components"].items()} == {
        f"{system}.self": "driver_obsbot_owner.component:IdleCameraComponent"}
    assert sheet["exposed"] == {f"self__{port}": f"{system}.self.{port}" for port in owner.PORTS}


def test_a_running_owner_is_ok_and_operational_and_publishes_no_frame():
    deployment = owner.camera_deployment("twin", hz=20.0)
    deployment.start()
    try:
        time.sleep(0.5)
        state = deployment._system.self.state
        assert state.status == "operational"
        assert state.diagnostics.level == "ok", state.diagnostics
        assert state.current_state is None  # idle: no picture on the port
        assert state.reading is not None and state.reading.data.size == 0
    finally:
        deployment.stop()
    assert deployment._system.__dict__["part"].status() == "offline"  # stop() closed the control plane


def test_serve_links_the_device_key_and_refuses_a_second_owner(tmp_path):
    stop, lines = threading.Event(), []
    worker = threading.Thread(target=owner.serve, args=("twin",),
                              kwargs=dict(runtime_dir=str(tmp_path), stop=stop, ready=lines.append))
    worker.start()
    link = Path(owner.link_path(TWIN_KEY, str(tmp_path)))
    try:
        for _ in range(100):
            if lines:
                break
            time.sleep(0.05)
        assert lines == [f"ready {TWIN_KEY}"] and link.is_symlink()
        assert owner.serve("twin", runtime_dir=str(tmp_path), stop=threading.Event()) == 2
    finally:
        stop.set()
        worker.join(10)
    assert not link.exists() and not link.is_symlink()


def test_serve_refuses_a_camera_that_is_not_there(tmp_path):
    with pytest.raises(owner.Refused, match="not scanned"):
        owner.serve("9-9", runtime_dir=str(tmp_path), stop=threading.Event(), seams=_seams())


def _owner_process(tmp_path, *device):
    env = {**os.environ, "XDG_RUNTIME_DIR": str(tmp_path)}
    return subprocess.Popen([sys.executable, "-m", "driver_obsbot_owner", *device], env=env, stdout=subprocess.PIPE,
                            stderr=subprocess.PIPE, text=True)


def test_the_cli_stops_cleanly_on_sigterm_and_exits_2_when_refused(tmp_path):
    process = _owner_process(tmp_path, "twin")
    try:
        assert process.stdout.readline().strip() == f"ready {TWIN_KEY}"
        link = tmp_path / "like_keras" / f"{TWIN_KEY}.sock"
        assert link.is_symlink()
        second = _owner_process(tmp_path, "twin")
        assert second.wait(30) == 2 and "already answers" in second.stderr.read()
        process.send_signal(signal.SIGTERM)
        assert process.wait(30) == 0
        assert not link.is_symlink()
    finally:
        if process.poll() is None:
            process.kill()
    absent = _owner_process(tmp_path, "usb:3564:fef4@9-9")
    assert absent.wait(30) == 2 and "refused" in absent.stderr.read()


ROBOTDX_SUBSCRIBER = Path("/home/bam/io-monitor/plugins/component_subscriber.py")


@pytest.mark.skipif(not ROBOTDX_SUBSCRIBER.exists(), reason="RobotDx (io-monitor) is not checked out here")
def test_robotdx_reads_the_camera_row_through_its_generic_attach_path(tmp_path):
    """RobotDx's own subscriber (no code per driver) attaches to the device-key socket: the row is ok + operational."""

    process = _owner_process(tmp_path, "twin")
    try:
        assert process.stdout.readline().strip() == f"ready {TWIN_KEY}"
        link = tmp_path / "like_keras" / f"{TWIN_KEY}.sock"
        table = {"plugin": "obsbot-owner", "contract": "camera/rgb", "wait_s": 2.0,
                 "parts": [{"entity": "obsbot", "title": "OBSBOT Tiny 4K", "attach": f"unix:{link}",
                            "ports": {"state": "self__current_state", "settings": "self__current_config",
                                      "diagnostics": "self__diagnostics"}}]}
        run = subprocess.run([sys.executable, str(ROBOTDX_SUBSCRIBER), "--component", json.dumps(table), "diagnose"],
                             capture_output=True, text=True, timeout=60)
        assert run.returncode == 0, run.stderr
        lines = [json.loads(line) for line in run.stdout.splitlines()]
        component = next(line for line in lines if line.get("name") == "OBSBOT Tiny 4K: component")
        assert (component["level"], component["mode"]) == ("ok", "operational")
        # WHY expected: an idle camera has no frame; RobotDx rates a silent state port an error (io-monitor's call)
        silent = [line for line in lines if line.get("code") == "NoPortValue"]
        assert [line["name"] for line in silent] == ["OBSBOT Tiny 4K: current_state"]
    finally:
        process.send_signal(signal.SIGTERM)
        process.wait(30)
