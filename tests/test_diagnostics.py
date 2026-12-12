"""The Robot DX plugin (``driver_obsbot.diagnostics``) on a fake sysfs, /dev, /proc and
control plane.

Lifted from bam_ws obsbot_ptz_camera tests/test_diagnostics.py @ 384c8f65f. Changed here (docs/provenance.md):
open_console starts the stock V4L2 window (qv4l2, else guvcview) instead of bam_ws's obsbot-viewer, so its argv,
title and ToolMissing tests name those; the declaration test reads this repo's proposed toml.

Nothing here writes to a camera: every root points into ``tmp_path``, the control plane is a fake
with no ``set`` at all, and spawning is recorded, not run. Every emitted line is parsed back with
the io-diagnostics contract itself (``contract/record.py``, a dev-only check that skips when that
repo is absent): each record must ``validate`` clean and re-encode to exactly the line written.

The one hardware test reads the real attached camera (skipped without one) and asserts the same
contract on its records; it never opens the stream and never writes a control.

Fixture numbers are the rack's Tiny 4K as sysfs showed it on 2026-11-13: port 1-1, USB 3564:fef4,
no USB serial, bcdDevice 0409, 480 Mbit/s, capture node video14 beside metadata node video15.
"""

from __future__ import annotations

import importlib.util
import io
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

import pytest

import driver_obsbot
from driver_obsbot import diagnostics
from driver_obsbot.diagnostics import Environment
from driver_obsbot.v4l2 import (
    CONTROL_IDS,
    V4L2_CTRL_FLAG_INACTIVE,
    V4L2_CTRL_TYPE_MENU,
    ControlDescriptor,
    V4l2ControlError,
)

IO_DIAGNOSTICS = Path("/home/bam/io-diagnostics")
CONTRACT_RECORD = IO_DIAGNOSTICS / "contract" / "record.py"
LIVE_PLUGIN_TOML = IO_DIAGNOSTICS / "plugins.d" / "obsbot_ptz_camera.toml"
#: The declaration this package proposes for io-diagnostics plugins.d (copied over the live one to switch).
PLUGIN_TOML = Path(__file__).resolve().parents[1] / "robotdx" / "obsbot_ptz_camera.toml"
NOW = 1_794_580_000.0  # 2026-11-13; the plugin reads time only through Environment.clock
HARDWARE_ID = "usb:3564:fef4@1-1"
PATH = "host/usb-1-1/obsbot-tiny-4k-1-1"
VIEWER_ARGV = ["/usr/bin/qv4l2", "-d"]


# ----- the contract (dev-only) -------------------------------------------------------------------
@pytest.fixture(scope="module")
def contract():
    if not CONTRACT_RECORD.is_file():
        pytest.skip("io-diagnostics contract/record.py is not on this machine (dev-only check)")
    spec = importlib.util.spec_from_file_location("io_diagnostics_contract_record", CONTRACT_RECORD)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module  # dataclasses resolve string annotations through sys.modules
    spec.loader.exec_module(module)
    return module


def assert_contract(contract, records):
    """Every record parses, validates clean and re-encodes to exactly what the plugin wrote."""

    assert records
    for record in records:
        line = json.loads(json.dumps(record))  # what the host reads off stdout
        assert line["schema"] == contract.SCHEMA
        if line["record"] == "action-result":
            continue  # not a contract record (the dry-run result): checked by its own tests
        parsed = contract.from_dict(line)
        assert contract.validate(parsed) == [], (line, contract.validate(parsed))
        assert contract.to_dict(parsed) == line


def by_check(records):
    return {
        record["name"].split(": ", 1)[1]: record
        for record in records
        if record["record"] == "status"
    }


def values(record):
    return {item["key"]: item["value"] for item in record.get("values", [])}


def reason(records):
    return records[0]["args"]["reason"]


# ----- fakes -------------------------------------------------------------------------------------
# name -> (value, default, minimum, maximum, flags, type); pan/tilt in arcseconds, as the camera
# reports them
TINY_4K_CONTROLS = {
    "brightness": (50, 50, 0, 100, 0, 1),
    "contrast": (50, 50, 0, 100, 0, 1),
    "saturation": (50, 50, 0, 100, 0, 1),
    "hue": (50, 50, 0, 100, 0, 1),
    "white_balance_automatic": (1, 1, 0, 1, 0, 2),
    "gain": (1, 1, 1, 48, 0, 1),
    "power_line_frequency": (1, 1, 0, 2, 0, V4L2_CTRL_TYPE_MENU),
    "white_balance_temperature_k": (5000, 5000, 2800, 6500, V4L2_CTRL_FLAG_INACTIVE, 1),
    "sharpness": (50, 50, 0, 100, 0, 1),
    "backlight_compensation": (9, 9, 0, 18, 0, 1),
    "auto_exposure": (3, 3, 0, 3, 0, V4L2_CTRL_TYPE_MENU),
    "exposure_time_absolute": (156, 330, 1, 2500, V4L2_CTRL_FLAG_INACTIVE, 1),
    "pan_absolute": (72000, 0, -468000, 468000, 0, 1),  # raw +20 deg aims LEFT: -20 deg public
    "tilt_absolute": (-36000, 0, -324000, 324000, 0, 1),
    "focus_absolute": (0, 0, 0, 100, 0, 1),
    "focus_automatic_continuous": (1, 1, 0, 1, 0, 2),
    "zoom_absolute": (25, 0, 0, 100, 0, 1),
}
MENUS = {
    "power_line_frequency": {0: "Disabled", 1: "50 Hz", 2: "60 Hz"},
    "auto_exposure": {1: "Manual Mode", 3: "Aperture Priority Mode"},
}


class FakeControlPlane:
    """V4l2ControlPlane's read half. It has no ``set``: a write would be an AttributeError."""

    def __init__(self, controls, log, *, open_error=None):
        self.controls = controls
        self.log = log
        self.open_error = open_error

    def open(self):
        self.log.append("open")
        if self.open_error:
            raise V4l2ControlError(13, self.open_error)

    def close(self):
        self.log.append("close")

    def describe(self, name):
        if name not in self.controls:
            raise V4l2ControlError(22, f"querying {name!r} failed")
        _, default, minimum, maximum, flags, kind = self.controls[name]
        return ControlDescriptor(name, name, minimum, maximum, 1, default, flags, kind)

    def get(self, name):
        self.log.append(f"get {name}")
        return self.controls[name][0]

    def menu_items(self, name):
        return dict(MENUS.get(name, {}))


class Machine:
    """A fake sysfs + /dev + /proc in ``tmp_path``, shaped like the kernel's."""

    def __init__(self, root: Path):
        self.root = root
        self.sys = root / "sys"
        self.dev = root / "dev"
        self.proc = root / "proc"
        for directory in (
            self.sys / "bus" / "usb" / "devices",
            self.sys / "class" / "video4linux",
            self.dev / "v4l" / "by-id",
            self.proc,
        ):
            directory.mkdir(parents=True)
        self.controls = dict(TINY_4K_CONTROLS)
        self.control_log: list[str] = []
        self.open_error = None
        self.spawned: list[tuple[list[str], Path]] = []
        self.captures: set[str] = set()
        #: tool -> its path; what Environment.which answers (no tool here is ever run)
        self.installed: dict[str, str] = {"qv4l2": "/usr/bin/qv4l2", "guvcview": "/usr/bin/guvcview"}

    def plug(
        self,
        port="1-1",
        *,
        product_id="fef4",
        serial="",
        speed="480",
        videos=(14, 15),
        vendor="3564",
        devnum=6,
    ):
        device = self.sys / "devices" / "pci0000:00" / "usb1" / port
        interface = device / f"{port}:1.0"
        interface.mkdir(parents=True)
        driver = self.sys / "bus" / "usb" / "drivers" / "uvcvideo"
        driver.mkdir(parents=True, exist_ok=True)
        (interface / "driver").symlink_to(driver)
        for name, text in {
            "idVendor": vendor,
            "idProduct": product_id,
            "serial": serial,
            "product": "OBSBOT Tiny 4K",
            "manufacturer": "Remo Tech Co., Ltd.",
            "bcdDevice": "0409",
            "speed": speed,
            "version": " 2.10",
            "busnum": "1",
            "devnum": str(devnum),
        }.items():
            if name == "serial" and not text:
                continue  # the Tiny 4K has no serial file at all
            (device / name).write_text(text + "\n")
        (self.sys / "bus" / "usb" / "devices" / port).symlink_to(device)
        for index, number in enumerate(videos):
            entry = self.sys / "class" / "video4linux" / f"video{number}"
            entry.mkdir()
            (entry / "device").symlink_to(interface)
            node = self.dev / f"video{number}"
            node.write_text("")
            if vendor == "3564":
                name = f"usb-Remo_Tech_OBSBOT_Tiny_4K-video-index{index}"
                (self.dev / "v4l" / "by-id" / name).symlink_to(node)
        if videos:
            self.captures.add(str(self.dev / f"video{videos[0]}"))  # the first answers QUERYCAP
        usb_node = self.dev / "bus" / "usb" / "001" / f"{devnum:03d}"
        usb_node.parent.mkdir(parents=True, exist_ok=True)
        usb_node.write_text("")
        return device

    def process(self, pid, argv, *, comm, holds=()):
        directory = self.proc / str(pid)
        (directory / "fd").mkdir(parents=True)
        (directory / "comm").write_text(comm + "\n")
        (directory / "cmdline").write_bytes(b"\0".join(word.encode() for word in argv) + b"\0")
        for number, node in enumerate(holds, start=3):
            (directory / "fd" / str(number)).symlink_to(node)

    def environment(self, *, proc_root=None):
        def spawn(argv, log_path):
            self.spawned.append((list(argv), log_path))
            return 4242

        return Environment(
            sys_root=self.sys,
            dev_root=self.dev,
            proc_root=proc_root or self.proc,
            is_capture_node=lambda path: path in self.captures,
            open_controls=lambda path: FakeControlPlane(
                self.controls, self.control_log, open_error=self.open_error
            ),
            which=lambda tool: self.installed.get(tool),
            spawn=spawn,
            console_log=self.root / "open_console.log",
            clock=lambda: NOW,
            own_pid=1,
        )


@pytest.fixture
def machine(tmp_path):
    return Machine(tmp_path)


# ----- describe ----------------------------------------------------------------------------------
def test_describe_claims_every_obsbot_and_registers_open_console(contract):
    description = diagnostics.describe()
    json.dumps(description)  # one JSON line
    assert description["name"] == "obsbot_ptz_camera"
    assert description["schema"] == contract.SCHEMA == diagnostics.SCHEMA
    assert description["matches"] == ["usb:3564:*"]
    assert description["icon"] == "camera"
    assert description["period_s"] == diagnostics.DIAGNOSE_PERIOD_S
    assert [action["name"] for action in description["actions"]] == ["open_console"]
    for line in description["actions"]:
        parsed = contract.from_dict(line)
        assert contract.validate(parsed) == [], contract.validate(parsed)
        assert contract.to_dict(parsed) == line


def test_open_console_title_is_the_vocabularys_label_with_the_console_in_brackets(contract):
    action = diagnostics.console_actions("qv4l2")[0]
    assert action["name"] == "open_console"
    assert action["title"] == f"{contract.STANDARD_ACTIONS['open_console']} (qv4l2)"
    assert action["danger"] == "interrupts" and action["preconditions"][0][0] == "camera_free"


def test_describe_runs_as_a_module_with_the_stdlib_core_only():
    completed = subprocess.run(
        [sys.executable, "-m", "driver_obsbot.diagnostics", "describe"],
        capture_output=True,
        text=True,
        check=True,
        timeout=30,
    )
    assert json.loads(completed.stdout)["name"] == "obsbot_ptz_camera"
    assert "cv2" not in completed.stderr


def test_the_declaration_matches_the_plugins_period_and_uses_describe_matches():
    import tomllib

    declaration = tomllib.loads(PLUGIN_TOML.read_text())
    if LIVE_PLUGIN_TOML.is_file():
        # WHY (2026-12-11, io-monitor 1dd9ed4): the live declaration reads the camera through its like_keras deployment
        # (driver_obsbot:from_device, a component), no longer through this subprocess; only the plugin name is shared.
        live = tomllib.loads(LIVE_PLUGIN_TOML.read_text())
        assert live["name"] == declaration["name"]
        assert live.get("kind") == "component" and live["component"]["owner"] == "driver_obsbot:from_device"
    assert declaration["name"] == diagnostics.PLUGIN and declaration["enabled"] is True
    assert declaration["period_s"] == diagnostics.DIAGNOSE_PERIOD_S
    assert "matches" not in declaration and "exclusive" not in declaration
    assert declaration["command"][-3:] == ["python", "-m", "driver_obsbot.diagnostics"]
    assert declaration["timeout_s"] < declaration["period_s"]


# ----- diagnose ----------------------------------------------------------------------------------
def test_a_free_camera_reports_its_entity_and_quiet_checks(machine, contract):
    machine.plug()
    records = diagnostics.diagnose("usb:1-1", env=machine.environment())
    assert_contract(contract, records)
    entity = records[0]
    assert entity["record"] == "entity" and entity["path"] == PATH
    assert entity["hardware_id"] == HARDWARE_ID and entity["via"] == "host/usb-1-1"
    assert entity["identity"] == {"manufacturer": "Remo Tech Co., Ltd.", "model": "OBSBOT Tiny 4K"}
    assert [action["name"] for action in entity["actions"]] == ["open_console"]
    checks = by_check(records)
    assert list(checks) == ["identity", "usb link", "image controls", "pan tilt zoom", "stream"]
    assert {record["level"] for record in checks.values()} == {"ok"}
    assert all(
        record["expected_period_s"] == diagnostics.DIAGNOSE_PERIOD_S for record in checks.values()
    )
    identity = values(checks["identity"])
    assert identity["capture_node"] == str(machine.dev / "video14")
    assert identity["usb_id"] == "3564:fef4" and identity["kernel_driver"] == "uvcvideo"
    assert identity["usb_bcd_device"] == "0409"
    assert identity["by_id"].endswith("video-index0")
    assert identity["driver_version"] == f"driver_obsbot {driver_obsbot.__version__}"
    assert checks["usb link"]["message"] == "USB 2.1 at 480 Mbit/s"
    assert checks["stream"]["message"] == "free: no other process holds the camera"


def test_image_controls_name_what_is_off_default_but_not_an_inactive_auto_driven_one(machine):
    machine.plug()
    machine.controls["brightness"] = (100, 50, 0, 100, 0, 1)
    record = by_check(diagnostics.diagnose(env=machine.environment()))["image controls"]
    assert record["message"] == "14 read; off the driver default: brightness 100 (default 50)"
    shown = values(record)
    assert shown["auto_exposure"] == "3 (Aperture Priority Mode) (default 3, 0..3)"
    assert shown["exposure_time_absolute"] == "156 (default 330, 1..2500, inactive)"
    assert "pan_absolute" not in shown  # the gimbal has its own check, in degrees


def test_pan_tilt_zoom_are_read_in_degrees_with_the_drivers_sign_convention(machine):
    machine.plug()
    record = by_check(diagnostics.diagnose(env=machine.environment()))["pan tilt zoom"]
    assert record["message"] == "pan -20.0°, tilt -10.0°, zoom 25 (read only: nothing was moved)"
    measured = {item["key"]: (item["value"], item.get("unit")) for item in record["measurements"]}
    assert measured == {"pan": (-20.0, "deg"), "tilt": (-10.0, "deg"), "zoom": (25, "1")}
    assert values(record)["pan_range_deg"] == "-130..130"


def test_diagnose_only_reads_the_control_plane(machine):
    machine.plug()
    diagnostics.diagnose(env=machine.environment())
    assert machine.control_log[0] == "open" and machine.control_log[-1] == "close"
    reads = {entry.removeprefix("get ") for entry in machine.control_log[1:-1]}
    assert reads == set(CONTROL_IDS)  # and FakeControlPlane has no set() to call


def test_an_unreadable_control_node_is_unknown_not_a_crash(machine, contract):
    machine.plug()
    machine.open_error = "cannot open /dev/video14 for control: Permission denied"
    records = diagnostics.diagnose(env=machine.environment())
    assert_contract(contract, records)
    checks = by_check(records)
    for check in ("image controls", "pan tilt zoom"):
        assert checks[check]["level"] == "unknown"
        assert checks[check]["code"] == "ControlsUnreadable"
        assert "Permission denied" in checks[check]["message"]


def test_a_camera_without_a_capture_node_is_an_error_naming_its_nodes(machine, contract):
    machine.plug()
    machine.captures.clear()
    records = diagnostics.diagnose(env=machine.environment())
    assert_contract(contract, records)
    identity = by_check(records)["identity"]
    assert identity["level"] == "error" and identity["code"] == "NoCaptureNode"
    assert "video14" in identity["message"] and "video15" in identity["message"]


def test_a_full_speed_link_warns(machine, contract):
    machine.plug(speed="12")
    records = diagnostics.diagnose(env=machine.environment())
    assert_contract(contract, records)
    link = by_check(records)["usb link"]
    assert link["level"] == "warn" and link["code"] == "UsbLinkSlow"


def test_a_camera_with_a_usb_serial_keys_its_hardware_id_on_it(machine):
    machine.plug(serial="RMTK0001")
    entity = diagnostics.diagnose("RMTK0001", env=machine.environment())[0]
    assert entity["hardware_id"] == "usb:3564:fef4:RMTK0001"
    assert entity["identity"]["serial_number"] == "RMTK0001"


def test_every_device_id_form_selects_the_same_camera(machine):
    machine.plug()
    machine.plug("3-2", videos=(2, 3), devnum=9, vendor="046d")  # a Logitech webcam: never claimed
    environment = machine.environment()
    by_id = machine.dev / "v4l" / "by-id" / "usb-Remo_Tech_OBSBOT_Tiny_4K-video-index0"
    sysfs = machine.sys / "devices" / "pci0000:00" / "usb1" / "1-1"
    for device in (
        "1-1",
        "usb:1-1",
        HARDWARE_ID,
        str(machine.dev / "video14"),
        str(machine.dev / "video15"),
        str(by_id),
        str(sysfs),
        "host/usb1/port-1-1/usb-1-1",
    ):
        records = diagnostics.diagnose(device, env=environment)
        assert records[0]["record"] == "entity" and records[0]["path"] == PATH, device
    assert [camera.port for camera in diagnostics.list_cameras(environment)] == ["1-1"]


def test_an_unknown_device_is_one_not_found_event(machine, contract):
    machine.plug()
    records = diagnostics.diagnose("usb:9-9", env=machine.environment())
    assert_contract(contract, records)
    assert len(records) == 1 and records[0]["code"] == "DeviceNotFound"
    assert records[0]["args"]["plugged"] == [HARDWARE_ID]


def test_no_camera_plugged_is_no_records(machine):
    assert diagnostics.diagnose(env=machine.environment()) == []


# ----- who holds the camera ----------------------------------------------------------------------
def test_a_viewer_holding_the_capture_node_is_named_and_the_controls_are_still_read(
    machine, contract
):
    machine.plug()
    machine.process(
        4076777,
        ("/pkg/.venv/bin/python3", "/pkg/.venv/bin/obsbot-viewer"),
        comm="obsbot-viewer",
        holds=(machine.dev / "video14",),
    )
    records = diagnostics.diagnose(env=machine.environment())
    assert_contract(contract, records)
    checks = by_check(records)
    assert checks["stream"]["level"] == "ok"
    assert checks["stream"]["message"].startswith(
        f"held by obsbot-viewer (pid 4076777) on {machine.dev / 'video14'}; its stream is not"
    )
    assert values(checks["stream"])["port_holders"] == "4076777 obsbot-viewer"
    assert checks["image controls"]["level"] == "ok"


def test_an_interpreters_holder_is_named_by_its_module_or_script(machine):
    machine.plug()
    machine.process(
        500,
        ("python3", "-m", "bam_rack_twin.hardware", "record"),
        comm="python3",
        holds=(machine.dev / "video15",),
    )
    machine.process(
        501,
        ("python3", "/home/bam/grab.py"),
        comm="python3",
        holds=(machine.dev / "bus" / "usb" / "001" / "006",),
    )
    camera = diagnostics.list_cameras(machine.environment())[0]
    holders = diagnostics.scan_holders(camera, machine.environment())
    assert [holder.pair for holder in holders] == ["500 bam_rack_twin.hardware", "501 grab"]


def test_this_process_and_unrelated_processes_are_never_holders(machine):
    machine.plug()
    machine.process(
        1,
        ("python3", "-m", "driver_obsbot.diagnostics"),
        comm="python3",
        holds=(machine.dev / "video14",),
    )  # own_pid = 1 in the fake environment
    machine.process(77, ("cat",), comm="cat", holds=(machine.root / "elsewhere",))
    camera = diagnostics.list_cameras(machine.environment())[0]
    assert diagnostics.scan_holders(camera, machine.environment()) == []


def test_a_real_process_holding_the_node_read_only_is_found_in_the_real_proc(machine):
    machine.plug()
    node = machine.dev / "video14"
    holder = subprocess.Popen(
        [
            sys.executable,
            "-c",
            f"f = open({str(node)!r}, 'rb'); print('open', flush=True); "
            "import time; time.sleep(30)",
        ],
        stdout=subprocess.PIPE,
        text=True,
    )
    try:
        assert holder.stdout.readline().strip() == "open"
        environment = machine.environment(proc_root=Path("/proc"))
        environment.own_pid = os.getpid()
        camera = diagnostics.list_cameras(environment)[0]
        found = [h for h in diagnostics.scan_holders(camera, environment) if h.pid == holder.pid]
        assert found and found[0].node == str(node)
        assert found[0].program.startswith("python")  # inline -c code names no program
        code, records = diagnostics.act("1-1", "open_console", HARDWARE_ID, env=environment)
        assert code == 3 and reason(records) == "BusyHeldBy"
        assert f"{holder.pid} " in records[0]["args"]["holders"][0]
    finally:
        holder.kill()
        holder.wait(timeout=5)
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        if not [h for h in diagnostics.scan_holders(camera, environment) if h.pid == holder.pid]:
            break
        time.sleep(0.05)
    assert not [h for h in diagnostics.scan_holders(camera, environment) if h.pid == holder.pid]


# ----- act ---------------------------------------------------------------------------------------
def test_open_console_dry_run_builds_the_viewer_argv_and_runs_nothing(machine):
    machine.plug()
    code, records = diagnostics.act(
        "usb:1-1", "open_console", dry_run=True, env=machine.environment()
    )
    assert code == 0 and len(records) == 1 and machine.spawned == []
    result = records[0]
    assert result["record"] == "action-result" and result["dry_run"] is True
    assert result["command_kind"] == "argv"
    assert result["command"] == VIEWER_ARGV + [str(machine.dev / "video14")]
    assert result["confirm_required"] is True and result["confirm_token"] == HARDWARE_ID
    assert result["preconditions"] == [
        {
            "check": "camera_free",
            "text": diagnostics.CAMERA_FREE[1],
            "state": "pass",
            "detail": "no holder",
        }
    ]
    assert result["path"] == PATH and result["title"] == "Open console (qv4l2)"


def test_the_dry_run_shows_the_holder_as_a_failed_precondition(machine):
    machine.plug()
    machine.process(
        4076777, ("obsbot-viewer",), comm="obsbot-viewer", holds=(machine.dev / "video14",)
    )
    _, records = diagnostics.act("1-1", "open_console", dry_run=True, env=machine.environment())
    precondition = records[0]["preconditions"][0]
    assert precondition["state"] == "fail"
    assert precondition["detail"].startswith("held by obsbot-viewer (pid 4076777)")


def test_open_console_starts_the_viewer_detached_only_after_the_confirm(machine, contract):
    machine.plug()
    environment = machine.environment()
    code, records = diagnostics.act("1-1", "open_console", env=environment)
    assert code == 3 and reason(records) == "ConfirmRequired" and machine.spawned == []
    code, records = diagnostics.act("1-1", "open_console", "usb:1-1", env=environment)
    assert code == 3 and reason(records) == "ConfirmMismatch" and machine.spawned == []
    code, records = diagnostics.act("1-1", "open_console", HARDWARE_ID, env=environment)
    assert_contract(contract, records)
    assert code == 0 and records[0]["code"] == "ActionCompleted"
    assert records[0]["args"]["pid"] == 4242  # the host remembers it: "obsbot-viewer open (pid N)"
    assert machine.spawned == [
        (VIEWER_ARGV + [str(machine.dev / "video14")], machine.root / "open_console.log")
    ]


def test_open_console_refuses_while_the_camera_is_held(machine, contract):
    machine.plug()
    machine.process(
        4076777,
        ("/pkg/.venv/bin/python3", "/pkg/.venv/bin/obsbot-viewer"),
        comm="obsbot-viewer",
        holds=(machine.dev / "video14",),
    )
    code, records = diagnostics.act("1-1", "open_console", HARDWARE_ID, env=machine.environment())
    assert_contract(contract, records)
    assert code == 3 and reason(records) == "BusyHeldBy" and machine.spawned == []
    assert "held by obsbot-viewer (pid 4076777)" in records[0]["message"]
    assert records[0]["args"]["holders"] == ["4076777 obsbot-viewer"]


def test_open_console_falls_back_to_guvcview_and_names_it(machine):
    machine.plug()
    machine.installed.pop("qv4l2")
    _, records = diagnostics.act("1-1", "open_console", dry_run=True, env=machine.environment())
    assert records[0]["command"] == ["/usr/bin/guvcview", "-d", str(machine.dev / "video14")]
    assert records[0]["title"] == "Open console (guvcview)"


def test_open_console_refuses_without_a_console_and_for_unknown_or_missing_targets(machine):
    machine.plug()
    environment = machine.environment()
    assert reason(diagnostics.act("1-1", "reset_image", HARDWARE_ID, env=environment)[1]) == (
        "UnknownAction"
    )
    assert reason(diagnostics.act("9-9", "open_console", HARDWARE_ID, env=environment)[1]) == (
        "DeviceNotFound"
    )
    machine.installed.clear()
    code, records = diagnostics.act("1-1", "open_console", HARDWARE_ID, env=environment)
    assert code == 3 and reason(records) == "ToolMissing" and machine.spawned == []
    assert "sudo apt install qv4l2" in records[0]["message"]


def test_the_real_spawn_starts_a_new_session_that_outlives_the_plugin(tmp_path):
    log = tmp_path / "console.log"
    pid = diagnostics._spawn_detached([sys.executable, "-c", "import os; print(os.getsid(0))"], log)
    try:
        os.waitpid(pid, 0)
    except ChildProcessError:
        pass
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline and not re.search(r"^\d+$", log.read_text(), re.M):
        time.sleep(0.05)
    session = int(re.findall(r"^(\d+)$", log.read_text(), re.M)[-1])
    assert session == pid != os.getsid(0)  # its own session leader, not ours


def test_main_writes_act_records_to_the_record_fd_when_the_host_names_one(machine, monkeypatch):
    machine.plug()
    read_end, write_end = os.pipe()
    monkeypatch.setenv(diagnostics.RECORD_FD_ENV, str(write_end))
    code = diagnostics.main(
        ["act", "--device", "1-1", "--action", "open_console", "--dry-run"],
        env=machine.environment(),
    )
    with os.fdopen(read_end) as pipe:
        line = pipe.readline()
    assert code == 0 and json.loads(line)["record"] == "action-result"


def test_main_diagnose_prints_one_json_line_per_record(machine):
    machine.plug()
    out = io.StringIO()
    assert (
        diagnostics.main(["diagnose", "--device", "1-1"], env=machine.environment(), stream=out)
        == 0
    )
    lines = out.getvalue().splitlines()
    assert len(lines) == 6 and all(
        json.loads(line)["schema"] == diagnostics.SCHEMA for line in lines
    )


# ----- the real camera (read-only) ---------------------------------------------------------------
def test_diagnose_on_the_attached_camera_emits_valid_records(contract):
    environment = Environment()
    cameras = [camera for camera in diagnostics.list_cameras(environment) if camera.capture_node]
    if not cameras:
        pytest.skip("no OBSBOT camera attached")
    records = diagnostics.diagnose(f"usb:{cameras[0].port}", env=environment)
    assert_contract(contract, records)
    checks = by_check(records)
    assert set(checks) == {"identity", "usb link", "image controls", "pan tilt zoom", "stream"}
    assert checks["identity"]["level"] == "ok"
    assert checks["pan tilt zoom"]["level"] == "ok"
    # the dry run names the same node the diagnose found, and runs nothing
    code, result = diagnostics.act(
        f"usb:{cameras[0].port}", "open_console", dry_run=True, env=environment
    )
    assert code == 0 and result[0]["command"][-1] == str(cameras[0].capture_node)


# ----- D4: the RobotDx page fills, from the driver's own read path against the firmware twin --------------------
def test_d4_the_robotdx_page_fills_from_the_firmware_twin(machine, contract):
    """Fake sysfs / dev / proc (host facts), and the control plane is the firmware twin's (the real driver's
    V4l2ControlPlane with only the ioctl replaced): every check is answered, every control has a row, the gimbal
    reads in degrees, and the Utilities action is there. Nothing here opens a device."""

    from driver_obsbot.controls import PTZ_CONTROLS, TINY_4K
    from driver_obsbot.firmware_twin import TwinControlPlane, reset_twins, twin_device

    reset_twins()
    try:
        device = twin_device("twin:robotdx")
        device.target = [10.0, -4.0, 20.0]  # where the twin's firmware says the gimbal is aimed
        machine.plug()
        environment = machine.environment()
        environment.open_controls = lambda path: TwinControlPlane(path, device)
        records = diagnostics.diagnose("usb:1-1", env=environment)
    finally:
        reset_twins()
    assert_contract(contract, records)
    checks = by_check(records)
    # State: every check answered, none unknown
    assert list(checks) == ["identity", "usb link", "image controls", "pan tilt zoom", "stream"]
    assert {record["level"] for record in checks.values()} == {"ok"}
    # Config: one row per image control of the table, each with value, default and range
    image = values(checks["image controls"])
    assert set(image) == {spec.name for spec in TINY_4K if spec.name not in PTZ_CONTROLS}
    assert image["brightness"] == "50 (default 50, 0..100)"
    assert image["white_balance_temperature_k"].endswith(", inactive)"), "inactive under auto white balance"
    # State: the gimbal in degrees, the driver's sign convention
    ptz = {item["key"]: item["value"] for item in checks["pan tilt zoom"]["measurements"]}
    assert ptz == {"pan": 10.0, "tilt": -4.0, "zoom": 20}
    # Utilities: the standard debugging window
    entity = records[0]
    assert [action["title"] for action in entity["actions"]] == ["Open console (qv4l2)"]
