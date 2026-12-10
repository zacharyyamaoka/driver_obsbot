"""The Data Recorder's jpeg-file tap, with fake frames (no camera)."""

from __future__ import annotations

import json
import os
import time

import pytest

from driver_obsbot.tap import FrameTap, tap_path
from driver_obsbot.types import CameraFrame, PtzState

numpy = pytest.importorskip("numpy")
cv2 = pytest.importorskip("cv2")


class Clock:
    def __init__(self) -> None:
        self.now = 1000.0

    def __call__(self) -> float:
        return self.now


def _frame(width=1920, height=1080, stamp=50.0) -> CameraFrame:
    pixels = numpy.zeros((height, width, 3), dtype=numpy.uint8)
    pixels[:, : width // 2] = (0, 0, 255)
    return CameraFrame(pixels=pixels, width=width, height=height, sample_time_s=stamp,
                       pixel_format="MJPG")


def _tap(tmp_path, **kwargs):
    wall, mono = Clock(), Clock()
    mono.now = 50.25
    tap = FrameTap(tmp_path / "obsbot.jpg", always=True, clock=wall, monotonic=mono, **kwargs)
    return tap, wall, mono


def test_writes_a_960_wide_jpeg_and_a_sidecar(tmp_path):
    tap, _wall, _mono = _tap(tmp_path)
    assert tap.offer(_frame(), ptz=PtzState(pan_deg=12.0, tilt_deg=-4.0, zoom=30),
                     device="/dev/video14", usb_port="1-2", seq=7)
    image = cv2.imread(str(tmp_path / "obsbot.jpg"))
    assert image.shape[:2] == (540, 960)  # width capped, aspect kept
    side = json.loads((tmp_path / "obsbot.json").read_text())
    assert side == {"wall": 999.75, "width": 960, "height": 540, "pan_deg": 12.0,
                    "tilt_deg": -4.0, "zoom": 30, "device": "/dev/video14",
                    "usb_port": "1-2", "seq": 7}


def test_at_most_ten_per_second(tmp_path):
    tap, _wall, mono = _tap(tmp_path)
    assert tap.offer(_frame())
    mono.now += 0.05
    assert not tap.offer(_frame())
    mono.now += 0.06
    assert tap.offer(_frame())
    assert tap.written == 2


def test_writes_are_atomic_and_leave_no_temp_files(tmp_path):
    tap, _wall, mono = _tap(tmp_path)
    for _ in range(5):
        tap.offer(_frame())
        mono.now += 0.2
    assert sorted(os.listdir(tmp_path)) == ["obsbot.jpg", "obsbot.json"]


def test_sidecar_is_written_after_the_jpeg(tmp_path):
    tap, _wall, _mono = _tap(tmp_path)
    tap.offer(_frame())
    jpeg_time = (tmp_path / "obsbot.jpg").stat().st_mtime_ns
    assert (tmp_path / "obsbot.json").stat().st_mtime_ns >= jpeg_time


def test_writes_only_while_the_recorder_listens(tmp_path):
    doc = tmp_path / "rerun.json"
    wall, mono = Clock(), Clock()
    wall.now = time.time()
    tap = FrameTap(tmp_path / "cam" / "obsbot.jpg", listener_doc=doc, clock=wall, monotonic=mono)
    assert not tap.offer(_frame())  # no recorder
    doc.write_text("{}")
    wall.now += 2.0  # the gate re-checks at most once a second
    mono.now += 1.0
    assert tap.offer(_frame())
    os.utime(doc, (wall.now - 60, wall.now - 60))  # recorder gone quiet
    wall.now += 2.0
    mono.now += 1.0
    assert not tap.offer(_frame())


def test_the_first_obsbot_gets_the_plain_name():
    assert tap_path("1-2", ["1-2"]).name == "obsbot.jpg"
    assert tap_path("1-2", ["1-4", "1-2"]).name == "obsbot.jpg"
    assert tap_path("1-4", ["1-4", "1-2"]).name == "obsbot-1-4.jpg"
