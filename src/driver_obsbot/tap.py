"""Share the OBSBOT's frames with the rig recorder without sharing the device.

UVC video is exclusive, so one process owns the stream and fans frames out.
This is the Data Recorder's ``jpeg-file`` tap (its docs/CONTRACT.md, agreed
2026-11-13): the latest frame as a JPEG plus a JSON sidecar, both written
atomically, at most 10 per second, at most 960 px wide.

- ``FrameTap`` is the writer; ``obsbot-viewer`` uses it while it owns a stream.
- ``obsbot-tap`` (``main`` here) is the headless owner for when no viewer is
  open: it streams the camera(s) and writes the tap, nothing else.

    cd ~/driver_obsbot
    obsbot-tap                    # every attached OBSBOT, until Ctrl+C

Files: ``$XDG_RUNTIME_DIR/data-recorder/cameras/obsbot.jpg`` (+ ``obsbot.json``; tmpfs)
for the first OBSBOT (lowest USB port), ``obsbot-<port>.jpg`` for any other.
The sidecar: ``{"wall", "width", "height", "pan_deg", "tilt_deg", "zoom",
"device", "usb_port", "seq"}`` -- ``wall`` is host unix time of the capture.
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import tempfile
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

from .types import CameraFrame, PtzState

# WHY tmpfs: the recorder is always on, so a running tap writes ~0.7 MB/s; in
# RAM ($XDG_RUNTIME_DIR) that costs no SSD wear (agreed with the Data Recorder
# Agent 2026-11-13; its rig config reads the same path).
DEFAULT_DIR = Path(os.environ.get("XDG_RUNTIME_DIR") or f"/run/user/{os.getuid()}") / (
    "data-recorder/cameras")
#: The recorder rewrites this every 2 s while it runs (its CONTRACT.md).
DISCOVERY_DOC = Path.home() / ".cache" / "data-recorder" / "rerun.json"
MAX_RATE_HZ = 10.0
MAX_WIDTH = 960  # the recorder's ask: a 300 s ring of 1080p JPEGs is ~1.5 GB of RAM
JPEG_QUALITY = 85
LISTENER_MAX_AGE_S = 10.0


def tap_path(usb_port: str, all_ports: list[str], directory: Path = DEFAULT_DIR) -> Path:
    """``obsbot.jpg`` for the first OBSBOT (lowest USB port), else ``obsbot-<port>.jpg``."""

    first = sorted(all_ports)[0] if all_ports else usb_port
    name = "obsbot.jpg" if usb_port == first else f"obsbot-{usb_port}.jpg"
    return directory / name


def _atomic_write(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    handle, temporary = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
    try:
        with os.fdopen(handle, "wb") as file:
            file.write(data)
        os.replace(temporary, path)
    except BaseException:
        try:
            os.unlink(temporary)
        except OSError:
            pass
        raise


class FrameTap:
    """Write the latest frame for the recorder, throttled, only while it listens.

    WHY only while it listens: 960 px JPEGs at 10 Hz are ~0.7 MB/s, ~60 GB a
    day of SSD writes for nobody when the recorder is not running. The
    recorder's discovery doc being fresh is the sign that it is. ``always``
    turns the check off (tests, debugging).
    """

    def __init__(
        self,
        path: Path,
        *,
        max_rate_hz: float = MAX_RATE_HZ,
        max_width: int = MAX_WIDTH,
        quality: int = JPEG_QUALITY,
        listener_doc: Path | None = DISCOVERY_DOC,
        always: bool = False,
        clock: Callable[[], float] = time.time,
        monotonic: Callable[[], float] = time.monotonic,
    ):
        self.path = Path(path)
        self.sidecar = self.path.with_suffix(".json")
        self.min_interval_s = 1.0 / max_rate_hz
        self.max_width = max_width
        self.quality = quality
        self.listener_doc = listener_doc
        self.always = always
        self.clock = clock
        self.monotonic = monotonic
        self.last_write = float("-inf")
        self.written = 0
        self._listener_checked = float("-inf")
        self._listener_alive = False

    def listening(self) -> bool:
        if self.always or self.listener_doc is None:
            return True
        now = self.clock()
        if now - self._listener_checked > 1.0:  # stat at most once a second
            self._listener_checked = now
            try:
                self._listener_alive = now - self.listener_doc.stat().st_mtime < LISTENER_MAX_AGE_S
            except OSError:
                self._listener_alive = False
        return self._listener_alive

    def offer(
        self,
        frame: CameraFrame,
        *,
        ptz: PtzState | None = None,
        device: str = "",
        usb_port: str = "",
        seq: int = 0,
    ) -> bool:
        """Write ``frame`` if a write is due and someone listens; True if written."""

        now = self.monotonic()
        if now - self.last_write < self.min_interval_s or not self.listening():
            return False
        import cv2

        pixels = frame.pixels
        height, width = pixels.shape[:2]
        if width > self.max_width:
            height = round(height * self.max_width / width)
            width = self.max_width
            pixels = cv2.resize(pixels, (width, height), interpolation=cv2.INTER_AREA)
        ok, encoded = cv2.imencode(".jpg", pixels, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok:
            return False
        # Host wall time of the capture, from the frame's monotonic stamp.
        wall = self.clock() - (self.monotonic() - frame.sample_time_s)
        sidecar: dict[str, Any] = {
            "wall": round(wall, 4), "width": width, "height": height,
            "pan_deg": None if ptz is None else round(ptz.pan_deg, 2),
            "tilt_deg": None if ptz is None else round(ptz.tilt_deg, 2),
            "zoom": None if ptz is None else ptz.zoom,
            "device": device, "usb_port": usb_port, "seq": seq,
        }
        # WHY the JPEG first: the sidecar must never describe a newer frame
        # than the JPEG on disk.
        _atomic_write(self.path, encoded.tobytes())
        _atomic_write(self.sidecar, (json.dumps(sidecar) + "\n").encode())
        self.last_write = now
        self.written += 1
        return True


# --------------------------------------------------------------- obsbot-tap


def _usb_port(device_path: str) -> str:
    from .discovery import _SYSFS_VIDEO4LINUX

    try:
        return (_SYSFS_VIDEO4LINUX / Path(device_path).name / "device" / "..").resolve().name
    except OSError:
        return Path(device_path).name


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="obsbot-tap",
        description="Own the OBSBOT stream(s) and write the Data Recorder's jpeg-file tap.")
    parser.add_argument("--device", action="append", default=[],
                        help="/dev/videoN (repeatable); default: every OBSBOT attached")
    parser.add_argument("--dir", type=Path, default=DEFAULT_DIR)
    parser.add_argument("--rate", type=float, default=MAX_RATE_HZ)
    parser.add_argument("--width", type=int, default=MAX_WIDTH)
    parser.add_argument("--always", action="store_true",
                        help="write even when the recorder is not running")
    parser.add_argument("--seconds", type=float, default=0.0, help="stop after this long")
    arguments = parser.parse_args(argv)

    from .camera import ObsbotPtzCamera
    from .discovery import find_obsbot_cameras, stream_holders

    stop: list[str] = []
    for number in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(number, lambda signum, _frame: stop.append(signal.Signals(signum).name))

    devices = arguments.device or [camera.device_path for camera in find_obsbot_cameras()]
    if not devices:
        print("obsbot-tap: no OBSBOT camera attached", file=sys.stderr)
        return 1
    ports = {device: _usb_port(device) for device in devices}
    all_ports = [_usb_port(camera.device_path) for camera in find_obsbot_cameras()] or list(
        ports.values())
    started = time.monotonic()
    cameras: dict[str, Any] = {}
    taps = {device: FrameTap(tap_path(ports[device], all_ports, arguments.dir),
                             max_rate_hz=arguments.rate, max_width=arguments.width,
                             always=arguments.always)
            for device in devices}
    seq = dict.fromkeys(devices, 0)
    pose: dict[str, Any] = dict.fromkeys(devices)
    next_retry = dict.fromkeys(devices, 0.0)
    next_pose = dict.fromkeys(devices, 0.0)
    try:
        def expired() -> bool:
            return bool(arguments.seconds) and time.monotonic() - started > arguments.seconds

        while not stop and not expired():
            for device in devices:
                camera = cameras.get(device)
                now = time.monotonic()
                if camera is None:
                    if now < next_retry[device]:
                        continue
                    camera = ObsbotPtzCamera(device, width=1920, height=1080, image_controls=None)
                    try:
                        camera.open()
                    except Exception as exc:  # held (the viewer writes the tap then) or gone
                        holder = stream_holders(device)
                        print(f"obsbot-tap: {device} not streaming: "
                              f"{'held by ' + holder if holder else exc}; retrying in 2 s",
                              file=sys.stderr, flush=True)
                        camera.close()
                        next_retry[device] = now + 2.0
                        continue
                    cameras[device] = camera
                    print(f"obsbot-tap: {device} -> {taps[device].path}", flush=True)
                observation = camera.observe()
                if not observation.ok or observation.frame is None:
                    camera.close()
                    cameras.pop(device, None)
                    next_retry[device] = now + 2.0
                    continue
                if now >= next_pose[device]:
                    try:
                        pose[device] = camera.ptz
                    except Exception:
                        pose[device] = None
                    next_pose[device] = now + 0.5
                seq[device] += 1
                taps[device].offer(observation.frame, ptz=pose[device], device=device,
                                   usb_port=ports[device], seq=seq[device])
    finally:
        for camera in cameras.values():
            camera.close()
    reason = stop[0] if stop else "done"
    print(f"obsbot-tap: stopped ({reason}); wrote "
          f"{sum(tap.written for tap in taps.values())} frames", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
