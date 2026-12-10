"""In-process stand-in for the dora graph: obsbot_node's CameraService (on the twin) wired to a real
CameraGateway on a real socket, with no dora. A CLI or client under test talks to the socket exactly
as it does in production; only the dora hop between node and gateway is a direct call.
"""

from __future__ import annotations

import threading
import time
from pathlib import Path

from driver_obsbot.dora_node import CameraService, NodeConfig
from driver_obsbot.net.gateway import CameraGateway
from driver_obsbot.twin import ObsbotPtzCameraTwin, reset_twins


class LoopbackGraph:
    def __init__(self, tmp_path: Path, *, address=None, lan=None, capture="640x360@15",
                 device: str = "twin:test") -> None:
        reset_twins()
        width, height = (int(v) for v in capture.split("@")[0].split("x"))
        rate = float(capture.split("@")[1])
        self.config = NodeConfig(device=device, width=width, height=height, rate_hz=rate,
                                 tap_dir=tmp_path / "tap", tap_always=True,
                                 moves_log=tmp_path / "moves.jsonl", twin=True)
        self.service = CameraService(self.config, camera_factory=ObsbotPtzCameraTwin,
                                     log=lambda _text: None)
        self.socket_path = tmp_path / "obsbot.sock"
        self.gateway = CameraGateway(address or ("unix", self.socket_path), lan=lan,
                                     log=lambda _text: None)
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._loop, daemon=True)

    def _deliver(self, outputs) -> None:
        for output_id, payload, metadata in outputs:
            self.gateway.on_event(output_id, payload, dict(metadata))

    def _loop(self) -> None:
        next_tick = 0.0
        while not self.stop.is_set():
            for command in self.gateway._take_inbox():
                self._deliver(self.service.handle(command))
            now = time.monotonic()
            if now >= next_tick:
                next_tick = now + 0.1
                self._deliver(self.service.tick())
            time.sleep(0.01)

    def __enter__(self) -> LoopbackGraph:
        self.service.start()
        self.gateway.listen()
        self.thread.start()
        deadline = time.monotonic() + 10
        while self.gateway.latest_image is None and time.monotonic() < deadline:
            time.sleep(0.05)
        return self

    def __exit__(self, *_exc) -> None:
        self.stop.set()
        self.thread.join(timeout=3)
        self.gateway.close()
        self.service.close()
