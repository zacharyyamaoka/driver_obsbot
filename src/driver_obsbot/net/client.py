"""CameraClient: a user of obsbot_node, through a gateway's socket. Standard library only.

It sends CameraCommand JSON and reads state / health / reply / image / snapshot lines (gateway.py
relays them to and from dora). Every read has a timeout, so the process stays interruptible and
can never block forever. Used by ``obsbot-net`` (cli.py), obsbot-agent's fallback,
the RobotDx plugin and the tests.
"""

from __future__ import annotations

import base64
import json
import select
import socket
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

from .protocol import CameraCommand, CameraReply, default_sender, gateway_address, parse_known


class CameraLinkError(RuntimeError):
    """No gateway (the dataflow is not running), or the gateway went away."""


def connect(address: tuple[str, Any] | None = None, timeout: float = 2.0) -> socket.socket:
    kind, where = address or gateway_address()
    if kind == "unix":
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        target: Any = str(where)
    else:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        target = (where[0], int(where[1]))
    sock.settimeout(timeout)
    try:
        sock.connect(target)
    except OSError as exc:
        sock.close()
        raise CameraLinkError(
            f"no obsbot_gateway at {kind} {where}: {exc}. Is the obsbot dataflow running "
            "(dora list; systemctl --user status obsbot-dataflow)?") from exc
    sock.settimeout(None)
    return sock


class CameraClient:
    """One connection to a gateway. ``state`` / ``health`` hold the latest of each, with the
    gateway's receive time (``*_rx_wall``) so age is measured on one host's clock."""

    def __init__(self, sender: str | None = None, address: tuple[str, Any] | None = None,
                 images: bool = False, sock: socket.socket | None = None) -> None:
        self.sender = sender or default_sender()
        self.sock = sock or connect(address)
        self.buf = b""
        self.closed = False
        # WHY wall-clock seq: each CLI run is a new process sharing a sender name, so a counter
        # from 0 would collide with a previous run's late reply; ms since epoch does not.
        self.seq = int(time.time() * 1000) % 2_000_000_000
        self.state: dict[str, Any] | None = None
        self.state_rx_wall: float | None = None
        self.health: dict[str, Any] | None = None
        self.health_rx_wall: float | None = None
        self.replies: list[CameraReply] = []
        self.snapshots: list[tuple[dict[str, Any], bytes]] = []
        self.latest_image: tuple[dict[str, Any], bytes] | None = None
        self.on_image: Callable[[dict[str, Any], bytes], None] | None = None
        self.on_message: Callable[[str, dict[str, Any], float], None] | None = None
        if images:
            self.subscribe_images()

    # ---- sending --------------------------------------------------------------------------
    def _send_line(self, text: str) -> None:
        if self.closed:
            raise CameraLinkError("gateway connection is closed")
        try:
            self.sock.settimeout(2.0)
            self.sock.sendall(text.encode() + b"\n")
        except OSError as exc:
            self.closed = True
            raise CameraLinkError(f"obsbot_gateway went away: {exc}") from exc

    def subscribe_images(self) -> None:
        self._send_line(json.dumps({"subscribe": ["image"]}))

    def send(self, op: str, **fields: Any) -> int:
        self.seq += 1
        command = CameraCommand(op=op, sender=self.sender, seq=self.seq,
                                **{k: v for k, v in fields.items() if v is not None})
        self._send_line(command.to_json())
        return self.seq

    def send_raw(self, text: str) -> None:
        """Send a raw command line as is (tests of the gateway's validation)."""

        self._send_line(text)

    # ---- receiving ------------------------------------------------------------------------
    def pump(self, timeout: float) -> None:
        """Handle what arrives within ``timeout`` s. Raises CameraLinkError if the gateway left."""

        if b"\n" not in self.buf and not self.closed:
            ready, _, _ = select.select([self.sock], [], [], max(0.0, timeout))
            if ready:
                try:
                    chunk = self.sock.recv(1 << 20)
                except OSError:
                    chunk = b""
                if not chunk:
                    self.closed = True
                self.buf += chunk
        while b"\n" in self.buf:
            line, self.buf = self.buf.split(b"\n", 1)
            try:
                message = json.loads(line)
            except ValueError:
                continue
            if isinstance(message, dict):
                self._handle(message)
        if self.closed:
            raise CameraLinkError("obsbot_gateway closed the connection (dataflow stopped?)")

    def _handle(self, message: dict[str, Any]) -> None:
        rx_wall = float(message.get("rx_wall") or time.time())
        for kind in ("state", "health", "reply", "image", "snapshot"):
            body = message.get(kind)
            if not isinstance(body, dict):
                continue
            if self.on_message is not None:
                self.on_message(kind, message, rx_wall)
            if kind == "state":
                self.state, self.state_rx_wall = body, rx_wall
            elif kind == "health":
                self.health, self.health_rx_wall = body, rx_wall
            elif kind == "reply":
                try:
                    reply = parse_known(CameraReply, body)
                except Exception:  # noqa: BLE001
                    continue
                if reply.sender == self.sender or reply.seq == -1:
                    self.replies.append(reply)
            else:
                try:
                    jpeg = base64.b64decode(message.get("jpeg_b64") or "")
                except ValueError:
                    continue
                if kind == "image":
                    self.latest_image = (body, jpeg)
                    if self.on_image is not None:
                        self.on_image(body, jpeg)
                elif body.get("sender") == self.sender:
                    self.snapshots.append((body, jpeg))

    def take_reply(self, seq: int) -> CameraReply | None:
        for index, reply in enumerate(self.replies):
            if reply.seq in (seq, -1):
                return self.replies.pop(index)
        return None

    def wait_reply(self, seq: int, timeout: float) -> CameraReply | None:
        deadline = time.monotonic() + timeout
        while True:
            reply = self.take_reply(seq)
            if reply is not None:
                return reply
            left = deadline - time.monotonic()
            if left <= 0:
                return None
            self.pump(min(0.05, left))

    def request(self, op: str, timeout: float = 3.0, **fields: Any) -> CameraReply | None:
        return self.wait_reply(self.send(op, **fields), timeout)

    def wait_status(self, timeout: float = 3.0) -> bool:
        """True once both a state and a health have arrived (the gateway sends its cached ones
        at connect)."""

        deadline = time.monotonic() + timeout
        while self.state is None or self.health is None:
            left = deadline - time.monotonic()
            if left <= 0:
                return False
            self.pump(min(0.05, left))
        return True

    def snapshot(self, *, full: bool = False, after_wall: float | None = None,
                 timeout: float = 8.0) -> tuple[dict[str, Any], bytes]:
        """One JPEG and its facts. Raises TimeoutError / RuntimeError (refused) with the reason."""

        seq = self.send("snapshot", full=True if full else None, after_wall=after_wall)
        deadline = time.monotonic() + timeout
        refusal: CameraReply | None = None
        while True:
            for index, (meta, jpeg) in enumerate(self.snapshots):
                if int(meta.get("request_seq", -2)) == seq:
                    self.snapshots.pop(index)
                    return meta, jpeg
            reply = self.take_reply(seq)
            if reply is not None and not reply.accepted:
                refusal = reply
                break
            left = deadline - time.monotonic()
            if left <= 0:
                raise TimeoutError(f"no snapshot within {timeout:g} s")
            self.pump(min(0.05, left))
        raise RuntimeError(f"snapshot refused: {refusal.reason}")

    def close(self) -> None:
        self.closed = True
        try:
            self.sock.close()
        except OSError:
            pass


def write_jpeg(path: str | Path, jpeg: bytes) -> str:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_bytes(jpeg)
    return str(target)
