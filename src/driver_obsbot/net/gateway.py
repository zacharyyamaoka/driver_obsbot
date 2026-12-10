"""obsbot_gateway: the one long-lived dora connection on a machine, served to CLIs over a local socket.

WHY a gateway (netbelt's lesson, 2026-11-15, hyper_rgb netbelt/gateway.py): in dora 0.5.0 a
dynamic node that connects AFTER a multi-machine dataflow has started never gets its Subscribe
answered (binaries/daemon/src/pending.rs @ v0.5.0), so a CLI that is itself a dora node works once.
A NORMAL node is spawned at dataflow start and subscribes in time; it holds the connection for the
dataflow's life, and ``obsbot-net`` talks to it over a socket, with no dora in the CLI process.

The same file runs on both machines:

- dataflow ``obsbot`` (bam-gpu): inputs from ``obsbot_node``; a unix socket
  (``~/.local/share/obsbot-net/run/obsbot.sock``, mode 0600).
- any other machine's own dataflow, should one ever carry the camera's topics there (a bridge is not
  built): TCP on 127.0.0.1 (``OBSBOT_NET_TCP``, default port 47911), loopback only.
- optionally, on bam-gpu, ALSO a LAN TCP listener (``OBSBOT_NET_LAN=192.168.1.65:47911``) that
  accepts only peers in ``OBSBOT_NET_LAN_ALLOW`` (default 192.168.1.0/24 and loopback), so a CLI
  on another LAN machine reaches the camera with no dora node on that machine.
  WHY it exists (2026-11-14): on Windows dora stops a node with a console-wide Ctrl+C, so a
  camera node on machine ``hyper`` could take the belt's node down with it when stopped; the LAN
  listener reaches the Windows box without touching its daemon. WHY it adds no new trust
  boundary: the socket has no authentication, but the dora coordinator (53290) and zenoh (5456)
  on this host already accept any LAN peer, and they run code. It never binds a public address.

Wire (newline-delimited JSON on the socket):

    client  -> gateway : a CameraCommand JSON object (protocol.py), or {"subscribe": ["image"]}
    gateway -> client  : {"state": {...}, "rx_wall": t} and {"health": {...}, "rx_wall": t} as they
                         arrive (the cached latest of each at once on connect, so ``status`` costs no
                         dora round trip); {"reply": {...}} for every reply (clients filter by
                         sender + seq); {"image": meta, "jpeg_b64": "..."} per frame to subscribers
                         only; {"snapshot": meta, "jpeg_b64": "..."} to the client that asked.

A ``snapshot`` without ``full`` is answered here from the latest cached frame (the first one
captured after ``after_wall`` when given), so a picture costs no round trip to the camera; a
``full`` one goes to the node, which encodes the capture resolution.

WHY a pure relay otherwise: it never invents a command. Dora inputs: image, state, health, reply,
snapshot. Output: command.
"""

from __future__ import annotations

import base64
import ipaddress
import json
import os
import queue
import socket
import stat
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from .protocol import CameraCommand, CameraReply, gateway_address, is_loopback, lan_listen

MAX_LINE = 64 * 1024
CLIENT_SEND_TIMEOUT_S = 0.5  # a client that cannot take a line for this long is dropped
LOCAL_SNAPSHOT_TIMEOUT_S = 6.0  # a non-full snapshot waiting for a frame after `after_wall`
FULL_SNAPSHOT_TIMEOUT_S = 15.0  # how long a forwarded full snapshot's route is remembered
NODE_INPUTS = ("image", "state", "health", "reply", "snapshot")


def _text_of(value: Any) -> str:
    if isinstance(value, str):  # an in-process caller (the tests' loopback graph)
        return value
    try:
        return str(value[0].as_py())
    except Exception:  # noqa: BLE001
        return str(value)


def _plain(metadata: dict[str, Any]) -> dict[str, Any]:
    """Event metadata as JSON-safe values. WHY: dora 0.5.0 adds its own keys, e.g. ``timestamp`` as a
    datetime, which json.dumps refuses (it crashed the first gateway on its first snapshot)."""

    out: dict[str, Any] = {}
    for key, value in metadata.items():
        if value is None or isinstance(value, (str, int, float, bool)):
            out[key] = value
        elif hasattr(value, "isoformat"):
            out[key] = value.isoformat()
        elif isinstance(value, (list, tuple)):
            out[key] = [item if isinstance(item, (str, int, float, bool)) else str(item)
                        for item in value]
        else:
            out[key] = str(value)
    return out


def _bytes_of(value: Any) -> bytes:
    if isinstance(value, (bytes, bytearray, memoryview)):
        return bytes(value)
    try:
        return value.to_numpy(zero_copy_only=False).tobytes()
    except Exception:  # noqa: BLE001
        return bytes(value.to_pylist())


class _Client:
    def __init__(self, sock: socket.socket, name: str) -> None:
        self.sock = sock
        self.name = name
        self.lock = threading.Lock()
        self.alive = True
        self.images = False  # subscribed to the image stream

    def send_line(self, line: str) -> bool:
        if not self.alive:
            return False
        try:
            with self.lock:
                self.sock.sendall(line.encode() + b"\n")
            return True
        except OSError:
            self.alive = False
            return False

    def close(self) -> None:
        self.alive = False
        try:
            self.sock.close()
        except OSError:
            pass


@dataclass
class _Pending:
    client: _Client
    command: CameraCommand
    deadline: float  # monotonic


class CameraGateway:
    """Local socket <-> dora relay. Every dora call happens on the thread that runs :meth:`run`;
    socket threads only queue work, so the dora Node is never shared across threads."""

    def __init__(self, address: tuple[str, Any] | None = None, log=print,
                 lan: tuple[tuple[str, int], tuple[Any, ...]] | None = None) -> None:
        self.address = address or gateway_address()
        self.lan = lan  # ((host, port), allowed networks) or None
        self.log = log
        self.inbox: queue.Queue[tuple[_Client, CameraCommand]] = queue.Queue()
        self.clients: list[_Client] = []
        self.clients_lock = threading.Lock()
        self.latest: dict[str, str] = {}  # kind -> the last line sent for it (state, health)
        self.latest_image: tuple[dict[str, Any], bytes] | None = None
        self.local_waits: list[_Pending] = []  # non-full snapshots waiting for a newer frame
        self.full_routes: dict[tuple[str, int], tuple[_Client, float]] = {}
        self.stop = threading.Event()
        self.server: socket.socket | None = None
        self.lan_server: socket.socket | None = None
        self._counter = 0

    # ---- socket side ----------------------------------------------------------------------
    def listen(self) -> None:
        kind, where = self.address
        if kind == "unix":
            server = self._listen_unix(Path(where))
        else:
            host, port = where
            if not is_loopback(host):
                raise RuntimeError(f"obsbot_gateway listens on loopback only, not {host!r}")
            server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server.bind((host, int(port)))
        server.listen(16)
        server.settimeout(0.2)
        self.server = server
        threading.Thread(target=self._accept_loop, args=(server, self._local_peer),
                         name="gateway-accept", daemon=True).start()
        self.log(f"obsbot_gateway listening on {kind} {where}")
        if self.lan is not None and not self._start_lan():
            threading.Thread(target=self._retry_lan, name="gateway-lan-retry", daemon=True).start()

    def _start_lan(self) -> bool:
        """The optional LAN listener. WHY never fatal: the local socket is what this host's tools,
        the supervisor and RobotDx use; a LAN address that is gone (DHCP, cable) must not take it down."""

        (host, port), networks = self.lan
        lan_server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            lan_server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            lan_server.bind((host, int(port)))
            lan_server.listen(16)
        except OSError as exc:
            lan_server.close()
            self.log(f"obsbot_gateway: LAN listener {host}:{port} not started ({exc}); retrying every 30 s")
            return False
        lan_server.settimeout(0.2)
        self.lan_server = lan_server
        threading.Thread(target=self._accept_loop,
                         args=(lan_server, lambda peer: _peer_allowed(peer, networks)),
                         name="gateway-accept-lan", daemon=True).start()
        self.log(f"obsbot_gateway ALSO listening on LAN tcp {host}:{port}, peers "
                 f"{', '.join(str(n) for n in networks)}")
        return True

    def _retry_lan(self) -> None:
        while not self.stop.wait(30.0):
            if self._start_lan():
                return

    def _local_peer(self, peer: Any) -> bool:
        return self.address[0] == "unix" or is_loopback(str(peer[0]))

    def _listen_unix(self, path: Path) -> socket.socket:
        path.parent.mkdir(parents=True, exist_ok=True)
        if path.exists() or path.is_symlink():
            if not stat.S_ISSOCK(path.lstat().st_mode):
                raise RuntimeError(f"{path} exists and is not a socket; refusing to replace it")
            probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            probe.settimeout(0.5)
            try:
                probe.connect(str(path))
            except OSError:
                path.unlink()  # stale socket from a dead gateway
            else:
                probe.close()
                raise RuntimeError(f"another obsbot_gateway is serving {path}; set OBSBOT_NET_SOCKET")
            finally:
                probe.close()
        server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        old_umask = os.umask(0o177)  # user-only (0600)
        try:
            server.bind(str(path))
        finally:
            os.umask(old_umask)
        return server

    def _accept_loop(self, server: socket.socket, allowed) -> None:
        while not self.stop.is_set():
            try:
                sock, peer = server.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            if not allowed(peer):
                self.log(f"obsbot_gateway: refused a connection from {peer!r} (not an allowed peer)")
                sock.close()
                continue
            self._counter += 1
            client = _Client(sock, f"client-{self._counter}")
            sock.settimeout(CLIENT_SEND_TIMEOUT_S)
            for line in list(self.latest.values()):
                client.send_line(line)
            with self.clients_lock:
                self.clients.append(client)
            threading.Thread(target=self._read_loop, args=(client,), name=client.name,
                             daemon=True).start()

    def _read_loop(self, client: _Client) -> None:
        buf = b""
        try:
            while client.alive and not self.stop.is_set():
                try:
                    chunk = client.sock.recv(4096)
                except socket.timeout:  # the timeout is for sends (never stall the dora loop)
                    continue
                if not chunk:
                    break
                buf += chunk
                if len(buf) > MAX_LINE and b"\n" not in buf:
                    break
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    self._on_client_line(client, line.decode(errors="replace").strip())
        except OSError:
            pass
        finally:
            client.close()
            with self.clients_lock:
                if client in self.clients:
                    self.clients.remove(client)

    def _on_client_line(self, client: _Client, line: str) -> None:
        if not line:
            return
        try:
            data = json.loads(line)
        except ValueError:
            data = None
        if isinstance(data, dict) and "subscribe" in data:
            client.images = "image" in (data.get("subscribe") or [])
            return
        try:
            command = CameraCommand.from_json(line)  # validate here: the node only sees good JSON
        except Exception as exc:  # noqa: BLE001
            refusal = CameraReply(seq=-1, sender="?", op="?", accepted=False,
                                  reason=f"gateway: bad command: {exc}")
            client.send_line(json.dumps({"reply": json.loads(refusal.to_json()),
                                         "rx_wall": time.time()}))
            return
        self.inbox.put((client, command))

    # ---- relaying -----------------------------------------------------------------------------
    def _broadcast(self, line: str, *, images_only: bool = False) -> None:
        with self.clients_lock:
            clients = list(self.clients)
        for client in clients:
            if images_only and not client.images:
                continue
            if not client.send_line(line):
                client.close()

    def on_json(self, kind: str, text: str) -> None:
        """A state / health / reply from the node: cache it and relay it to every client.
        WHY rx_wall (this host's clock at receipt): ``status --json`` reports age_s from it, so a
        stale camera reads as unhealthy even across machines whose clocks disagree."""

        try:
            payload = json.dumps({kind: json.loads(text), "rx_wall": time.time()})
        except ValueError:
            return
        if kind in ("state", "health"):
            self.latest[kind] = payload
        self._broadcast(payload)

    @staticmethod
    def _image_line(kind: str, meta: dict[str, Any], jpeg: bytes) -> str:
        return json.dumps({kind: meta, "jpeg_b64": base64.b64encode(jpeg).decode("ascii"),
                           "rx_wall": time.time()})

    def on_image(self, meta: dict[str, Any], jpeg: bytes) -> None:
        self.latest_image = (meta, jpeg)
        if any(client.images for client in self.clients):
            self._broadcast(self._image_line("image", meta, jpeg), images_only=True)
        self._serve_local_waits()

    def on_snapshot(self, meta: dict[str, Any], jpeg: bytes) -> None:
        key = (str(meta.get("sender", "")), int(meta.get("request_seq", -1)))
        route = self.full_routes.pop(key, None)
        if route is not None:
            route[0].send_line(self._image_line("snapshot", meta, jpeg))

    def _answer_local(self, pending: _Pending, meta: dict[str, Any], jpeg: bytes) -> None:
        command = pending.command
        answer = dict(meta, request_seq=command.seq, sender=command.sender, full=False,
                      source="gateway cache")
        pending.client.send_line(self._image_line("snapshot", answer, jpeg))
        reply = CameraReply(seq=command.seq, sender=command.sender, op="snapshot", accepted=True,
                            reason="from the latest frame")
        pending.client.send_line(json.dumps({"reply": json.loads(reply.to_json()),
                                             "rx_wall": time.time()}))

    def _serve_local_waits(self) -> None:
        if not self.local_waits:
            return
        now = time.monotonic()
        keep: list[_Pending] = []
        for pending in self.local_waits:
            image = self.latest_image
            after = pending.command.after_wall
            if image is not None and (after is None or float(image[0].get("wall", 0)) > after):
                self._answer_local(pending, *image)
            elif now > pending.deadline:
                reply = CameraReply(seq=pending.command.seq, sender=pending.command.sender,
                                    op="snapshot", accepted=False,
                                    reason="no frame captured after the requested time within "
                                           f"{LOCAL_SNAPSHOT_TIMEOUT_S:.0f} s (is the camera "
                                           "streaming? see status)")
                pending.client.send_line(json.dumps({"reply": json.loads(reply.to_json()),
                                                     "rx_wall": time.time()}))
            else:
                keep.append(pending)
        self.local_waits = keep

    def _take_inbox(self) -> list[CameraCommand]:
        """Commands for the node; non-full snapshots are kept here."""

        out: list[CameraCommand] = []
        while True:
            try:
                client, command = self.inbox.get_nowait()
            except queue.Empty:
                break
            if command.op == "snapshot" and not command.full:
                self.local_waits.append(_Pending(client, command,
                                                 time.monotonic() + LOCAL_SNAPSHOT_TIMEOUT_S))
                continue
            if command.op == "snapshot":
                self.full_routes[(command.sender, command.seq)] = (
                    client, time.monotonic() + FULL_SNAPSHOT_TIMEOUT_S)
            out.append(command)
        self._serve_local_waits()
        now = time.monotonic()
        self.full_routes = {key: route for key, route in self.full_routes.items()
                            if route[1] > now}
        return out

    # ---- dora side --------------------------------------------------------------------------
    def run(self, node: Any, should_stop=lambda: False) -> None:
        import pyarrow as pa

        if self.server is None:
            self.listen()
        try:
            while not self.stop.is_set() and not should_stop():
                for command in self._take_inbox():
                    node.send_output("command", pa.array([command.to_json()]))
                event = node.next(timeout=0.02)
                if event is None:
                    continue
                kind = event.get("type")
                if kind == "INPUT":
                    try:
                        self.on_event(event["id"], event["value"], event.get("metadata") or {})
                    except Exception as exc:  # noqa: BLE001 - one bad message never ends the relay
                        self.log(f"obsbot_gateway: dropped a {event.get('id')} input: "
                                 f"{type(exc).__name__}: {exc}")
                elif kind == "STOP":
                    self.log("obsbot_gateway: dora STOP, exiting")
                    break
                elif kind == "ERROR" and "timed out" in str(event.get("error", "")):
                    continue  # dora 0.5.0 reports next(timeout=...) expiring as an ERROR event
                elif kind == "ERROR":
                    # WHY not exit: it reports trouble elsewhere (an upstream node failed); keep
                    # relaying while the dataflow lives (restart_policy brings the node back).
                    self.log(f"obsbot_gateway: dora ERROR (continuing): {event.get('error')}")
                elif kind == "INPUT_CLOSED":
                    self.log(f"obsbot_gateway: input closed: {event.get('id')}")
        finally:
            self.close()

    def on_event(self, input_id: str, value: Any, metadata: dict[str, Any]) -> None:
        if input_id in ("state", "health", "reply"):
            self.on_json(input_id, _text_of(value))
        elif input_id == "image":
            self.on_image(_plain(metadata), _bytes_of(value))
        elif input_id == "snapshot":
            self.on_snapshot(_plain(metadata), _bytes_of(value))

    def close(self) -> None:
        self.stop.set()
        if self.lan_server is not None:
            try:
                self.lan_server.close()
            except OSError:
                pass
            self.lan_server = None
        if self.server is not None:
            try:
                self.server.close()
            except OSError:
                pass
            kind, where = self.address
            if kind == "unix":
                try:
                    path = Path(where)
                    if path.exists() and stat.S_ISSOCK(path.lstat().st_mode):
                        path.unlink()
                except OSError:
                    pass
            self.server = None
        with self.clients_lock:
            clients, self.clients = list(self.clients), []
        for client in clients:
            client.close()


def _peer_allowed(peer: Any, networks: tuple[Any, ...]) -> bool:
    try:
        address = ipaddress.ip_address(str(peer[0]))
    except ValueError:
        return False
    return address.is_loopback or any(address in network for network in networks)


def main() -> int:
    from dora import Node

    gateway = CameraGateway(log=lambda text: print(text, flush=True), lan=lan_listen())
    gateway.listen()  # before dora: a socket clash fails the node loudly at spawn
    node = Node()
    gateway.run(node)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
