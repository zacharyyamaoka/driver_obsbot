"""obsbot_node: the OBSBOT as an always-on dora-rs node, a thin wrapper around the base driver.

Zach (2026-11-14 ~23:25): "the node is kinda like always there... and it just streams to a topic,
etc. and now any agent on the same network can basically like access it... We have the base
driver... and now we are basically make a dora rs wrapper around that base driver".

:class:`~driver_obsbot.camera.ObsbotPtzCamera` stays the only code that talks to the camera.
This module adds what a network device needs around it:

- **The single stream owner.** UVC video is exclusive. The node holds the stream from start to
  stop (a capture thread, so the V4L2 queue never serves stale frames), and is the one process
  that writes the Data Recorder's jpeg-file tap, through the same :class:`~.tap.FrameTap` that
  obsbot-tap and obsbot-viewer use, so the recorder reads the same bytes (its CONTRACT.md,
  agreed with the Data Recorder Agent 2026-11-14: the jpg written atomically, nothing else read).
- **Outputs** (``driver_obsbot/net/protocol.py`` defines them): ``image`` (JPEG <= 960 px, <= 10 Hz, dora-hub's
  image metadata), ``state`` (pose, limits, the move log's head, 2 Hz and per move), ``health``
  (1 Hz), ``reply`` (per command), ``snapshot`` (a capture-resolution frame per request).
- **Input** ``command``: goto / move_by / center in degrees, snapshot, ping, and conf_list /
  conf_get / conf_set over the V4L2 controls (raw units; the camera accepts, clamps or refuses).
  Last writer wins, every move logged (protocol.py says why there is no lease); a conf_set that
  moves the gimbal (pan/tilt/zoom_absolute) is logged as a move too.
- **PTZ without a picture.** When another app holds the stream (obsbot-viewer, an old obsbot-tap),
  the node keeps serving pan / tilt / zoom and state over the control plane, which the kernel
  shares (docs/Log.md, Finding 3), says so in ``health``, and retries the stream every 2 s.

Two camera objects, one device: ``control`` (control plane only) answers commands and state;
``capture`` holds the stream. WHY two: a failed stream open closes that object's control plane
(camera.open), and a stream (re)open with warm-up takes ~1 s; neither may stall a command.

WHY it never moves the camera or rewrites image controls on start (dispatcher, 2026-11-14): the
camera's aim is the view of the arm cell other agents rely on, and the image controls are what
a person last dialled in; ``restart_policy: always`` restarts this node at any time, and a restart
must change nothing anyone can see. So ``image_controls=None`` (as obsbot-tap does) and no center().

Run by dora (``dora/dataflow.yml``); configuration by environment:

==========================  =========================================  ===========
``OBSBOT_DEVICE``           /dev/videoN (default: the first OBSBOT)
``OBSBOT_CAPTURE``          WIDTHxHEIGHT@FPS of the stream              1920x1080@15
``OBSBOT_IMAGE_MAX_WIDTH``  the ``image`` topic's width cap             960
``OBSBOT_TAP_DIR``          the Data Recorder tap's directory           tap.DEFAULT_DIR
``OBSBOT_TAP_ALWAYS``       1 = write the tap even with no recorder     0
``OBSBOT_MOVES_LOG``        the move log (JSON lines)                   ~/.local/share/obsbot-net/moves.jsonl
``OBSBOT_TWIN``             1 = the firmware twin (firmware_twin.py)    0
==========================  =========================================  ===========

WHY 15 fps capture: the node publishes and taps at most 10 Hz, and every captured MJPG frame is
decoded; 15 fps halves obsbot-tap's ~30 % of a core on the core the arm's host shares (core 22).
"""

from __future__ import annotations

import json
import os
import queue
import threading
import time
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from driver_obsbot.net.protocol import (
    CONF_OPS,
    EXTERNAL_MOVE_DEG,
    HEALTH_RATE_HZ,
    IMAGE_MAX_WIDTH,
    IMAGE_RATE_HZ,
    JPEG_QUALITY,
    MOVE_OPS,
    OWN_MOVE_WINDOW_S,
    PROTOCOL,
    SETTLE_S,
    STATE_RATE_HZ,
    CameraCommand,
    CameraReply,
    health_message,
    state_message,
)

FULL_SNAPSHOT_TIMEOUT_S = 6.0
FULL_JPEG_QUALITY = 92
STREAM_RETRY_S = 2.0
STREAM_FAILURES_TO_REOPEN = 15
FRAME_STALE_S = 1.0  # health: a frame older than this while "streaming" is a stall
DEFAULT_MOVES_LOG = Path.home() / ".local" / "share" / "obsbot-net" / "moves.jsonl"


@dataclass(frozen=True)
class NodeConfig:
    device: str | None = None
    width: int = 1920
    height: int = 1080
    rate_hz: float = 15.0
    image_max_width: int = IMAGE_MAX_WIDTH
    image_rate_hz: float = IMAGE_RATE_HZ
    jpeg_quality: int = JPEG_QUALITY
    tap_dir: Path | None = None  # None: tap.DEFAULT_DIR
    tap_always: bool = False
    moves_log: Path | None = DEFAULT_MOVES_LOG
    twin: bool = False

    @staticmethod
    def from_env(env: dict[str, str] | None = None) -> NodeConfig:
        env = os.environ if env is None else env
        width, height, rate = 1920, 1080, 15.0
        if env.get("OBSBOT_CAPTURE"):
            size, _, fps = env["OBSBOT_CAPTURE"].partition("@")
            w, _, h = size.lower().partition("x")
            width, height = int(w), int(h)
            rate = float(fps) if fps else rate
        log = env.get("OBSBOT_MOVES_LOG")
        return NodeConfig(
            device=env.get("OBSBOT_DEVICE") or None,
            width=width, height=height, rate_hz=rate,
            image_max_width=int(env.get("OBSBOT_IMAGE_MAX_WIDTH") or IMAGE_MAX_WIDTH),
            tap_dir=Path(env["OBSBOT_TAP_DIR"]) if env.get("OBSBOT_TAP_DIR") else None,
            tap_always=env.get("OBSBOT_TAP_ALWAYS") == "1",
            moves_log=(None if log == "" else Path(log)) if log is not None else DEFAULT_MOVES_LOG,
            twin=env.get("OBSBOT_TWIN") == "1",
        )


def _pose_dict(pose: Any) -> dict[str, Any] | None:
    if pose is None:
        return None
    return {"pan_deg": round(pose.pan_deg, 2), "tilt_deg": round(pose.tilt_deg, 2), "zoom": pose.zoom}


def _encode_jpeg(pixels: Any, max_width: int | None, quality: int) -> tuple[bytes, int, int]:
    import cv2

    height, width = pixels.shape[:2]
    if max_width and width > max_width:
        height = round(height * max_width / width)
        width = max_width
        pixels = cv2.resize(pixels, (width, height), interpolation=cv2.INTER_AREA)
    ok, encoded = cv2.imencode(".jpg", pixels, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        raise RuntimeError("JPEG encode failed")
    return encoded.tobytes(), width, height


class CameraService:
    """Everything obsbot_node does, with no dora in it (the tests drive it directly).

    :meth:`handle` takes a command and returns outputs; :meth:`tick` (every 100 ms) returns the
    outputs due. An output is ``(output_id, payload, metadata)``: payload ``str`` (JSON) or
    ``bytes`` (JPEG).
    """

    def __init__(self, config: NodeConfig | None = None, *,
                 camera_factory: Callable[..., Any] | None = None,
                 clock: Callable[[], float] = time.time,
                 monotonic: Callable[[], float] = time.monotonic,
                 log: Callable[[str], None] = print) -> None:
        self.config = config or NodeConfig()
        if camera_factory is None:
            if self.config.twin:
                from .firmware_twin import FirmwareTwin as camera_factory
            else:
                from .camera import ObsbotPtzCamera as camera_factory
        self.camera_factory = camera_factory
        self.clock, self.monotonic, self.log = clock, monotonic, log
        self.started_wall = clock()
        self.stop = threading.Event()

        self.control: Any = None
        self.device: str | None = self.config.device
        self.usb_port = ""
        self.hardware_id = ""
        self.control_error = ""
        self._next_control_retry = 0.0

        self.capture: Any = None
        self.stream_held_by = ""
        self.stream_error = ""
        self.tap: Any = None
        self._frame_lock = threading.Lock()
        self._latest: tuple[Any, float, int] | None = None  # (frame, capture wall, seq)
        self._frames = 0
        self._stamps: deque[float] = deque(maxlen=64)
        self._capture_thread: threading.Thread | None = None

        self.pose: Any = None  # the last pose read (view frame)
        self.limits: Any = None
        self.moves_seq = 0
        self.last_move: dict[str, Any] | None = None
        self._own_move_until = float("-inf")
        self._last_image_seq = -1
        self._images_published = 0
        self._next_image = 0.0
        self._next_state = 0.0
        self._next_health = 0.0
        self._full_waits: list[tuple[CameraCommand, float, float]] = []  # cmd, after wall, deadline
        # WHY a control thread (2026-11-15, the Windows LAN check read the status stale right after a goto):
        # every V4L2 control transfer (moves, the 2 Hz pose read) runs here, never on the dora thread, so a
        # slow or hung transfer can delay a reply but never frames, state or health. Replies come back
        # through the outbox, which the dora thread drains.
        self._moves: queue.Queue[CameraCommand] = queue.Queue()
        self._outbox: deque[tuple[str, Any, dict[str, Any]]] = deque()
        self._control_thread: threading.Thread | None = None

    # ---- lifecycle ------------------------------------------------------------------------------
    def start(self) -> None:
        self._open_control()
        self._capture_thread = threading.Thread(target=self._capture_loop, name="obsbot-capture",
                                                daemon=True)
        self._capture_thread.start()
        self._control_thread = threading.Thread(target=self._control_loop, name="obsbot-control",
                                                daemon=True)
        self._control_thread.start()

    def close(self) -> None:
        self.stop.set()
        for thread in (self._capture_thread, self._control_thread):
            if thread is not None:
                thread.join(timeout=3.0)
        for camera in (self.capture, self.control):
            if camera is not None:
                try:
                    camera.close()
                except Exception:  # noqa: BLE001
                    pass
        self.capture = self.control = None

    def _open_control(self) -> bool:
        if self.control is not None:
            return True
        now = self.monotonic()
        if now < self._next_control_retry:
            return False
        self._next_control_retry = now + STREAM_RETRY_S
        camera = self.camera_factory(self.config.device, image_controls=None)
        try:
            camera.open_controls()
        except Exception as exc:  # noqa: BLE001 - unplugged, or no OBSBOT: health says so
            self.control_error = f"{type(exc).__name__}: {exc}"
            return False
        self.control, self.control_error = camera, ""
        self.device = camera.device_path
        self._identify()
        try:
            self.limits = camera.limits
            self.pose = camera.ptz
        except Exception as exc:  # noqa: BLE001
            self.control_error = f"{type(exc).__name__}: {exc}"
        self.log(f"obsbot_node: control plane open on {self.device}; pose {_pose_dict(self.pose)} "
                 "(not moved)")
        return True

    def _identify(self) -> None:
        """USB port and RobotDx's key for the camera, and the tap's path (tap.py's naming)."""

        from .tap import DEFAULT_DIR, FrameTap, tap_path

        device = self.device or ""
        if device.startswith("/dev/"):
            from .discovery import _usb_ids, find_obsbot_cameras
            from .tap import _usb_port

            self.usb_port = _usb_port(device)
            vendor, product, serial = _usb_ids(Path(os.path.realpath(device)).name)
            if vendor and product:
                self.hardware_id = (f"usb:{vendor}:{product}:{serial}" if serial
                                    else f"usb:{vendor}:{product}@{self.usb_port}")
            ports = [_usb_port(camera.device_path) for camera in find_obsbot_cameras()]
        else:
            self.usb_port, self.hardware_id, ports = "twin", "twin:obsbot", ["twin"]
        if self.tap is None:
            directory = self.config.tap_dir or DEFAULT_DIR
            self.tap = FrameTap(tap_path(self.usb_port, ports or [self.usb_port], directory),
                                always=self.config.tap_always)

    # ---- capture thread ------------------------------------------------------------------------
    def _capture_loop(self) -> None:
        failures = 0
        next_open = 0.0
        while not self.stop.is_set():
            if self.capture is None:
                now = self.monotonic()
                if now < next_open or self.device is None:
                    self.stop.wait(0.2)
                    continue
                next_open = now + STREAM_RETRY_S
                if self._open_stream():
                    failures = 0
                continue
            observation = self.capture.observe()
            if not observation.ok or observation.frame is None:
                failures += 1
                if failures >= STREAM_FAILURES_TO_REOPEN:
                    self.stream_error = f"stream stopped: {observation.reason}"
                    self.log(f"obsbot_node: {self.stream_error}; reopening")
                    self._close_stream()
                continue
            failures = 0
            frame = observation.frame
            wall = self.clock() - (self.monotonic() - frame.sample_time_s)
            with self._frame_lock:
                self._frames += 1
                self._latest = (frame, wall, self._frames)
                self._stamps.append(frame.sample_time_s)
                seq = self._frames
            if self.tap is not None:
                try:
                    self.tap.offer(frame, ptz=self.pose, device=self.device or "",
                                   usb_port=self.usb_port, seq=seq)
                except Exception as exc:  # noqa: BLE001 - sharing must never stop the stream
                    self.stream_error = f"tap: {type(exc).__name__}: {exc}"

    def _open_stream(self) -> bool:
        from .discovery import stream_holders

        camera = self.camera_factory(self.device, width=self.config.width,
                                     height=self.config.height, rate_hz=self.config.rate_hz,
                                     image_controls=None, warmup_frames=4)
        try:
            camera.open()
        except Exception as exc:  # noqa: BLE001 - held by another app, or unplugged
            try:
                camera.close()
            except Exception:  # noqa: BLE001
                pass
            holders = stream_holders(self.device or "") if (self.device or "").startswith("/dev/") else ""
            if holders != self.stream_held_by:
                self.log(f"obsbot_node: no stream ({'held by ' + holders if holders else exc}); "
                         f"PTZ still works; retrying every {STREAM_RETRY_S:g} s")
            self.stream_held_by, self.stream_error = holders, "" if holders else str(exc)
            return False
        self.capture = camera
        self.stream_held_by, self.stream_error = "", ""
        self.log(f"obsbot_node: streaming {camera.width}x{camera.height}@{self.config.rate_hz:g} "
                 f"from {self.device}; tap {self.tap.path if self.tap else None}")
        return True

    def _close_stream(self) -> None:
        camera, self.capture = self.capture, None
        if camera is not None:
            try:
                camera.close()
            except Exception:  # noqa: BLE001
                pass

    def fps(self) -> float:
        with self._frame_lock:
            stamps = list(self._stamps)
        now = self.monotonic()
        recent = [stamp for stamp in stamps if now - stamp < 2.0]
        if len(recent) < 2:
            return 0.0
        span = recent[-1] - recent[0]
        return round((len(recent) - 1) / span, 1) if span > 0 else 0.0

    # ---- commands ------------------------------------------------------------------------------
    def handle(self, command: CameraCommand) -> list[tuple[str, Any, dict[str, Any]]]:
        if command.op == "ping":
            return [self._reply(command, True, "pong")]
        if command.op == "snapshot":
            if self._latest is None and self.capture is None:
                why = (f"no stream: held by {self.stream_held_by}" if self.stream_held_by
                       else f"no stream: {self.stream_error or self.control_error or 'opening'}")
                return [self._reply(command, False, why)]
            after = max(command.after_wall or 0.0, self.clock() - 0.05)
            self._full_waits.append((command, after, self.monotonic() + FULL_SNAPSHOT_TIMEOUT_S))
            return [self._reply(command, True, "queued: the next frame at capture resolution")]
        if command.op in MOVE_OPS or command.op in CONF_OPS:
            if self._control_thread is None:  # not started (a direct call): do it here
                return self._control_command(command)
            self._moves.put(command)  # the control thread moves; its reply comes through drain()
            return []
        return [self._reply(command, False, f"unknown op {command.op}")]

    def drain(self) -> list[tuple[str, Any, dict[str, Any]]]:
        """Replies and states the control thread finished since the last call (for the dora thread)."""

        out: list[tuple[str, Any, dict[str, Any]]] = []
        while True:
            try:
                out.append(self._outbox.popleft())
            except IndexError:
                return out

    def _control_loop(self) -> None:
        next_poll = 0.0
        while not self.stop.is_set():
            try:
                command = self._moves.get(timeout=0.05)
            except queue.Empty:
                command = None
            if command is not None:
                try:
                    self._outbox.extend(self._control_command(command))
                except Exception as exc:  # noqa: BLE001 - the control thread must outlive any command
                    self._outbox.append(self._reply(command, False, f"{type(exc).__name__}: {exc}"))
            if self.monotonic() >= next_poll:
                next_poll = self.monotonic() + 1.0 / STATE_RATE_HZ
                try:
                    self.poll_pose()
                except Exception as exc:  # noqa: BLE001
                    self.control_error = f"{type(exc).__name__}: {exc}"

    def _move(self, command: CameraCommand) -> list[tuple[str, Any, dict[str, Any]]]:
        if not self._open_control():
            return [self._reply(command, False, f"no camera: {self.control_error}")]
        camera = self.control
        try:
            before = camera.ptz
            if command.op == "goto":
                after = camera.move_to(pan_deg=command.pan_deg, tilt_deg=command.tilt_deg,
                                       zoom=command.zoom)
            elif command.op == "move_by":
                after = camera.move_by(pan_deg=command.pan_deg or 0.0,
                                       tilt_deg=command.tilt_deg or 0.0, zoom=command.zoom or 0)
            else:
                after = camera.center()
        except Exception as exc:  # noqa: BLE001 - unplugged mid-command: refuse, reopen later
            self._drop_control(f"{type(exc).__name__}: {exc}")
            return [self._reply(command, False, f"camera error: {self.control_error}")]
        now = self.clock()
        self.pose = after
        self._own_move_until = self.monotonic() + OWN_MOVE_WINDOW_S
        self._record_move(by=command.sender, op=command.op, before=before, after=after,
                          external=False, reason=command.reason, wall=now)
        reply = self._reply(command, True, "", pose=after, settle_until_wall=now + SETTLE_S)
        return [reply, ("state", self.state_json(), {})]

    def _control_command(self, command: CameraCommand) -> list[tuple[str, Any, dict[str, Any]]]:
        return self._conf(command) if command.op in CONF_OPS else self._move(command)

    def _conf(self, command: CameraCommand) -> list[tuple[str, Any, dict[str, Any]]]:
        """conf_list / conf_get / conf_set on the control plane. The camera decides: a refused value
        (EINVAL, ERANGE, EACCES, an unknown name) is a refusal with its reason and keeps the control
        plane open; any other error means the camera went away, as in :meth:`_move`."""

        from .camera import REFUSAL_ERRNOS
        from .v4l2 import V4l2ControlError

        if not self._open_control():
            return [self._reply(command, False, f"no camera: {self.control_error}")]
        camera = self.control
        name = command.control
        try:
            if command.op == "conf_list":
                table = camera.conf_table()
                return [self._reply(command, True, f"{len(table)} controls", controls=table)]
            if command.op == "conf_get":
                return [self._reply(command, True, "", control=name, value=camera.conf_get(name))]
            before = camera.ptz
            value = camera.conf_set(name, int(command.value))
            after = camera.ptz
        except KeyError as exc:
            return [self._reply(command, False, str(exc.args[0] if exc.args else exc), control=name)]
        except V4l2ControlError as exc:
            if exc.errno in REFUSAL_ERRNOS:
                return [self._reply(command, False, f"refused by the camera: {exc}", control=name)]
            self._drop_control(f"{type(exc).__name__}: {exc}")
            return [self._reply(command, False, f"camera error: {self.control_error}", control=name)]
        except Exception as exc:  # noqa: BLE001 - unplugged mid-command: refuse, reopen later
            self._drop_control(f"{type(exc).__name__}: {exc}")
            return [self._reply(command, False, f"camera error: {self.control_error}", control=name)]
        outputs = []
        now = self.clock()
        if (before.pan_deg, before.tilt_deg, before.zoom) != (after.pan_deg, after.tilt_deg, after.zoom):
            # A raw PTZ write moves the gimbal: logged with its sender like any move, never as external.
            self.pose = after
            self._own_move_until = self.monotonic() + OWN_MOVE_WINDOW_S
            self._record_move(by=command.sender, op="conf_set", before=before, after=after,
                              external=False, reason=command.reason or f"{name}={command.value}", wall=now)
            outputs.append(("state", self.state_json(), {}))
        reply = self._reply(command, True, "" if value == command.value else
                            f"the camera holds {value} (asked {command.value})",
                            control=name, value=value)
        return [reply, *outputs]

    def _drop_control(self, why: str) -> None:
        self.control_error = why
        camera, self.control = self.control, None
        if camera is not None:
            try:
                camera.close()
            except Exception:  # noqa: BLE001
                pass

    def _record_move(self, *, by: str, op: str, before: Any, after: Any, external: bool,
                     reason: str | None, wall: float, holders: str = "") -> None:
        self.moves_seq += 1
        self.last_move = {"seq": self.moves_seq, "wall": round(wall, 3), "by": by, "op": op,
                          "from": _pose_dict(before), "to": _pose_dict(after),
                          "external": external, "holders": holders or None, "reason": reason}
        self.log(f"obsbot_node: move {json.dumps(self.last_move)}")
        if self.config.moves_log is not None:
            try:
                self.config.moves_log.parent.mkdir(parents=True, exist_ok=True)
                with self.config.moves_log.open("a") as log:
                    log.write(json.dumps({"device": self.hardware_id, **self.last_move}) + "\n")
            except OSError as exc:
                self.log(f"obsbot_node: could not append the move log: {exc}")

    def _reply(self, command: CameraCommand, accepted: bool, reason: str, *, pose: Any = None,
               settle_until_wall: float | None = None,
               **conf: Any) -> tuple[str, Any, dict[str, Any]]:
        pose = pose or self.pose
        reply = CameraReply(
            seq=command.seq, sender=command.sender, op=command.op, accepted=accepted,
            reason=reason, pan_deg=None if pose is None else round(pose.pan_deg, 2),
            tilt_deg=None if pose is None else round(pose.tilt_deg, 2),
            zoom=None if pose is None else pose.zoom, settle_until_wall=settle_until_wall,
            moves_seq=self.moves_seq, wall=self.clock(), **conf)
        return ("reply", reply.to_json(), {})

    # ---- periodic ------------------------------------------------------------------------------
    def poll_pose(self) -> None:
        """Read where the camera looks; a change the node did not command is an external move."""

        if not self._open_control():
            return
        try:
            pose = self.control.ptz
        except Exception as exc:  # noqa: BLE001
            self._drop_control(f"{type(exc).__name__}: {exc}")
            return
        previous, self.pose = self.pose, pose
        if previous is None or self.monotonic() < self._own_move_until:
            return
        moved = (abs(pose.pan_deg - previous.pan_deg) > EXTERNAL_MOVE_DEG
                 or abs(pose.tilt_deg - previous.tilt_deg) > EXTERNAL_MOVE_DEG
                 or pose.zoom != previous.zoom)
        if moved:
            from .discovery import stream_holders

            holders = stream_holders(self.device or "") if (self.device or "").startswith("/dev/") else ""
            self._record_move(by="external", op="v4l2", before=previous, after=pose, external=True,
                              reason="moved around the node (direct V4L2 control)",
                              wall=self.clock(), holders=holders)
            # A slewing gimbal reports several poses; one external move is one record.
            self._own_move_until = self.monotonic() + OWN_MOVE_WINDOW_S

    def tick(self) -> list[tuple[str, Any, dict[str, Any]]]:
        outputs: list[tuple[str, Any, dict[str, Any]]] = []
        now = self.monotonic()
        outputs.extend(self.drain())
        if now >= self._next_state:
            self._next_state = now + 1.0 / STATE_RATE_HZ
            if self._control_thread is None:  # not started: nobody else reads the pose
                self.poll_pose()
            outputs.append(("state", self.state_json(), {}))
        if now >= self._next_image:
            image = self.image_output()
            if image is not None:
                self._next_image = now + 1.0 / self.config.image_rate_hz - 0.01
                outputs.append(image)
        outputs.extend(self._serve_full_snapshots())
        if now >= self._next_health:
            self._next_health = now + 1.0 / HEALTH_RATE_HZ
            outputs.append(("health", self.health_json(), {}))
        return outputs

    def _frame_meta(self, frame: Any, wall: float, seq: int, width: int, height: int) -> dict[str, Any]:
        pose = self.pose
        meta: dict[str, Any] = {"encoding": "jpeg", "width": width, "height": height,
                                "primitive": "image", "wall": round(wall, 4), "seq": seq,
                                "device": self.hardware_id or (self.device or "")}
        if pose is not None:
            meta.update(pan_deg=round(pose.pan_deg, 2), tilt_deg=round(pose.tilt_deg, 2),
                        zoom=int(pose.zoom))
        return meta

    def image_output(self) -> tuple[str, bytes, dict[str, Any]] | None:
        with self._frame_lock:
            latest = self._latest
        if latest is None or latest[2] == self._last_image_seq:
            return None
        frame, wall, seq = latest
        jpeg, width, height = _encode_jpeg(frame.pixels, self.config.image_max_width,
                                           self.config.jpeg_quality)
        self._last_image_seq = seq
        self._images_published += 1
        return ("image", jpeg, self._frame_meta(frame, wall, seq, width, height))

    def _serve_full_snapshots(self) -> list[tuple[str, Any, dict[str, Any]]]:
        if not self._full_waits:
            return []
        with self._frame_lock:
            latest = self._latest
        outputs: list[tuple[str, Any, dict[str, Any]]] = []
        keep = []
        now = self.monotonic()
        for command, after, deadline in self._full_waits:
            if latest is not None and latest[1] > after:
                frame, wall, seq = latest
                jpeg, width, height = _encode_jpeg(frame.pixels, None, FULL_JPEG_QUALITY)
                meta = self._frame_meta(frame, wall, seq, width, height)
                meta.update(request_seq=command.seq, sender=command.sender, full=True)
                outputs.append(("snapshot", jpeg, meta))
            elif now > deadline:
                outputs.append(self._reply(command, False, "no new frame within "
                                           f"{FULL_SNAPSHOT_TIMEOUT_S:g} s"))
            else:
                keep.append((command, after, deadline))
        self._full_waits = keep
        return outputs

    def state_json(self) -> str:
        limits = self.limits
        return state_message(
            wall=round(self.clock(), 3),
            **(_pose_dict(self.pose) or {"pan_deg": None, "tilt_deg": None, "zoom": None}),
            pan_range_deg=None if limits is None else [limits.pan_min_deg, limits.pan_max_deg],
            tilt_range_deg=None if limits is None else [limits.tilt_min_deg, limits.tilt_max_deg],
            zoom_range=None if limits is None else [limits.zoom_min, limits.zoom_max],
            moves_seq=self.moves_seq, last_move=self.last_move,
            mount=None if self.control is None else self.control.mount.as_json(),
            device=self.device, usb_port=self.usb_port, hardware_id=self.hardware_id,
            convention="positive pan aims right, positive tilt aims up, zoom 0 = widest")

    def health_json(self) -> str:
        with self._frame_lock:
            latest = self._latest
            frames = self._frames
        now_wall = self.clock()
        frame_age = None if latest is None else round(now_wall - latest[1], 3)
        streaming = self.capture is not None
        if self.control is None and not streaming:
            level, code = "error", "NoCamera"
            message = f"no OBSBOT: {self.control_error or 'not found'}"
        elif streaming and frame_age is not None and frame_age <= FRAME_STALE_S:
            level, code = "ok", ""
            message = f"streaming {self.fps():g} fps; image <= {self.config.image_max_width} px"
        elif streaming:
            level, code = "warn", "StreamStalled"
            message = f"stream open but the last frame is {frame_age} s old"
        elif self.stream_held_by:
            level, code = "warn", "StreamHeld"
            message = (f"no picture: the stream is held by {self.stream_held_by}; pan, tilt and "
                       "zoom still work")
        else:
            level, code = "warn", "StreamOpening"
            message = f"no picture yet: {self.stream_error or 'opening the stream'}"
        tap = self.tap
        return health_message(
            wall=round(now_wall, 3), level=level, code=code, message=message,
            streaming=streaming, stream_held_by=self.stream_held_by or None,
            capture={"width": self.config.width, "height": self.config.height,
                     "rate_hz": self.config.rate_hz},
            fps=self.fps(), frames=frames, frame_age_s=frame_age,
            image={"published": self._images_published, "max_width": self.config.image_max_width,
                   "rate_hz": self.config.image_rate_hz},
            tap=None if tap is None else {"path": str(tap.path), "listening": tap.listening(),
                                          "written": tap.written},
            control_error=self.control_error or None, started_wall=round(self.started_wall, 3),
            pid=os.getpid(), device=self.device, hardware_id=self.hardware_id,
            twin=self.config.twin)


# ---- dora --------------------------------------------------------------------------------------
def _send(node: Any, output: tuple[str, Any, dict[str, Any]]) -> None:
    import numpy
    import pyarrow as pa

    output_id, payload, metadata = output
    if isinstance(payload, bytes):
        node.send_output(output_id, pa.array(numpy.frombuffer(payload, dtype=numpy.uint8)), metadata)
    else:
        node.send_output(output_id, pa.array([payload]), metadata or None)


def run(node: Any, service: CameraService) -> None:
    """The dora loop: every dora call on this thread. It only encodes and publishes; the capture thread
    reads frames and the control thread does every V4L2 control transfer, and neither touches dora."""

    while not service.stop.is_set():
        event = node.next(timeout=0.2)
        if event is None:
            continue
        kind = event.get("type")
        if kind == "INPUT":
            if event["id"] == "tick":
                for output in service.tick():
                    _send(node, output)
            elif event["id"] == "command":
                try:
                    command = CameraCommand.from_json(str(event["value"][0].as_py()))
                except Exception as exc:  # noqa: BLE001 - the gateway validates; never die on input
                    service.log(f"obsbot_node: bad command dropped: {exc}")
                    continue
                for output in service.handle(command):
                    _send(node, output)
        elif kind == "STOP":
            service.log("obsbot_node: dora STOP")
            break
        elif kind == "ERROR" and "timed out" in str(event.get("error", "")):
            continue  # dora 0.5.0 reports next(timeout=...) expiring as an ERROR event
        elif kind == "ERROR":
            service.log(f"obsbot_node: dora ERROR (continuing): {event.get('error')}")


def parse_cpus(text: str) -> set[int]:
    """``"0-21,23"`` -> {0, ..., 21, 23}."""

    cpus: set[int] = set()
    for part in text.split(","):
        part = part.strip()
        if not part:
            continue
        low, _, high = part.partition("-")
        cpus.update(range(int(low), int(high or low) + 1))
    return cpus


def main() -> int:
    from dora import Node

    # WHY OBSBOT_CPUS (2026-11-15): dora spawns nodes with the daemon's affinity, core 22, where the shared
    # daemon's own event loop stalled 1.4-4.0 s per MetricsInterval under load (daemon-ubuntu.log), and
    # every routed message waited behind it: the LAN check read this camera's status stale, and the belt's
    # too. The frame decode (the node's real cost) goes to the other cores at nice 19 instead, the lowest
    # priority there is; obsbot-tap, which this node replaces, ran on every core at nice 0.
    cpus = os.environ.get("OBSBOT_CPUS", "").strip()
    if cpus and hasattr(os, "sched_setaffinity"):
        allowed = parse_cpus(cpus) & set(range(os.cpu_count() or 1))
        if allowed:
            os.sched_setaffinity(0, allowed)
    service = CameraService(NodeConfig.from_env(), log=lambda text: print(text, flush=True))
    service.log(f"obsbot_node {PROTOCOL} pid {os.getpid()} starting: {service.config}")
    service.start()
    node = Node()
    try:
        run(node, service)
    finally:
        service.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
