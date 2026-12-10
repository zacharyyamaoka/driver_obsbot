"""The OBSBOT's network wire format, defined once (obsbot-net/1). Standard library only.

Everything that speaks to the camera's dora node imports this file: the node, the gateway, the
LAN listener and the ``obsbot-net`` CLI on any machine. A dora event carries one JSON string
(pyarrow string array of length 1) for ``command`` / ``reply`` / ``state`` / ``health``, and the
JPEG bytes (pyarrow uint8 array) for ``image`` / ``snapshot``, with the frame's facts in the
event's metadata.

Zach (2026-11-14 ~23:25): "the node is kinda like always there... and it just streams to a topic,
etc. and now any agent on the same network can basically like access it... We have the base
driver... and now we are basically make a dora rs wrapper around that base driver".

Dora outputs of ``obsbot_node``:

=============  =====================================================================  =========
output         what                                                                   rate
=============  =====================================================================  =========
``image``      JPEG, <= ``IMAGE_MAX_WIDTH`` px wide. Metadata: dora-hub's image keys  <= 10 Hz
               (``encoding`` "jpeg", ``width``, ``height``, ``primitive`` "image",
               as opencv-video-capture sends them, so hub nodes such as dora-rerun
               and opencv-plot read it as is) plus ``wall``, ``seq``, ``pan_deg``,
               ``tilt_deg``, ``zoom``.
``state``      :class:`CameraState` JSON: where the camera looks, its limits, the     2 Hz and
               move counter and the last move (who, from, to)                         per move
``health``     :class:`CameraHealth` JSON: streaming, fps, frame age, the Data        1 Hz
               Recorder tap, level / code / message
``reply``      :class:`CameraReply` JSON, one per command                             per cmd
``snapshot``   JPEG at the capture resolution (``full``) for one request; the same    per req
               metadata plus ``request_seq`` and ``sender``
=============  =====================================================================  =========

Input ``command``: :class:`CameraCommand` JSON.

Config over the network (driver_obsbot, 2026-12-10): ops ``conf_list``, ``conf_get`` and
``conf_set`` reach every V4L2 control by name (``control``) in raw V4L2 units (``value``); the reply
carries the value the camera reports afterwards (``control``, ``value``) or, for ``conf_list``, the
whole table (``controls``). The camera decides acceptance (clamp, step, menu holes, inactive), and a
refusal is ``accepted: false`` with the device's reason. WHY still ``obsbot-net/1``: the change is
additive. A reader of an older version ignores the new reply keys (:func:`parse_known`); an older
gateway refuses a ``conf_*`` command as a bad command (a ``seq -1`` reply), so nothing hangs.

WHY last-writer-wins, not a lease (dispatcher-approved 2026-11-14). The belt has a lease because
two owners moving it unknowingly carried pick items out of the arm's reach, and its node is the
belt's only way in. Neither holds here:

1. **The node cannot be the camera's only way in.** Pan, tilt and zoom are V4L2 controls, which
   the kernel shares between every process that opens the device (docs/Log.md, Finding 3; it is
   why obsbot-agent and the viewer steer while another app streams). obsbot-agent, obsbot-viewer
   and the rig scripts (bam_rack_twin claw_poses, ArUco checks) aim it directly. A lease in the
   node would bind network clients only, a guarantee the camera cannot keep.
2. **A wrong aim costs a picture, not a part.** Nothing physical rides on the gimbal.

So: anyone may command; every move is logged (``moves.jsonl``: who, when, from, to, why) and
counted in ``state.moves_seq``; a move made around the node (a direct V4L2 write) is detected from
the pose and logged as ``external``, with the processes holding the device. A job that needs a
still camera (an ArUco pose check, a recording) reads ``moves_seq`` before and after and refuses
its result if it changed. That is a check the camera CAN keep.
"""

from __future__ import annotations

import json
import os
import socket
import time
from dataclasses import asdict, dataclass, field, fields
from pathlib import Path
from typing import Any

PROTOCOL = "obsbot-net/1"
PROTOCOL_VERSION = 1

# ---- rates and limits ---------------------------------------------------------------------------
IMAGE_RATE_HZ = 10.0
IMAGE_MAX_WIDTH = 960  # the stream's default; a snapshot with full=True is the capture resolution
JPEG_QUALITY = 85
STATE_RATE_HZ = 2.0
HEALTH_RATE_HZ = 1.0
#: ``status`` older than this (on the reader's clock, from the gateway's receive time) is stale.
STATUS_MAX_AGE_S = 2.0
#: obsbot-agent's measured settle: the gimbal finishes and auto-exposure re-settles (agent.py).
SETTLE_S = 1.8
#: A pose change of more than this, not caused by a node command, is an external move.
#: WHY 0.6: half the 1 deg pan step and well under the 2 deg tilt step, so quantisation never counts.
EXTERNAL_MOVE_DEG = 0.6
#: After a node move the gimbal is still travelling; pose changes in this window are its own.
OWN_MOVE_WINDOW_S = 4.0

# ---- commands -----------------------------------------------------------------------------------
#: goto: absolute aim (any subset of pan_deg / tilt_deg / zoom); move_by: relative (deltas);
#: center: pan 0, tilt 0, widest zoom; snapshot: one frame for this sender (``full`` = capture
#: resolution, ``after_wall`` = only a frame captured after that host wall time); ping: a reply.
#: conf_list / conf_get / conf_set: the V4L2 controls by name (module docstring).
OPS = ("goto", "move_by", "center", "snapshot", "ping", "conf_list", "conf_get", "conf_set")
MOVE_OPS = ("goto", "move_by", "center")
CONF_OPS = ("conf_list", "conf_get", "conf_set")


@dataclass(frozen=True)
class CameraCommand:
    op: str
    sender: str  # who sends it: "zach", "hyper-agent", "sim2real-rackq"; logged with every move
    seq: int = 0
    sent_wall: float = field(default_factory=time.time)
    pan_deg: float | None = None
    tilt_deg: float | None = None
    zoom: int | None = None
    full: bool | None = None
    after_wall: float | None = None
    reason: str | None = None  # why the move (logged)
    control: str | None = None  # conf_get / conf_set: the V4L2 control's name (driver_obsbot.v4l2.CONTROL_IDS)
    value: int | None = None  # conf_set: the raw V4L2 value asked for
    version: int = PROTOCOL_VERSION

    def __post_init__(self) -> None:
        if self.op not in OPS:
            raise ValueError(f"unknown op {self.op!r}; one of {OPS}")
        if not isinstance(self.sender, str) or not self.sender.strip():
            raise ValueError("sender must name who sends the command")
        for name in ("pan_deg", "tilt_deg", "after_wall"):
            value = getattr(self, name)
            if value is not None and not isinstance(value, (int, float)):
                raise ValueError(f"{name} must be a number, got {value!r}")
        if self.zoom is not None and not isinstance(self.zoom, int):
            raise ValueError(f"zoom must be an integer, got {self.zoom!r}")
        if self.op == "goto" and self.pan_deg is None and self.tilt_deg is None and self.zoom is None:
            raise ValueError("goto needs at least one of pan_deg, tilt_deg, zoom")
        if self.op in ("conf_get", "conf_set") and (not isinstance(self.control, str)
                                                    or not self.control.strip()):
            raise ValueError(f"{self.op} needs control (a control name)")
        if self.op == "conf_set" and (isinstance(self.value, bool) or not isinstance(self.value, int)):
            raise ValueError(f"conf_set needs an integer value, got {self.value!r}")

    def to_json(self) -> str:
        return json.dumps({k: v for k, v in asdict(self).items() if v is not None})

    @staticmethod
    def from_json(text: str) -> CameraCommand:
        data = json.loads(text)
        if not isinstance(data, dict):
            raise ValueError("a command is one JSON object")
        known = {f.name for f in fields(CameraCommand)}
        unknown = sorted(set(data) - known)
        if unknown:
            raise ValueError(f"unknown command keys {unknown}")
        return CameraCommand(**data)


@dataclass(frozen=True)
class CameraReply:
    """obsbot_node -> the sender (dora output ``reply``): accepted or refused, and why."""

    seq: int
    sender: str
    op: str
    accepted: bool
    reason: str = ""
    pan_deg: float | None = None  # the pose the camera reports right after the command
    tilt_deg: float | None = None
    zoom: int | None = None
    settle_until_wall: float | None = None  # a move: pictures after this show the new view
    moves_seq: int | None = None
    wall: float = field(default_factory=time.time)
    version: int = PROTOCOL_VERSION
    control: str | None = None  # conf_get / conf_set: which control
    value: int | None = None  # conf_get / conf_set: the value the camera reports now
    controls: dict[str, Any] | None = None  # conf_list: name -> {value, minimum, maximum, step, ...}

    def to_json(self) -> str:
        return json.dumps(asdict(self))


def parse_known(cls: type, message: dict[str, Any]) -> Any:
    """Tolerant parse for a reader: unknown keys ignored (a newer node), missing ones defaulted."""

    names = {f.name for f in fields(cls)}
    return cls(**{key: value for key, value in message.items() if key in names})


# ---- what the node publishes ---------------------------------------------------------------------
#: ``health.level``: ok = streaming fresh frames; warn = PTZ works but no picture (another app
#: holds the stream, or the stream is reopening); error = no camera.
LEVELS = ("ok", "warn", "error")


def state_message(**values: Any) -> str:
    """``state`` JSON. Keys (all written by obsbot_node): ``wall``, ``pan_deg``, ``tilt_deg``,
    ``zoom``, ``pan_range_deg``, ``tilt_range_deg``, ``zoom_range``, ``moves_seq``, ``last_move``
    ({wall, by, op, from, to, external, holders, reason}), ``mount``, ``device``, ``usb_port``,
    ``hardware_id``, ``protocol``."""

    return json.dumps({"protocol": PROTOCOL, **values})


def health_message(**values: Any) -> str:
    """``health`` JSON. Keys: ``wall``, ``level``, ``code``, ``message``, ``streaming``,
    ``stream_held_by``, ``capture`` ({width, height, rate_hz}), ``fps``, ``frames``,
    ``frame_age_s``, ``image`` ({published, max_width, rate_hz}), ``tap`` ({path, listening,
    written}), ``started_wall``, ``pid``, ``protocol``."""

    return json.dumps({"protocol": PROTOCOL, **values})


# ---- where the gateway listens --------------------------------------------------------------------
#: WHY loopback only: the socket has no authentication. The network hop is dora's (zenoh between
#: daemons); each machine's CLIs reach their own machine's gateway. Nothing listens on the LAN
#: here, and nothing is exposed beyond it.
DEFAULT_TCP_PORT = 47911


def default_socket_path(env: dict[str, str] | None = None) -> Path:
    env = os.environ if env is None else env
    if env.get("OBSBOT_NET_SOCKET"):
        return Path(env["OBSBOT_NET_SOCKET"])
    return Path.home() / ".local" / "share" / "obsbot-net" / "run" / "obsbot.sock"


def gateway_address(env: dict[str, str] | None = None) -> tuple[str, Any]:
    """``("unix", path)`` or ``("tcp", (host, port))``. TCP when ``OBSBOT_NET_TCP`` is set
    (``host:port`` or a bare port) or where AF_UNIX is missing (Windows Python)."""

    env = os.environ if env is None else env
    spec = env.get("OBSBOT_NET_TCP", "")
    if spec or not hasattr(socket, "AF_UNIX"):
        host, _, port = (spec or str(DEFAULT_TCP_PORT)).rpartition(":")
        return "tcp", (host or "127.0.0.1", int(port))
    return "unix", default_socket_path(env)


#: The LAN listener's default allowlist (bam-gpu 192.168.1.65, the camera box 192.168.1.66).
DEFAULT_LAN_ALLOW = "192.168.1.0/24"


def lan_listen(env: dict[str, str] | None = None) -> tuple[tuple[str, int], tuple[Any, ...]] | None:
    """``((host, port), networks)`` for the optional LAN listener, or None when ``OBSBOT_NET_LAN``
    is unset. Refuses a wildcard or public bind address: the listener is for this LAN only."""

    import ipaddress

    env = os.environ if env is None else env
    spec = env.get("OBSBOT_NET_LAN", "").strip()
    if not spec:
        return None
    host, _, port = spec.rpartition(":")
    address = ipaddress.ip_address(host)
    if address.is_unspecified or not (address.is_private or address.is_loopback):
        raise ValueError(f"OBSBOT_NET_LAN must bind one private LAN address, not {host!r}")
    allow = env.get("OBSBOT_NET_LAN_ALLOW", DEFAULT_LAN_ALLOW)
    networks = tuple(ipaddress.ip_network(item.strip()) for item in allow.split(",") if item.strip())
    for network in networks:
        if not network.is_private:
            raise ValueError(f"OBSBOT_NET_LAN_ALLOW must list private networks only, not {network}")
    return (host, int(port)), networks


def is_loopback(host: str) -> bool:
    return host in ("127.0.0.1", "localhost", "::1") or host.startswith("127.")


def default_sender() -> str:
    user = os.environ.get("USER") or os.environ.get("USERNAME") or "someone"
    return os.environ.get("OBSBOT_SENDER") or f"{user}@{socket.gethostname()}"
