"""obsbot-net: see through and steer the OBSBOT from any machine, through its dora gateway.

Standard library only, no dora in this process (gateway.py says why), so it runs wherever Python
does: on bam-gpu against the unix socket, on the Windows box against its own gateway
(``OBSBOT_NET_TCP=127.0.0.1:47911``) or against bam-gpu's LAN listener
(``--tcp 192.168.1.65:47911``).

    obsbot-net status [--json] [--max-age 2]
    obsbot-net snapshot [--out PATH] [--full]
    obsbot-net goto [--pan DEG] [--tilt DEG] [--zoom N] [--out PATH] [--no-image]
    obsbot-net look left|right|up|down [--degrees 20]
    obsbot-net zoom in|out|N
    obsbot-net center
    obsbot-net watch
    obsbot-net conf list | get NAME | set NAME VALUE

Conventions (obsbot-agent's): positive pan aims RIGHT, positive tilt aims UP, zoom 0 (widest) to
100. Every command but ``status`` (without --json) and ``watch`` prints ONE JSON object with
``"ok"``; a move waits for the gimbal to settle and returns a picture taken after it.

Exit codes: 0 ok, 2 refused, 3 no gateway or no reply, 5 status older than --max-age, 130 Ctrl+C.
A watchdog hard-exits any run that outlives its deadline (``--timeout`` x 2 + 10 s), so an agent's
shell never hangs on it.

No lease: anyone may move the camera; every move is logged with ``--sender`` (protocol.py says why).
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import tempfile
import threading
import time
from pathlib import Path
from typing import Any

from .client import CameraClient, CameraLinkError, write_jpeg
from .protocol import SETTLE_S, STATUS_MAX_AGE_S, default_sender

EXIT_OK, EXIT_REFUSED, EXIT_NO_LINK, EXIT_STALE, EXIT_INTERRUPTED = 0, 2, 3, 5, 130
DIRECTIONS = {"right": ("pan_deg", +1.0), "left": ("pan_deg", -1.0),
              "up": ("tilt_deg", +1.0), "down": ("tilt_deg", -1.0)}
ZOOM_STEP = 20


def _snapshot_dir() -> Path:
    return Path(os.environ.get("OBSBOT_NET_SNAPSHOT_DIR") or Path(tempfile.gettempdir()) / "obsbot-net")


def _default_out(prefix: str) -> Path:
    return _snapshot_dir() / f"{prefix}-{int(time.time() * 1000)}.jpg"


def _print(result: dict[str, Any]) -> None:
    print(json.dumps(result, indent=2))
    sys.stdout.flush()


def _address(arguments) -> tuple[str, Any] | None:
    if arguments.tcp:
        host, _, port = arguments.tcp.rpartition(":")
        return "tcp", (host or "127.0.0.1", int(port))
    if arguments.socket:
        return "unix", Path(arguments.socket)
    return None


def _pose(state: dict[str, Any] | None) -> dict[str, Any]:
    if not state:
        return {}
    return {key: state.get(key) for key in ("pan_deg", "tilt_deg", "zoom", "moves_seq")}


def status_object(client: CameraClient) -> dict[str, Any]:
    """The latest state and health exactly as the node sent them, plus their ages on this
    machine's clock (from the gateway's receive time: immune to clock skew between machines).

    ``age_s`` is the time since the gateway last heard the node at all (the fresher of the two).
    WHY not the older one: health is 1 Hz, so on a loaded core (core 22, nice 19) its age alone
    crossed 2 s while state kept arriving at 2 Hz and the node was fine (RobotDx, 2026-11-15)."""

    now = time.time()
    state_age = None if client.state_rx_wall is None else round(now - client.state_rx_wall, 3)
    health_age = None if client.health_rx_wall is None else round(now - client.health_rx_wall, 3)
    ages = [age for age in (state_age, health_age) if age is not None]
    return {
        "ok": True,
        "age_s": min(ages) if ages else None,
        "state_age_s": state_age,
        "health_age_s": health_age,
        "level": (client.health or {}).get("level"),
        "message": (client.health or {}).get("message"),
        **_pose(client.state),
        "state": client.state,
        "health": client.health,
    }


def command_status(client: CameraClient, arguments) -> int:
    if not client.wait_status(arguments.timeout):
        print("obsbot-net: the gateway has no state/health from the node yet", file=sys.stderr)
        if arguments.json:
            _print({"ok": False, "error": "no status from obsbot_node yet", "age_s": None})
        return EXIT_NO_LINK
    result = status_object(client)
    stale = result["age_s"] is None or result["age_s"] > arguments.max_age
    if stale:
        result["ok"] = False
        result["error"] = f"status is {result['age_s']} s old (max {arguments.max_age} s)"
    if arguments.json:
        _print(result)
    else:
        health = client.health or {}
        print(f"level {health.get('level')}  pan {result.get('pan_deg')}  tilt "
              f"{result.get('tilt_deg')}  zoom {result.get('zoom')}  fps {health.get('fps')}  "
              f"moves {result.get('moves_seq')}  (age {result['age_s']} s)  {health.get('message')}")
    if stale:
        print(f"obsbot-net: {result['error']}", file=sys.stderr)
        return EXIT_STALE
    return EXIT_OK


def _picture(client: CameraClient, arguments, prefix: str, *, after_wall: float | None,
             full: bool = False) -> dict[str, Any]:
    meta, jpeg = client.snapshot(full=full, after_wall=after_wall, timeout=arguments.timeout + 6)
    out = Path(arguments.out) if getattr(arguments, "out", None) else _default_out(prefix)
    return {
        "image": write_jpeg(out, jpeg),
        "width": meta.get("width"),
        "height": meta.get("height"),
        "captured_wall": meta.get("wall"),
        "image_age_s": None if meta.get("wall") is None else round(time.time() - float(meta["wall"]), 3),
        "frame_pan_deg": meta.get("pan_deg"),
        "frame_tilt_deg": meta.get("tilt_deg"),
        "frame_zoom": meta.get("zoom"),
        "source": meta.get("source") or ("node, capture resolution" if meta.get("full") else "node"),
    }


def command_snapshot(client: CameraClient, arguments) -> int:
    client.wait_status(min(arguments.timeout, 2.0))
    try:
        picture = _picture(client, arguments, "snapshot", after_wall=None, full=arguments.full)
    except (TimeoutError, RuntimeError) as exc:
        _print({"ok": False, "action": "snapshot", "error": str(exc)})
        return EXIT_REFUSED if isinstance(exc, RuntimeError) else EXIT_NO_LINK
    _print({"ok": True, "action": "snapshot", **picture, **_pose(client.state)})
    return EXIT_OK


def _move(client: CameraClient, arguments, op: str, prefix: str, **fields: Any) -> int:
    client.wait_status(min(arguments.timeout, 2.0))
    before = _pose(client.state)
    reply = client.request(op, timeout=arguments.timeout, reason=arguments.reason, **fields)
    if reply is None:
        _print({"ok": False, "action": op, "error": f"no reply within {arguments.timeout:g} s"})
        return EXIT_NO_LINK
    if not reply.accepted:
        _print({"ok": False, "action": op, "error": f"refused: {reply.reason}"})
        return EXIT_REFUSED
    result: dict[str, Any] = {
        "ok": True, "action": op, "moved_from": before,
        "pan_deg": reply.pan_deg, "tilt_deg": reply.tilt_deg, "zoom": reply.zoom,
        "moves_seq": reply.moves_seq,
    }
    settle_until = reply.settle_until_wall or (time.time() + arguments.settle)
    if not arguments.no_image:
        # WHY after settle: a picture taken while the gimbal still travels shows the old view,
        # and an agent would conclude the camera never moved (obsbot-agent's SETTLE_SECONDS).
        wait = settle_until - time.time()
        if wait > 0:
            deadline = time.monotonic() + wait
            while time.monotonic() < deadline:
                client.pump(min(0.1, deadline - time.monotonic()))
        try:
            result.update(_picture(client, arguments, prefix, after_wall=settle_until))
        except (TimeoutError, RuntimeError) as exc:
            result["image"] = None
            result["image_error"] = str(exc)
    # WHY only a NEWER state: the reply carries the pose after the move; a state read before it is the old
    # pose (2026-11-15: 'goto 0/0/0 --no-image' printed pan 10 from the state cached before the move).
    state = client.state or {}
    if float(state.get("wall") or 0.0) > float(reply.wall or 0.0):
        result.update({key: state.get(key) for key in ("pan_deg", "tilt_deg", "zoom", "moves_seq")})
    _print(result)
    return EXIT_OK


def command_goto(client: CameraClient, arguments) -> int:
    if arguments.pan is None and arguments.tilt is None and arguments.zoom is None:
        _print({"ok": False, "action": "goto", "error": "goto needs --pan, --tilt or --zoom"})
        return EXIT_REFUSED
    return _move(client, arguments, "goto", "goto", pan_deg=arguments.pan,
                 tilt_deg=arguments.tilt, zoom=arguments.zoom)


def command_look(client: CameraClient, arguments) -> int:
    axis, sign = DIRECTIONS[arguments.direction]
    return _move(client, arguments, "move_by", f"look-{arguments.direction}",
                 **{axis: sign * arguments.degrees})


def command_zoom(client: CameraClient, arguments) -> int:
    if arguments.amount in ("in", "out"):
        step = ZOOM_STEP if arguments.amount == "in" else -ZOOM_STEP
        return _move(client, arguments, "move_by", "zoom", zoom=step)
    try:
        target = int(arguments.amount)
    except ValueError:
        _print({"ok": False, "action": "zoom", "error": "zoom takes in, out or a number 0-100"})
        return EXIT_REFUSED
    return _move(client, arguments, "goto", "zoom", zoom=target)


def command_center(client: CameraClient, arguments) -> int:
    return _move(client, arguments, "center", "center")


def command_conf(client: CameraClient, arguments) -> int:
    """The camera's V4L2 controls by name, raw units. The camera accepts, clamps or refuses a value;
    the result says what it holds afterwards (``value``) next to what was asked (``requested``)."""

    action = arguments.action
    if action in ("get", "set") and not arguments.name:
        _print({"ok": False, "action": f"conf_{action}", "error": f"conf {action} needs a control NAME"})
        return EXIT_REFUSED
    fields: dict[str, Any] = {}
    if action in ("get", "set"):
        fields["control"] = arguments.name
    if action == "set":
        try:
            fields["value"] = int(arguments.value)
        except (TypeError, ValueError):
            _print({"ok": False, "action": "conf_set", "error": "conf set needs NAME and an integer VALUE"})
            return EXIT_REFUSED
    reply = client.request(f"conf_{action}", timeout=arguments.timeout, reason=arguments.reason, **fields)
    if reply is None:
        _print({"ok": False, "action": f"conf_{action}", "error": f"no reply within {arguments.timeout:g} s"})
        return EXIT_NO_LINK
    result: dict[str, Any] = {"ok": reply.accepted, "action": f"conf_{action}"}
    if not reply.accepted:
        result.update(error=f"refused: {reply.reason}", control=reply.control)
        _print(result)
        return EXIT_REFUSED
    if action == "list":
        result["controls"] = reply.controls
    else:
        result.update(control=reply.control, value=reply.value)
        if action == "set":
            result["requested"] = fields["value"]
            result["moves_seq"] = reply.moves_seq
        if reply.reason:
            result["note"] = reply.reason
    _print(result)
    return EXIT_OK


def command_watch(client: CameraClient, arguments) -> int:
    """Print one line per state / health until Ctrl+C. Read-only: sends nothing."""

    def show(kind: str, message: dict[str, Any], rx_wall: float) -> None:
        if kind in ("state", "health"):
            print(json.dumps({kind: message[kind], "rx_wall": rx_wall}), flush=True)

    client.on_message = show
    while True:
        client.pump(0.5)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="obsbot-net",
        description="The OBSBOT PTZ camera through its dora gateway. pan+ aims right, tilt+ up, "
                    "zoom 0=wide 100=tight.")
    parser.add_argument("--sender", default=None,
                        help="who you are, logged with every move (default $OBSBOT_SENDER or user@host)")
    parser.add_argument("--socket", default=None, help="gateway unix socket (default "
                        "$OBSBOT_NET_SOCKET or ~/.local/share/obsbot-net/run/obsbot.sock)")
    parser.add_argument("--tcp", default=None, help="gateway host:port instead (default "
                        "$OBSBOT_NET_TCP; on Windows 127.0.0.1:47911)")
    parser.add_argument("--timeout", type=float, default=5.0, help="seconds to wait for a reply")
    sub = parser.add_subparsers(dest="command", required=True)

    status = sub.add_parser("status", help="pose, health and their age; cheap, sends nothing")
    status.add_argument("--json", action="store_true")
    status.add_argument("--max-age", type=float, default=STATUS_MAX_AGE_S)
    status.set_defaults(handler=command_status)

    snapshot = sub.add_parser("snapshot", help="the latest frame (<=960 px), or --full")
    snapshot.add_argument("--out", default=None)
    snapshot.add_argument("--full", action="store_true", help="a fresh frame at capture resolution")
    snapshot.set_defaults(handler=command_snapshot)

    def move_options(command: argparse.ArgumentParser) -> None:
        command.add_argument("--out", default=None)
        command.add_argument("--no-image", action="store_true", help="skip the settled picture")
        command.add_argument("--settle", type=float, default=SETTLE_S)
        command.add_argument("--reason", default=None, help="why (logged with the move)")

    goto = sub.add_parser("goto", help="absolute aim in degrees")
    goto.add_argument("--pan", type=float, default=None)
    goto.add_argument("--tilt", type=float, default=None)
    goto.add_argument("--zoom", type=int, default=None)
    move_options(goto)
    goto.set_defaults(handler=command_goto)

    look = sub.add_parser("look", help="turn by some degrees")
    look.add_argument("direction", choices=sorted(DIRECTIONS))
    look.add_argument("--degrees", type=float, default=20.0)
    move_options(look)
    look.set_defaults(handler=command_look)

    zoom = sub.add_parser("zoom", help="in, out, or an absolute 0-100")
    zoom.add_argument("amount")
    move_options(zoom)
    zoom.set_defaults(handler=command_zoom)

    center = sub.add_parser("center", help="pan 0, tilt 0, widest zoom")
    move_options(center)
    center.set_defaults(handler=command_center)

    conf = sub.add_parser("conf", help="the V4L2 controls by name (raw units): list, get NAME, set NAME VALUE")
    conf.add_argument("action", choices=("list", "get", "set"))
    conf.add_argument("name", nargs="?", default=None)
    conf.add_argument("value", nargs="?", default=None)
    conf.add_argument("--reason", default=None, help="why (logged when the write moves the gimbal)")
    conf.set_defaults(handler=command_conf)

    watch = sub.add_parser("watch", help="print state and health as they arrive")
    watch.set_defaults(handler=command_watch)
    return parser


def _watchdog(seconds: float) -> threading.Timer:
    def fire() -> None:
        print(f"obsbot-net: watchdog: still running after {seconds:g} s, exiting", file=sys.stderr)
        os._exit(EXIT_NO_LINK)

    timer = threading.Timer(seconds, fire)
    timer.daemon = True
    timer.start()
    return timer


def main(argv: list[str] | None = None) -> int:
    # WHY disarm on return: main() also runs in-process (the tests, any embedding caller); an armed watchdog outlived it
    # and os._exit(3)'d the whole pytest run once the suite was slower than its deadline (2026-12-10).
    arguments = build_parser().parse_args(argv)
    watchdog = None
    if arguments.command != "watch":
        watchdog = _watchdog(arguments.timeout * 2 + 10 + getattr(arguments, "settle", 0.0))
    stop_signals = [signal.SIGINT] + ([signal.SIGTERM] if hasattr(signal, "SIGTERM") else [])
    previous_handlers = {number: signal.getsignal(number) for number in stop_signals}
    for number in stop_signals:
        signal.signal(number, lambda *_: os._exit(EXIT_INTERRUPTED))
    try:
        return _run(arguments)
    finally:
        if watchdog is not None:
            watchdog.cancel()
        for number, handler in previous_handlers.items():
            signal.signal(number, handler)


def _run(arguments: argparse.Namespace) -> int:
    try:
        client = CameraClient(arguments.sender or default_sender(), _address(arguments))
    except CameraLinkError as exc:
        print(f"obsbot-net: {exc}", file=sys.stderr)
        if getattr(arguments, "json", False) or arguments.command != "status":
            _print({"ok": False, "error": str(exc)})
        return EXIT_NO_LINK
    try:
        return arguments.handler(client, arguments)
    except CameraLinkError as exc:
        print(f"obsbot-net: {exc}", file=sys.stderr)
        _print({"ok": False, "error": str(exc)})
        return EXIT_NO_LINK
    finally:
        client.close()


if __name__ == "__main__":
    raise SystemExit(main())
