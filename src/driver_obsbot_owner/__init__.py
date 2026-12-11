"""The owner of one plugged OBSBOT: a like_keras deployment holding its one camera row, so RobotDx reads it through
like_keras (io-diagnostics PEP 0014: the owner deployment IS the layout).

    python -m driver_obsbot_owner usb:3564:fef4@1-3     # what the per-device unit runs: "ready usb:3564:fef4@1-3"
    python -m driver_obsbot_owner twin                  # the firmware twin's camera, the same process

WHY a package of its own beside driver_obsbot (in the same wheel; driver_moteus docs/peps/0005, this repo's
docs/peps/0004): the owner is a like_keras application ABOVE the driver, and no driver_obsbot module imports like_keras
or robot_components (Zach, 2026-12-10: like_keras sits above the driver). It needs like_keras and robot_components
installed (the dev group); driver_obsbot itself still imports neither.

    from driver_obsbot_owner import camera_deployment
    deployment = camera_deployment("twin")             # layout() looks, then one System:
    deployment.describe()["components"]               #   obsbot_usb_3564_fef4_twin.self -> IdleCameraComponent
    deployment.start()

The tree is ``layout()``'s: one component, ``self`` (the device's own row; "stands for my enclosing system", as
driver_moteus_owner's adapter row), exposing ``self__current_state``, ``self__current_config`` and ``self__diagnostics``.

READ-ONLY AND IDLE (robot_drivers PEP 0006: "a plug-in owner reads only; never commands on launch"): the part is
``ObsbotPart(read_only=True)``. It opens the V4L2 control plane only, so the gimbal never moves, no image control is
written and no stream starts (a dora node or viewer holding the stream keeps it). Each step reads the pose the gimbal
holds (control reads); ``current_state`` publishes nothing, since an idle camera has no frame
(``component.IdleCameraComponent`` says why); ``current_config`` is the CameraSettings the controls hold;
``diagnostics`` judges the idle camera (``idle_diagnostics``: a heartbeat on the control reads at the owner's own rate,
and no frame-rate, stamp or blank-frame task, since no frames are expected). So RobotDx sees CONNECTED as an ok,
operational diagnostics record and the camera's settings, and an unplugged or wedged camera as a failing heartbeat.
"""

from __future__ import annotations

import os
import re
import socket
import sys
import threading
from collections.abc import Callable
from typing import Any

from driver_obsbot.layout import Layout, Seams, camera_part, layout

PORTS = ("current_state", "current_config", "diagnostics")


class Refused(RuntimeError):
    """The owner will not run for this device (not plugged, no capture node); nothing was opened."""


def idle_diagnostics(hz: float) -> Any:
    """CameraDiagnostics for an idle camera read at ``hz``: the heartbeat warns after 3 periods (GAP_FACTOR, as every
    stock spec) and fails after 5 s (STALE_ERROR_S); the frame tasks are off, since an idle camera takes no frames."""

    from robot_diagnostics import CameraDiagnostics, Limits
    from robot_diagnostics.live.specs import GAP_FACTOR, STALE_ERROR_S
    from robot_diagnostics.live.tasks import Heartbeat

    at_most = Limits.at_most

    heartbeat = Heartbeat(limits=at_most(max(STALE_ERROR_S, 2 * GAP_FACTOR / hz), warn=GAP_FACTOR / hz),
                          limits_from="proposed")
    return CameraDiagnostics(heartbeat=heartbeat, stamp=None, frame_rate=None, blank=None)


def _system_name(key: str) -> str:
    return re.sub(r"\W", "_", f"obsbot_{key}")


def camera_system(device: Any, *, name: str | None = None, hz: float = 2.0, timeout_s: float = 2.0,
                  seams: Seams | None = None, layout_result: Layout | None = None) -> Any:
    """One like_keras System for the camera at ``device`` (see the module docstring). Raises Refused when layout()
    did not find it."""

    import like_keras as lk
    from .component import IdleCameraComponent

    result = layout_result if layout_result is not None else layout(device, timeout_s=timeout_s, seams=seams)
    if not result.children:
        raise Refused(result.note or f"{device}: no camera")
    row = result.children[0]
    part = camera_part(*row.args_list, **row.args)
    component = IdleCameraComponent(driver=part, dx=idle_diagnostics(hz))
    system = lk.System(name or _system_name(result.key))
    system.add(component, "self")
    system.expose(**{f"self__{port}": getattr(component.o, port) for port in PORTS})
    system.__dict__["layout"] = result
    system.__dict__["part"] = part
    return system


def camera_deployment(device: Any, *, hz: float = 2.0, **options: Any) -> Any:
    """The launcher's builder (robot_drivers PEP 0006: ``(device) -> lk.Deployment``, not started): ``camera_system``
    placed on one thread at ``hz``. Its ``stop()`` also closes the control plane."""

    import like_keras as lk

    system = camera_system(device, hz=hz, **options)
    deployment = lk.Deployment(system)
    deployment.place(system, hz=hz)
    part, stop = system.__dict__["part"], deployment.stop

    def stop_and_close() -> None:
        try:
            stop()
        finally:
            part.close()

    deployment.__dict__["stop"] = stop_and_close
    return deployment


# ------------------------------------------------------------------------------------------------- the owner process


def _answers(path: str) -> bool:
    probe = socket.socket(socket.AF_UNIX)
    probe.settimeout(0.5)
    try:
        probe.connect(path)
        return True
    except OSError:
        return False
    finally:
        probe.close()


def link_path(key: str, runtime_dir: str | None = None) -> str:
    directory = os.path.join(runtime_dir or os.environ.get("XDG_RUNTIME_DIR") or "/tmp", "like_keras")
    return os.path.join(directory, f"{key}.sock")


def serve(device: Any, *, runtime_dir: str | None = None, stop: threading.Event | None = None,
          ready: Callable[[str], None] = print, **options: Any) -> int:
    """Own one camera until ``stop`` is set (the CLI sets it on SIGINT / SIGTERM / SIGHUP): build and start
    ``camera_deployment(device)``, link ``<runtime>/like_keras/<device key>.sock`` to its attach socket (a System's name
    cannot hold the key's ``:`` and ``@``), say ``ready <key>``, and on stop remove the link and stop cleanly.

    Returns 2, having opened nothing, when another live owner already answers at the key's socket. Raises Refused when
    the camera is not there."""

    result = options.pop("layout_result", None) or layout(device, timeout_s=options.pop("timeout_s", 2.0),
                                                          seams=options.pop("seams", None))
    if not result.children:
        raise Refused(result.note)
    link = link_path(result.key, runtime_dir)
    if _answers(link):
        print(f"refused: {link} already answers (one owner per device)", file=sys.stderr)
        return 2
    from like_keras.attach import socket_path

    deployment = camera_deployment(device, layout_result=result, **options)
    target = socket_path(deployment.describe()["attach"]["socket"])
    stop = stop if stop is not None else threading.Event()
    deployment.start()
    try:
        os.makedirs(os.path.dirname(link), exist_ok=True)
        if os.path.lexists(link):
            os.unlink(link)  # a dead owner's link (it did not answer above)
        os.symlink(target, link)
        ready(f"ready {result.key}")
        sys.stdout.flush()
        stop.wait()
    finally:
        try:
            if os.path.islink(link) and os.readlink(link) == target:
                os.unlink(link)
        finally:
            deployment.stop()
    return 0


def main(argv: list[str] | None = None) -> int:
    import argparse
    import signal

    parser = argparse.ArgumentParser(prog="python -m driver_obsbot_owner",
                                     description="Own one OBSBOT, read-only and idle: its camera row as one like_keras "
                                                 "deployment, attachable at $XDG_RUNTIME_DIR/like_keras/<device key>.sock.")
    parser.add_argument("device", help="usb:3564:fef4@1-3 (robot_drivers PEP 0006 name), a USB port (1-3), /dev/videoN, "
                                       "a USB serial, or 'twin' (the firmware twin)")
    parser.add_argument("--hz", type=float, default=2.0, help="the control-read rate (default 2)")
    options = parser.parse_args(argv)
    stop = threading.Event()
    # WHY our own handlers, installed before start(): like_keras installs its ending only over SIG_DFL, so the owner
    # removes its link and stops its deployment itself, then exits 0 (a clean stop for systemd)
    for number in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(number, lambda *_: stop.set())
    try:
        return serve(options.device, stop=stop, hz=options.hz)
    except Refused as refused:
        print(f"refused: {refused}", file=sys.stderr)
        return 2


__all__ = ["PORTS", "Refused", "camera_deployment", "camera_system", "idle_diagnostics", "link_path", "main", "serve"]
