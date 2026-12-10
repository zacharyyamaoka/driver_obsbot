#!/usr/bin/env python3
"""Measure whether video bandwidth starves the PTZ control channel.

Hypothesis under test
---------------------
The OBSBOT Tiny 4K is a **USB 2.0** device (480 Mbps, ``bcdUSB 2.10``).  UVC
video rides an isochronous endpoint, which reserves bandwidth up front and may
claim most of each USB frame.  PTZ commands ride *control* transfers on
endpoint 0, which get whatever is left.  If that is the mechanism, control
latency should climb and control failures should appear as the streaming mode
gets more expensive -- and should not depend on how *often* we send commands.

This script sweeps capture modes from cheap to expensive and, at each one,
times a batch of control round trips.  Run it with nothing else holding the
camera.

    cd ~/driver_obsbot
    python examples/measure_control_under_load.py
    python examples/measure_control_under_load.py --json
"""

from __future__ import annotations

import argparse
import json
import statistics
import sys
import time

from driver_obsbot import V4l2ControlPlane, resolve_device_path
from driver_obsbot.v4l2 import V4l2ControlError

#: (label, width, height, requested fps) from cheapest to most expensive.
CAPTURE_MODES = (
    ("no stream", None, None, None),
    ("640x360@30", 640, 360, 30),
    ("1280x720@30", 1280, 720, 30),
    ("1920x1080@30", 1920, 1080, 30),
    ("1920x1080@60", 1920, 1080, 60),
    ("3840x2160@30", 3840, 2160, 30),
)

CONTROL_SAMPLES = 25


def time_control_round_trips(plane: V4l2ControlPlane, samples: int) -> dict:
    """Time ``samples`` pan write+read round trips, counting failures.

    Alternates between two adjacent gimbal positions one step apart so the
    motor is genuinely commanded each time, then restores the original pose.
    """

    descriptor = plane.describe("pan_absolute")
    origin = plane.get("pan_absolute")
    step = descriptor.step
    # Stay inside the range even if the camera starts near a stop.
    low = max(origin - step, descriptor.minimum)
    high = min(origin + step, descriptor.maximum)

    latencies_ms: list[float] = []
    failures: list[str] = []

    try:
        for index in range(samples):
            target = high if index % 2 == 0 else low
            started = time.perf_counter()
            try:
                plane.set("pan_absolute", target)
            except V4l2ControlError as exc:
                failures.append(f"{type(exc).__name__}: {exc.strerror or exc}")
                continue
            latencies_ms.append((time.perf_counter() - started) * 1000.0)
    finally:
        try:
            plane.set("pan_absolute", origin)
        except V4l2ControlError:
            pass

    return {
        "attempted": samples,
        "succeeded": len(latencies_ms),
        "failed": len(failures),
        "failure_reasons": sorted(set(failures))[:3],
        "latency_ms_median": round(statistics.median(latencies_ms), 1) if latencies_ms else None,
        "latency_ms_p95": (
            round(sorted(latencies_ms)[int(len(latencies_ms) * 0.95) - 1], 1)
            if len(latencies_ms) >= 20
            else None
        ),
        "latency_ms_max": round(max(latencies_ms), 1) if latencies_ms else None,
    }


def measure_mode(device_path: str, label, width, height, fps, samples: int) -> dict:
    """Open the capture mode (if any), stream during the control test, close."""

    import cv2

    capture = None
    achieved_fps = None
    frames_during_test = 0

    if width is not None:
        capture = cv2.VideoCapture(device_path, cv2.CAP_V4L2)
        capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        capture.set(cv2.CAP_PROP_FPS, fps)
        if not capture.isOpened():
            return {"mode": label, "error": "could not open capture"}
        for _ in range(10):
            capture.read()

    with V4l2ControlPlane(device_path) as plane:
        if capture is None:
            result = time_control_round_trips(plane, samples)
        else:
            # Keep the stream genuinely busy for the whole control test.
            started = time.perf_counter()
            result = None

            def drain_until(deadline: float) -> int:
                drained = 0
                while time.perf_counter() < deadline:
                    if capture.read()[0]:
                        drained += 1
                return drained

            drain_until(started + 0.5)  # settle
            control_started = time.perf_counter()
            result = time_control_round_trips(plane, samples)
            control_elapsed = time.perf_counter() - control_started

            # Measure the achievable frame rate over a comparable window.
            fps_started = time.perf_counter()
            frames_during_test = drain_until(fps_started + 2.0)
            achieved_fps = round(frames_during_test / 2.0, 1)
            result["control_window_s"] = round(control_elapsed, 2)

    if capture is not None:
        capture.release()

    result["mode"] = label
    result["achieved_fps"] = achieved_fps
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default=None, help="override device discovery")
    parser.add_argument("--samples", type=int, default=CONTROL_SAMPLES)
    parser.add_argument("--json", action="store_true", help="emit JSON only")
    arguments = parser.parse_args()

    device_path = resolve_device_path(arguments.device)
    results = []
    for label, width, height, fps in CAPTURE_MODES:
        if not arguments.json:
            print(f"measuring {label} ...", file=sys.stderr)
        results.append(
            measure_mode(device_path, label, width, height, fps, arguments.samples)
        )

    report = {"device_path": device_path, "results": results}

    if arguments.json:
        print(json.dumps(report, indent=2))
        return 0

    print(f"\nPTZ control latency vs video load on {device_path}")
    print(f"{'mode':<16} {'fps':>6} {'ok':>7} {'fail':>5} "
          f"{'median':>8} {'p95':>8} {'max':>8}")
    print("-" * 62)
    for entry in results:
        if "error" in entry:
            print(f"{entry['mode']:<16} {entry['error']}")
            continue
        print(
            f"{entry['mode']:<16} "
            f"{str(entry['achieved_fps'] or '-'):>6} "
            f"{entry['succeeded']:>3}/{entry['attempted']:<3} "
            f"{entry['failed']:>5} "
            f"{str(entry['latency_ms_median'] or '-'):>8} "
            f"{str(entry['latency_ms_p95'] or '-'):>8} "
            f"{str(entry['latency_ms_max'] or '-'):>8}"
        )
    for entry in results:
        for reason in entry.get("failure_reasons", []):
            print(f"\n  {entry['mode']}: {reason}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
