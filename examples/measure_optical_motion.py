#!/usr/bin/env python3
"""Measure which way the *image* moves when the gimbal is commanded, and whether
it moves at all under video load.

Two questions, one experiment:

1. **Sign convention.** UVC's ``pan_absolute`` is defined in the spec, but what
   a user means by "pan right" is a statement about the picture.  Rather than
   guess, command a known angle and measure the resulting image translation by
   phase correlation.

2. **Does the gimbal actually move under load?**  ``VIDIOC_S_CTRL`` returning
   success only proves the driver accepted the value -- it echoes back from
   cache.  Optical flow is the ground truth for whether the motor obeyed.

Run with nothing else holding the camera:

    cd ~/driver_obsbot
    python examples/measure_optical_motion.py
    python examples/measure_optical_motion.py --json
"""

from __future__ import annotations

import argparse
import json
import sys
import time

from driver_obsbot import ObsbotPtzCamera

#: Capture modes to repeat the whole sweep in, cheapest first.
CAPTURE_MODES = (
    ("1280x720@30", 1280, 720, 30.0),
    ("1920x1080@30", 1920, 1080, 30.0),
    ("1920x1080@60", 1920, 1080, 60.0),
    ("3840x2160@30", 3840, 2160, 30.0),
)

#: Commanded excursions, in degrees, from centre.
PAN_TEST_DEGREES = 20.0
TILT_TEST_DEGREES = 15.0

#: The gimbal is a physical motor; give it time and keep draining frames so the
#: comparison frame is current rather than a stale buffered one.
SETTLE_SECONDS = 1.6


def _grayscale_float(frame_pixels):
    import cv2

    grey = cv2.cvtColor(frame_pixels, cv2.COLOR_BGR2GRAY)
    return grey.astype("float32")


def _drain(camera: ObsbotPtzCamera, seconds: float):
    """Read continuously for ``seconds`` and return the final frame."""

    last = None
    deadline = time.perf_counter() + seconds
    while time.perf_counter() < deadline:
        observation = camera.observe()
        if observation.ok:
            last = observation.frame
    return last


def measure_axis(camera: ObsbotPtzCamera, axis: str, degrees: float) -> dict:
    """Command +/-``degrees`` on one axis and measure the image translation."""

    import cv2

    camera.center()
    reference = _drain(camera, SETTLE_SECONDS)
    if reference is None:
        return {"axis": axis, "error": "no reference frame"}

    if axis == "pan":
        commanded = camera.move_to(pan_deg=degrees)
        commanded_degrees = commanded.pan_deg
    else:
        commanded = camera.move_to(tilt_deg=degrees)
        commanded_degrees = commanded.tilt_deg

    moved = _drain(camera, SETTLE_SECONDS)
    if moved is None:
        return {"axis": axis, "error": "no frame after move"}

    window = cv2.createHanningWindow(
        (reference.width, reference.height), cv2.CV_32F
    )
    (shift_x, shift_y), response = cv2.phaseCorrelate(
        _grayscale_float(reference.pixels),
        _grayscale_float(moved.pixels),
        window,
    )

    camera.center()
    _drain(camera, SETTLE_SECONDS * 0.6)

    return {
        "axis": axis,
        "commanded_deg": round(float(degrees), 1),
        "reached_deg": round(float(commanded_degrees), 1),
        "image_shift_x_px": round(float(shift_x), 1),
        "image_shift_y_px": round(float(shift_y), 1),
        "phase_correlation_response": round(float(response), 3),
        "moved": abs(shift_x) > 5.0 or abs(shift_y) > 5.0,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default=None)
    parser.add_argument("--json", action="store_true")
    parser.add_argument(
        "--modes", default=None,
        help="comma-separated subset of mode labels, e.g. '1920x1080@30'",
    )
    arguments = parser.parse_args()

    selected = CAPTURE_MODES
    if arguments.modes:
        wanted = {name.strip() for name in arguments.modes.split(",")}
        selected = tuple(mode for mode in CAPTURE_MODES if mode[0] in wanted)

    report = []
    for label, width, height, rate_hz in selected:
        if not arguments.json:
            print(f"measuring {label} ...", file=sys.stderr)
        try:
            with ObsbotPtzCamera(
                arguments.device, width=width, height=height, rate_hz=rate_hz
            ) as camera:
                measurements = [
                    measure_axis(camera, "pan", PAN_TEST_DEGREES),
                    measure_axis(camera, "pan", -PAN_TEST_DEGREES),
                    measure_axis(camera, "tilt", TILT_TEST_DEGREES),
                    measure_axis(camera, "tilt", -TILT_TEST_DEGREES),
                ]
            report.append({"mode": label, "measurements": measurements})
        except RuntimeError as exc:
            report.append({"mode": label, "error": str(exc)})

    if arguments.json:
        print(json.dumps(report, indent=2))
        return 0

    print("\nCommanded gimbal angle vs measured image translation")
    print("(phase correlation; +x = image content moved RIGHT, +y = moved DOWN)\n")
    print(f"{'mode':<15} {'axis':<6} {'cmd':>7} {'reached':>8} "
          f"{'shift_x':>9} {'shift_y':>9} {'resp':>6} {'moved':>6}")
    print("-" * 74)
    for block in report:
        if "error" in block:
            print(f"{block['mode']:<15} ERROR: {block['error'][:50]}")
            continue
        for entry in block["measurements"]:
            if "error" in entry:
                print(f"{block['mode']:<15} {entry['axis']:<6} {entry['error']}")
                continue
            print(
                f"{block['mode']:<15} {entry['axis']:<6} "
                f"{entry['commanded_deg']:>7} {entry['reached_deg']:>8} "
                f"{entry['image_shift_x_px']:>9} {entry['image_shift_y_px']:>9} "
                f"{entry['phase_correlation_response']:>6} "
                f"{'YES' if entry['moved'] else 'NO':>6}"
            )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
