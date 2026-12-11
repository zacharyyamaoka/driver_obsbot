"""D0, the vendor stack alone: the OBSBOT through V4L2's own tools, with no line of this package.

Zach (2026-12-10): "Vendors Driver - Passes vendor only checks" and "its important to like show examples of it being
used just vanilla and pure". The OBSBOT's vendor stack on Linux is the kernel's uvcvideo driver (OBSBOT ships no
Linux SDK or app), reached here two stock ways:

- ``v4l2-ctl`` (v4l-utils): list the devices and every control, read one, write one;
- OpenCV's V4L2 backend: one frame.

If this script fails, the problem is below the driver (cable, kernel, permissions, the camera), and no fix in
driver_obsbot can help. It writes ``brightness`` and puts it back, and grabs one frame: run it only when nothing
else needs the camera.

    uv run --project /home/bam/driver_obsbot --extra hardware python /home/bam/driver_obsbot/examples/00_vendor_only.py [/dev/videoN]

Status: run on hardware 2026-12-11 (OBSBOT Tiny 4K and EMEET PIXY: brightness round trip, one 640x480 frame); the D0 rung runs it on each plugged camera this driver claims (robot-driver.toml
[driver.vendor_only], ``robot-drivers status --run --hardware``).
WHY not named plot_*: mkdocs-gallery runs plot_* files on every docs build, and this one opens the real camera.
"""

from __future__ import annotations

import subprocess
import sys


def v4l2_ctl(*args: str) -> str:
    return subprocess.run(["v4l2-ctl", *args], check=True, capture_output=True, text=True, timeout=10).stdout


def find_obsbot() -> str:
    """The first capture node whose card name says OBSBOT (``v4l2-ctl --list-devices``)."""

    lines = v4l2_ctl("--list-devices").splitlines()
    for index, line in enumerate(lines):
        if "OBSBOT" in line and not line.startswith("\t"):
            return lines[index + 1].strip()  # the first node under the card is the capture node
    raise SystemExit("no OBSBOT in v4l2-ctl --list-devices")


def brightness_range(device: str) -> tuple[int, int]:
    """(min, max) of the brightness control, from ``v4l2-ctl --list-ctrls`` (OBSBOT 0..100, EMEET PIXY 0..255)."""

    for line in v4l2_ctl("-d", device, "--list-ctrls").splitlines():
        if line.strip().startswith("brightness "):
            fields = dict(part.split("=") for part in line.split(":", 1)[1].split() if "=" in part)
            return int(fields["min"]), int(fields["max"])
    raise SystemExit(f"{device} has no brightness control")


def main() -> None:
    device = sys.argv[1] if len(sys.argv) > 1 else find_obsbot()
    print(f"device: {device}")
    print(v4l2_ctl("-d", device, "--list-ctrls-menus"))

    # WHY an in-range value and a finally (2026-12-11, first run on the real OBSBOT and PIXY): the OBSBOT's brightness
    # is 0..100, so the old fixed 140 was refused rather than clamped; and the camera's owner reads these settings, so
    # the original value goes back even when a later step fails.
    before = int(v4l2_ctl("-d", device, "--get-ctrl=brightness").split(":")[1])
    low, high = brightness_range(device)
    probe = low + (high - low) // 4 if before != low + (high - low) // 4 else low + (high - low) // 2
    try:
        v4l2_ctl("-d", device, f"--set-ctrl=brightness={probe}")
        written = int(v4l2_ctl("-d", device, "--get-ctrl=brightness").split(":")[1])
        print(f"brightness {before} -> wrote {probe} -> reads {written} (range {low}..{high})")
    finally:
        v4l2_ctl("-d", device, f"--set-ctrl=brightness={before}")
    restored = int(v4l2_ctl("-d", device, "--get-ctrl=brightness").split(":")[1])
    print(f"brightness restored: {restored}")
    if written != probe or restored != before:
        raise SystemExit(f"brightness did not round-trip: wrote {probe}, read {written}; restored {restored} of {before}")

    import cv2

    capture = cv2.VideoCapture(device, cv2.CAP_V4L2)
    try:
        ok, frame = capture.read()
    finally:
        capture.release()
    print("one frame:", frame.shape if ok else "none (is another process streaming?)")
    if not ok:
        raise SystemExit(f"no frame from {device}")


if __name__ == "__main__":
    main()
