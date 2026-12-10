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

Status: written, not run on hardware (2026-12-10; the camera is on the arm mini PC).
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


def main() -> None:
    device = sys.argv[1] if len(sys.argv) > 1 else find_obsbot()
    print(f"device: {device}")
    print(v4l2_ctl("-d", device, "--list-ctrls-menus"))

    before = v4l2_ctl("-d", device, "--get-ctrl=brightness").split(":")[1].strip()
    v4l2_ctl("-d", device, "--set-ctrl=brightness=140")  # out of range: uvcvideo clamps it
    print("brightness after writing 140:", v4l2_ctl("-d", device, "--get-ctrl=brightness").strip())
    v4l2_ctl("-d", device, f"--set-ctrl=brightness={before}")

    import cv2

    capture = cv2.VideoCapture(device, cv2.CAP_V4L2)
    try:
        ok, frame = capture.read()
    finally:
        capture.release()
    print("one frame:", frame.shape if ok else "none (is another process streaming?)")


if __name__ == "__main__":
    main()
