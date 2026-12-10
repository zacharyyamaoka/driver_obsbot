"""Record a real OBSBOT control session for D2 (replay on the firmware twin): replay.PROBES on the camera, every
control and the gimbal restored afterwards, written as JSON lines.

Real camera only: it writes controls and moves the gimbal (to the travel limits and back). Run it when the rig is
free; nothing else may be moving the camera. Not run as of 2026-12-10.

    DRIVER_OBSBOT_REAL=1 uv run --project /home/bam/driver_obsbot python /home/bam/driver_obsbot/tools/record_session.py /home/bam/driver_obsbot/docs/evidence/obsbot-session-real-<date>.jsonl [/dev/videoN]

Then tests/test_replay.py replays every docs/evidence/obsbot-session-real-*.jsonl on the firmware twin.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

from driver_obsbot import ObsbotConfig, make_camera
from driver_obsbot.controls import MASTERS
from driver_obsbot.replay import PROBES, run_exchange, write_session
from driver_obsbot.v4l2 import V4l2ControlError


def main() -> int:
    if os.environ.get("DRIVER_OBSBOT_REAL") != "1":
        print("refusing: this writes controls and moves the real gimbal; set DRIVER_OBSBOT_REAL=1", file=sys.stderr)
        return 2
    output = Path(sys.argv[1])
    device = sys.argv[2] if len(sys.argv) > 2 else None
    camera = make_camera(ObsbotConfig(device_path=device, mount=None, image_controls=None), backend="real")
    camera.open_controls()
    saved = {name: camera.conf_get(name) for name in camera.conf_names()}
    try:
        exchanges = [run_exchange(camera, probe) for probe in PROBES]
    finally:
        for name in sorted(saved, key=lambda n: n not in MASTERS):
            try:
                camera.conf_set(name, saved[name])
            except V4l2ControlError:
                continue  # inactive again under its restored master, or an off-menu firmware value
        camera.close()
    write_session(output, exchanges)
    print(f"{len(exchanges)} exchanges -> {output}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
