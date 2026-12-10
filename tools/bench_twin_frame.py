"""How long one firmware-twin frame costs: ``FirmwareTwin.read()`` at three sizes, gimbal at home and turned.

Each figure is the median over ``--frames`` reads, as CPU ms (``time.thread_time``: the work, whatever else runs on
the machine) and wall ms (``time.perf_counter``). The poses are read in turn, so machine load falls on both alike.
The load average is printed with the table: on a busy machine wall time is the one that moves.

    env -u VIRTUAL_ENV uv run --project /home/bam/driver_obsbot python /home/bam/driver_obsbot/tools/bench_twin_frame.py

WHY thread_time and not process_time: numpy may hand work to other threads; the render here is single-threaded
numpy, so the calling thread's CPU time is the frame's cost, and other threads of this process never count.
"""

from __future__ import annotations

import argparse
import json
import os
import statistics
import time
from importlib.metadata import version

from driver_obsbot.firmware_twin import FirmwareTwin
from driver_obsbot.types import PtzState

SIZES = ((640, 360), (1280, 720), (1920, 1080))
#: Home, and the pose robot_models' own bench calls "turned" (tools/bench_ideal_scene.py): pan 30, tilt 15 degrees.
POSES = {"home": PtzState(0.0, 0.0, 100), "panned": PtzState(30.0, 15.0, 100)}


def time_reads(twin: FirmwareTwin, frames: int) -> tuple[list[float], list[float]]:
    cpu_ms, wall_ms = [], []
    for _ in range(frames):
        cpu0, wall0 = time.thread_time(), time.perf_counter()
        twin.read()
        cpu_ms.append((time.thread_time() - cpu0) * 1e3)
        wall_ms.append((time.perf_counter() - wall0) * 1e3)
    return cpu_ms, wall_ms


def bench(frames: int) -> list[dict]:
    rows = []
    for width, height in SIZES:
        twins = {}
        for name, pose in POSES.items():
            # rate_hz high so read() never sleeps to keep a stream rate; each pose its own simulated device.
            twin = FirmwareTwin(f"twin:bench-{name}-{width}", width=width, height=height, rate_hz=1e6, mount=None,
                                image_controls=None, initial_pose=pose)
            twin.open()
            twin.read()  # warm: caches (robot_models' ray grid) and first-touch allocation
            twins[name] = twin
        samples = {name: ([], []) for name in POSES}
        for _ in range(frames):  # interleaved, one read per pose per round
            for name, twin in twins.items():
                cpu, wall = time_reads(twin, 1)
                samples[name][0].extend(cpu)
                samples[name][1].extend(wall)
        for name, twin in twins.items():
            twin.close()
            cpu, wall = samples[name]
            rows.append({"size": f"{width}x{height}", "pose": name, "cpu_ms": round(statistics.median(cpu), 2),
                         "wall_ms": round(statistics.median(wall), 2)})
    return rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--frames", type=int, default=15)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    load_before = os.getloadavg()[0]
    rows = bench(args.frames)
    load_after = os.getloadavg()[0]
    result = {"robot_models": version("robot-models-lib"), "frames": args.frames,
              "load_avg_1min": [round(load_before, 1), round(load_after, 1)], "rows": rows}
    if args.json:
        print(json.dumps(result))
        return
    print(f"robot_models {result['robot_models']}, median of {args.frames} reads, "
          f"load average {load_before:.1f} -> {load_after:.1f}")
    print(f"{'size':>10} {'pose':>7} {'CPU ms':>8} {'wall ms':>8}")
    for row in rows:
        print(f"{row['size']:>10} {row['pose']:>7} {row['cpu_ms']:>8.2f} {row['wall_ms']:>8.2f}")


if __name__ == "__main__":
    main()
