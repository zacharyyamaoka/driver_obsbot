---
type: decision
id: "0005"
title: "A read-only OBSBOT streams only for identify: one snapshot on a viewer's ask, the gimbal untouched"
package: driver_obsbot
status: superseded
date: 2026-12-11
decided_by: agent (driver_obsbot lane), following the Device connectivity system's rule "read-only and idle unless a viewer asks" and driver_realsense's idle part (d01883f)
supersedes:
superseded_by: "[[0006-a-camera-deployment-streams-continuously-while-it-runs]]"
related: ["[[0004-a-plugged-obsbot-is-a-read-only-idle-part]]", "[[Decisions/io-monitor/0012-robotdx-reaches-a-part-only-through-its-like|io-monitor 0012]]"]
tags: [decision]
---

# 0005 · A read-only OBSBOT streams only for identify: one snapshot on a viewer's ask, the gimbal untouched

## Context

[[0004-a-plugged-obsbot-is-a-read-only-idle-part]] made a plugged OBSBOT a read-only, idle part: the V4L2 control plane only,
a 0x0 idle Image, and every utility but `check_comms` refused. Its one gap: a person looking at the camera's row in RobotDx
sees no picture. On 2026-12-11 RobotDx's component subscriber gained a frame store for camera owners (the RealSense owner
session's lane): while a page is open it calls the part's standard `identify` ("Identify (snapshot)") on its `request`
port every 2 s and stores the colour it then publishes. driver_realsense's idle part already answers it (d01883f): "read-only
and idle unless a viewer asks" (Device connectivity system, 2026-12-11).

## Options

- **Keep identify refused** (0004 as written). Lost: the camera's row never shows a picture, and the OBSBOT would be the one
  camera unlike the others.
- **Stream continuously in the owner.** Lost: it takes the stream from any other process (obsbot-viewer, the recorder) and
  breaks 0004's "never streams on launch".
- **identify = one snapshot from a separate, short-lived stream** (chosen).

## Decision

`ObsbotPart(read_only=True)` offers `check_comms` and `identify`. `identify` (`src/driver_obsbot/part.py`,
`_identify` → `_take_snapshot`) builds a SEPARATE camera object with `controls={}` and `image_controls=None` (nothing
written, so the gimbal and every image control stay as they are), opens the stream, lets auto exposure settle for
`SNAPSHOT_WARMUP_FRAMES`, keeps one frame and closes; the whole ask is bounded by `SNAPSHOT_TIMEOUT_S`. A stream another
process holds is a refusal (the open's RuntimeError), never a fight. Every later `read()` carries that frame, still
`meta["stream"] = "idle"`, with `meta["snapshot_stamp"]` and the snapshot's own meta as `snapshot_*`, until the next
identify. `configure` and `reset` stay refused.

## Consequences

- RobotDx's camera page gets a picture of a plugged OBSBOT or PIXY while someone looks at it, and nothing streams otherwise.
- Each identify costs one stream open (about a second on the real camera); RobotDx's 2 s cadence while a page is open
  is the expected load. Repeated identifies leave the controls and the pose unchanged (the test asserts it twice).
- Proof: `tests/test_layout.py::test_identify_is_one_snapshot_then_idle_again_and_never_moves_the_gimbal` on the firmware
  twin (pixels, still idle, the twin's stream released, controls and pose unchanged after two identifies).
- Same day, from the live RobotDx check: a snapshot taken inside identify held the deployment's tick ("31 ticks skipped"
  on the PIXY's row), so identify now only starts the snapshot on a background thread and answers at once
  (`_start_snapshot`); the frame arrives on a later read, and a failure is the next identify's answer. Proof:
  `test_identify_never_blocks_the_deployments_tick`, `test_a_failed_snapshot_is_the_next_identifys_answer`.
