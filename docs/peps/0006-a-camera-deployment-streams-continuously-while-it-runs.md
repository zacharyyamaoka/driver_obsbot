---
type: decision
id: "0006"
title: "A camera deployment streams continuously while it runs"
package: driver_obsbot
status: accepted
date: 2026-12-11
decided_by: Zach
supersedes: "[[0005-a-read-only-obsbot-streams-only-for-identify]]"
superseded_by:
related: ["[[0004-a-plugged-obsbot-is-a-read-only-idle-part]]", "[[Decisions/robot_components/0008-a-uvc-camera-publishes-its-own-compressed-mjpeg|robot_components 0008]]"]
tags: [decision]
---

# 0006 · A camera deployment streams continuously while it runs

## Context
RobotDx's camera page must show the camera "like looking inside of a Foxglove viewer". Zach, 2026-12-11: "we're
expecting it to be able to show the state and achieve Foxglove level latency." PEP 0005 kept the read-only part idle
unless a viewer asked (identify), and its amendment held the stream open for a viewer window (`VIEW_WINDOW_S`, 3 s)
after each ask: every page view still paid a stream open (0.7-0.9 s measured), auto exposure settling on screen and a
host-side decode to a 6.2 MB bgr8 frame before anything reached the browser.

## Options
- **Idle unless asked, viewer window (PEP 0005, before).** Cheapest when nobody looks; a cold start on every view.
- **Stream continuously while the deployment runs (chosen; the Foxglove model).** A deployment that runs is a camera
  that streams; a viewer subscribes and sees the next frame. It costs the camera's USB bandwidth and a decode per new
  frame for `current_state` all the time.
- **Stream continuously, but publish only decoded frames.** Keeps the 6 MB frames and the browser-side re-encode.

## Decision
The read-only part opens its stream at its first read, on a SEPARATE camera object that writes no control (the gimbal
is never moved), and keeps it open until `close`, reading in a background thread. The capture hands back the camera's
own MJPEG buffers (OpenCV V4L2 `CAP_PROP_CONVERT_RGB` 0; verified on both cameras 2026-12-11: every frame starts FF D8
and ends FF D9): `compressed()` returns the newest as a robot_msgs `CompressedImage`, stamped with the V4L2 buffer time
moved to epoch; `read()` is that frame decoded once (`cv2.imdecode`, in a decoder thread off the tick). `identify`
answers at once from the running stream. A stream another process holds stays a refusal, tried again every
`STREAM_RETRY_S`, never a fight. This supersedes PEP 0005 and, for cameras, robot_drivers PEP 0006's "a plug-in owner
never streams on launch". Code: `src/driver_obsbot/part.py` (`_ensure_stream`, `_stream_in_background`,
`_decode_in_background`, `compressed`), `src/driver_obsbot/camera.py` (`read_encoded`).

## Consequences
- robot_components' `CameraComponent.compressed` port (its PEP 0008) publishes the JPEG as the camera sent it
  (~130 kB OBSBOT, ~325 kB PIXY at 1080p, against 6.2 MB bgr8); the viewer decodes.
- The camera's stream is held while the deployment runs: another process that wants it must stop the deployment first
  (`lk stop <key>`), as for any owner.
- A decode per new frame runs all the time (20-40 ms each at load 60), off the tick. Measured CPU in the handoff.
- Tests: `tests/test_layout.py` (`test_the_stream_runs_from_the_first_read_and_never_moves_the_gimbal`,
  `test_reads_never_wait_for_the_stream`, `test_a_stream_another_process_holds_is_a_refusal_said_by_identify`).
