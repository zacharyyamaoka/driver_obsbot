# Contract

What goes in, what comes out, and what it refuses. Anything a caller may rely on is written here; anything not
written here may change.

```mermaid
flowchart LR
  given([ObsbotConfig, aim in degrees, controls by name, CameraCommand JSON]) --> pkg[driver_obsbot camera, real or twin]
  pkg --> out([CameraFrame, CameraObservation, PtzState, PtzLimits, conf values])
  pkg -.-> refused{{KeyError on an unknown control, rejected or clamped writes}}
```

## In

- `ObsbotConfig` (device path, stream mode, image controls, raw V4L2 `controls`, mount) and a backend, `"real"` or
  `"twin"`: `make_camera(config, backend=...)`.
- Aim in degrees (`move_to`, `move_by`, `center`): positive pan aims right, positive tilt aims up, zoom 0 = widest.
- Controls by name in raw V4L2 units (`conf_set`), names from `driver_obsbot.CONTROL_IDS`.
- Over the network: `CameraCommand` JSON, protocol `obsbot-net/1` (`goto`, `move_by`, `center`, `snapshot`, `ping`,
  `conf_list`, `conf_get`, `conf_set`).

## Out

- `CameraFrame` (BGR, read-only, host timestamp) from `read()`; `CameraObservation` (never raises) from `observe()`.
- `PtzState` the camera reports after a move; `PtzLimits` read from the device.
- `conf_get` / `conf_set`: the value the device holds; `conf_describe`: range, step, default, type, inactive.
- The dora node's `image`, `state`, `health`, `reply`, `snapshot` outputs; `obsbot-net status --json` with `age_s`
  (exit 0 healthy, 3 no gateway, 5 stale).

## Refuses (and says why)

- An unknown control name: `KeyError` naming the known ones (also when building `ObsbotConfig`).
- A menu index the device does not list: `V4l2ControlError` (`EINVAL`).
- A control whose automatic master is on: `ControlUnavailableError` (`EACCES`), "turn that off first".
- A configured value the device refuses fails `open()` and leaves the camera closed.
- Out-of-range and off-step values are **not** refused: the device clamps and steps them, and says what it holds.
