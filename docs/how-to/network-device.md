# Run the network device (dora-rs)

Moved here from the README (Zach, 2026-12-11: "really slim it down... most of the stuff should be in the documentation").

```mermaid
flowchart LR
  cam[camera, real or twin] --> service[CameraService] --> node[dora node] --> gw[obsbot_gateway] --> cli([obsbot-net status, conf])
```


`dora_node.py` is the thin node around `CameraService` (no dora in it); `driver_obsbot.net` is the stdlib-only
protocol (`obsbot-net/1`, extended additively with `conf_list` / `conf_get` / `conf_set`), gateway and CLI;
`dora/` holds the dataflows, the exec wrappers, the supervisor and its unit, `robotdx/` the RobotDx check and the
device plugin's declaration (`robotdx/obsbot_ptz_camera.toml`, to copy over io-diagnostics' `plugins.d`). The live
`obsbot-dataflow.service` still runs bam_ws's copy: switching it to this package is a later step.

```bash
/home/bam/driver_obsbot/dora/bin/obsbot-net status --json
```

```bash
/home/bam/driver_obsbot/dora/bin/obsbot-net conf set brightness 50
```
