# Provenance: what came from bam_ws, and what stayed

Lifted on 2026-12-10 from **bam_ws @ `0ef98e96334974af52d77eac6d4fa386dd4d5134`** (`git status` clean for the
package directory at that commit; the directory was last changed in `3fe5ab651`). The raw copy is commit `06e1097`
here: byte for byte, then only the renames `obsbot_ptz_camera` -> `driver_obsbot`, `obsbot_net` ->
`driver_obsbot.net` and bam_ws paths -> `/home/bam/driver_obsbot`. Every later change is a separate commit, so
`git diff 06e1097 -- <file>` shows exactly what this package changed.

bam_ws was not edited. The live `obsbot-dataflow.service`, its dataflow, gateway and socket still run bam_ws's copy.

| bam_ws source (under `src/core/mdp/agent/sensors/obsbot_ptz_camera/`) | last commit touching it | here | change |
|---|---|---|---|
| `src/obsbot_ptz_camera/camera.py` | `3fe5ab651` | `src/driver_obsbot/camera.py` | + controls= argument, conf_* methods, apply_controls, from_config (applied in open()) |
| `src/obsbot_ptz_camera/twin.py` | `5df04888d` | `src/driver_obsbot/twin.py` | reworked: the real driver's methods borrowed, TwinControlPlane; constructor = the real one's (decision 0002) |
| `src/obsbot_ptz_camera/v4l2.py` | `3119531cd` | `src/driver_obsbot/v4l2.py` | the 4 fcntl.ioctl calls go through one _ioctl seam (behaviour unchanged) |
| `src/obsbot_ptz_camera/types.py` | `3fe5ab651` | `src/driver_obsbot/types.py` | renamed only |
| `src/obsbot_ptz_camera/models.py` | `3fe5ab651` | `src/driver_obsbot/models.py` | renamed only |
| `src/obsbot_ptz_camera/optics.py` | `3fe5ab651` | `src/driver_obsbot/optics.py` | renamed only |
| `src/obsbot_ptz_camera/mount.py` | `af9be2c85` | `src/driver_obsbot/mount.py` | renamed only |
| `src/obsbot_ptz_camera/dora_node.py` | `e466c1598` | `src/driver_obsbot/dora_node.py` | + conf_list / conf_get / conf_set on the control thread |
| `src/obsbot_ptz_camera/tap.py` | `18659a4d5` | `src/driver_obsbot/tap.py` | renamed only (FrameTap for the node; its obsbot-tap main() kept, not installed as a script) |
| `src/obsbot_ptz_camera/discovery.py` | `3fe5ab651` | `src/driver_obsbot/discovery.py` | renamed only |
| `src/obsbot_ptz_camera/__init__.py` | `3fe5ab651` | `src/driver_obsbot/__init__.py` | rewritten: lazy (PEP 562) so driver_obsbot.net needs no fcntl |
| `src/obsbot_net/protocol.py` | `5df04888d` | `src/driver_obsbot/net/protocol.py` | + conf ops and fields, additive under obsbot-net/1 |
| `src/obsbot_net/gateway.py` | `5df04888d` | `src/driver_obsbot/net/gateway.py` | renamed only |
| `src/obsbot_net/cli.py` | `e466c1598` | `src/driver_obsbot/net/cli.py` | + `conf list / get / set` |
| `src/obsbot_net/client.py` | `5df04888d` | `src/driver_obsbot/net/client.py` | renamed only |
| `src/obsbot_net/__init__.py` | `5df04888d` | `src/driver_obsbot/net/__init__.py` | docstring: why it is a subpackage now |
| `src/obsbot_net/__main__.py` | `5df04888d` | `src/driver_obsbot/net/__main__.py` | docstring |
| `dora/dataflow.yml` | `e466c1598` | `dora/dataflow.yml` | paths -> /home/bam/driver_obsbot |
| `dora/dataflow.twin.yml` | `5df04888d` | `dora/dataflow.twin.yml` | paths -> /home/bam/driver_obsbot |
| `dora/keep_dataflow.sh` | `5df04888d` | `dora/keep_dataflow.sh` | unchanged |
| `dora/setup_venv.sh` | `5df04888d` | `dora/setup_venv.sh` | module name; default venv ~/.local/share/obsbot-net/driver-obsbot-venv (not the live one) |
| `dora/systemd/obsbot-dataflow.service` | `5df04888d` | `dora/systemd/obsbot-dataflow.service` | paths; NOT installed (the live unit still runs bam_ws) |
| `dora/bin/obsbot-node` | `5df04888d` | `dora/bin/obsbot-node` | module name, venv path |
| `dora/bin/obsbot-gateway` | `5df04888d` | `dora/bin/obsbot-gateway` | module name, venv path |
| `dora/bin/obsbot-net` | `5df04888d` | `dora/bin/obsbot-net` | module name, venv path |
| `tests/conftest.py` | `384c8f65f` | `tests/conftest.py` | switch DRIVER_OBSBOT_REAL=1 (OBSBOT_HARDWARE_TESTS=1 still works); viewer/agent modules dropped from its list |
| `tests/net_harness.py` | `5df04888d` | `tests/net_harness.py` | renamed only |
| `tests/test_net_node.py` | `e466c1598` | `tests/test_net_node.py` | renamed only |
| `tests/test_net_gateway.py` | `e466c1598` | `tests/test_net_gateway.py` | renamed only |
| `tests/test_types.py` | `76fc593cc` | `tests/test_types.py` | renamed only |
| `tests/test_v4l2.py` | `76fc593cc` | `tests/test_v4l2.py` | renamed only |
| `tests/test_discovery.py` | `5df04888d` | `tests/test_discovery.py` | renamed only |
| `tests/test_models.py` | `3fe5ab651` | `tests/test_models.py` | 2 viewer tests removed (test_drag_uses_each_axis_focal_length, test_scroll_zoom_moves_a_pixy_whose_zoom_starts_at_100): they test viewer.py, which stayed |
| `tests/test_mount.py` | `af9be2c85` | `tests/test_mount.py` | 2 viewer tests removed (test_the_viewer_and_the_driver_agree_on_the_key, test_drag_uses_the_device_width_for_the_lens): same reason |
| `tests/test_optics.py` | `3119531cd` | `tests/test_optics.py` | renamed only |
| `tests/test_tap.py` | `18659a4d5` | `tests/test_tap.py` | renamed only |
| `tests/test_hardware.py` | `3119531cd` | `tests/test_hardware.py` | renamed only (real camera, opt-in) |
| `tests/test_click_to_aim_hardware.py` | `384c8f65f` | `tests/test_click_to_aim_hardware.py` | renamed only (real camera, opt-in) |
| `DATASHEET.md` | `af9be2c85` | `DATASHEET.md` | unchanged (its commands still name the bam_ws paths it was measured from) |
| `docs/Log.md` | `3fe5ab651` | `docs/log/Log.md` | unchanged |
| `examples/measure_control_under_load.py` | `76fc593cc` | `examples/measure_control_under_load.py` | renamed only (real camera) |
| `examples/measure_optical_motion.py` | `76fc593cc` | `examples/measure_optical_motion.py` | renamed only (real camera) |

Also lifted: `robotdx/dora_obsbot.toml` from io-diagnostics `plugins.d/dora_obsbot.toml` @ `ba599ef` (paths only;
not installed).

New here: `src/driver_obsbot/controls.py` (the control table + `TwinControlPlane`), `config.py` (`ObsbotConfig`,
`make_camera`), `tests/test_conformance.py`, `tests/test_net_conf.py`, `tests/test_package.py`, decision 0002.

## What stayed in bam_ws, and why

| file | why it is not driver |
|---|---|
| `viewer.py`, `gui.py` (`obsbot-viewer`, `obsbot-ptz-gui`) | desktop apps that use the driver (Dear PyGui); their tests (`test_viewer_*`) and report builders (`docs/build_*_report.py`, `docs/record_*_journey.py`) stay with them |
| `agent.py` (`obsbot-agent`) | the agent CLI that steers the camera directly and serves the `obsbot-camera` skill; a consumer, and the skill names its path |
| `audio.py` | the Tiny 4K's microphone through PipeWire: not the camera driver |
| `glow.py` + `dora/systemd/obsbot-glow.service` | the belt-lamp detector that reads the image topic: an application on top |
| `diagnostics.py` (RobotDx device plugin `obsbot_ptz_camera`) | registered in io-diagnostics by its bam_ws path and module name, and its `open_console` action launches `obsbot-viewer`, which stayed. The driver's own RobotDx row is the dora check, lifted as `robotdx/dora_obsbot.toml` |
| `docs/Logs.md` | a prompt transcript, not a fact log |
| `dora/out/` | dora's generated session files |
| `tests/test_agent_*`, `test_audio.py`, `test_glow.py`, `test_diagnostics.py`, `test_viewer_*` | tests of the files above |

## Before the live service moves here (a later step)

- Never run both dataflows: they share the dataflow name `obsbot`, the gateway socket
  `~/.local/share/obsbot-net/run/obsbot.sock`, the move log and the hold file, on purpose (one protocol, one
  device). Build this package's venv with `dora/setup_venv.sh` (its own `driver-obsbot-venv`), then repoint the unit.
- Copy `robotdx/dora_obsbot.toml` over io-diagnostics' copy, and point the `obsbot-camera` skill's `obsbot-net`
  path here.
- Run the real half of the conformance suite once (`DRIVER_OBSBOT_REAL=1`) with the rig free, to verify the
  unverified rows of `controls.TINY_4K`.
