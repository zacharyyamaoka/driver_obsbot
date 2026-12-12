# Run the tests

Moved here from the README (Zach, 2026-12-11: "really slim it down... most of the stuff should be in the documentation").

```mermaid
flowchart LR
  run[pytest in no_device_run.py sandbox] --> twin[firmware-twin tests always run]
  run --> real{DRIVER_OBSBOT_REAL=1?}
  real -- yes --> hw[real half writes controls, moves gimbal, restores]
  real -- no --> skip[real half skipped]
```


The firmware-twin half always runs; the real half only with `DRIVER_OBSBOT_REAL=1` (it writes controls and moves
the gimbal, restoring both). Run inside the device-free sandbox for the twin:

```bash
env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- uv run --project /home/bam/driver_obsbot --group dev pytest -q /home/bam/driver_obsbot/tests
```
