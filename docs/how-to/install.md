# Install

Moved here from the README (Zach, 2026-12-11: "really slim it down... most of the stuff should be in the documentation"). The README's quick start has the one pip line; this is a local checkout and its extras.

```mermaid
flowchart LR
  checkout([checkout]) --> base[uv pip install -e]
  base --> extras{extras}
  extras -- hardware --> cv[frames via OpenCV]
  extras -- dora --> node[obsbot-net network node]
  base --> light[import driver_obsbot: stdlib control plane only]
```


From a checkout (the extras: `hardware` = frames via OpenCV, `dora` = the network node). The
runtime dependencies are robot_msgs and robot_models (pinned git revisions in `pyproject.toml`; robot_models brings the
firmware twin's physics and the part outside, numpy + robot_msgs only):

```bash
uv pip install -e "/home/bam/driver_obsbot[hardware]"
```

The control plane (pan/tilt/zoom and every V4L2 control) needs nothing but the standard library: the camera's
"vendor SDK" is the kernel's uvcvideo driver, reached with `fcntl.ioctl`. robot_msgs and robot_models are imported only
where their types are used (`devices`, `msgs`, `firmware_twin`, `part`), so `import driver_obsbot` and the `obsbot-net`
CLI stay light.
