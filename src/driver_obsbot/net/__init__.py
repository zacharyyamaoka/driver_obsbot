"""driver_obsbot.net (was bam_ws obsbot_net): the OBSBOT as an always-on dora-rs network device (the stdlib-only half).

The base driver (:class:`driver_obsbot.ObsbotPtzCamera`) stays the only code that talks to the
camera. Around it:

- ``driver_obsbot.dora_node``: the dora node that owns the stream and the gimbal, publishes
  ``image`` / ``state`` / ``health`` and takes ``command`` (Linux, next to the camera).
- this package, ``driver_obsbot.net``, **standard library only** at import time (dora and pyarrow are
  imported inside the gateway's dora entry point), so it also runs on a machine with no camera and
  no V4L2 (the Windows camera box: ``python -m driver_obsbot.net``, needing only
  ``driver_obsbot/__init__.py`` and this folder). WHY that works here: ``driver_obsbot/__init__``
  imports nothing until a name is used (PEP 562), so the ``fcntl`` the camera modules need is never
  imported. In bam_ws this was a second top-level package (``obsbot_net``) for the same reason.

  - :mod:`.protocol`: the wire format, defined once.
  - :mod:`.gateway`: a normal dora node that serves a local socket to CLIs (WHY a gateway: dora
    0.5.0 never answers a dynamic node that connects after a multi-machine dataflow has started).
  - :mod:`.client` and :mod:`.cli` (``obsbot-net``): socket only, hard deadlines, no dora.
  - other machines: the gateway's LAN listener (one private address, a LAN allowlist), so a CLI on
    the Windows camera box needs Python and this folder, and no dora node there.

Every module here uses only relative imports and the standard library. The driver_obsbot
README's "A network device on dora-rs" has the graph and the commands.
"""
