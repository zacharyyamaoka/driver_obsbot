"""``ObsbotPart``: robot_models' camera outside (``CAMERA_RGB``: synchronous, robot_msgs out) over either backend.

    from robot_msgs.sensor import CameraConfig
    from driver_obsbot.part import ObsbotPart

    camera = ObsbotPart("obsbot")                                          # the firmware twin (backend="real": the camera)
    camera.read()                                                          # robot_msgs Image, bgr8
    camera.configure(CameraConfig(auto_exposure=False, exposure_time=0.02))  # CameraConfig, as it reads back
    camera.camera_info()                                                   # robot_msgs CameraInfo of the lens now
    camera.close()

WHY a part outside (Zach, Daily Note 2026-11-29: "all cameras should look the same from the outside"; robot_models PEP
0005 and 0008, the burger): this is what like_keras wraps (rung D3, ``robot_components.hardware.part_component``), what RobotDx
reads, and what robot_models' shared driver rulers hold to the contract (tests/test_driver_rulers.py). The mapping is
:mod:`driver_obsbot.msgs` (pure functions); this class keeps only the bookkeeping ``PartBase`` asks for.

Two rules of this outside, both the contract's:

- A ``configure`` must read back as set, so a value the camera would clamp, round to its step, refuse as a menu hole or
  refuse as inactive under its automatic master is refused HERE, before anything is written (ValueError; the device
  would otherwise change it silently). The camera's own rules decide (``controls.kernel_write_value``, the masters).
- ``reset`` restarts the stream and writes back the settings the part saw when it opened (every control but pan, tilt
  and zoom). WHY those: the OBSBOT keeps its controls through unplug (docs/log/Log.md), so a reopen alone would keep a
  changed exposure; a reset must not move the gimbal.

``read_only=True`` is the plug-in owner's camera (driver_obsbot_owner, robot_drivers PEP 0006: a plug-in owner reads
only and never streams on launch): it opens the V4L2 control plane alone (``open_controls``: no VIDIOC_STREAMON, no image
controls written, so a process that holds the stream keeps it), ``read()`` reads the pose the gimbal holds (pan, tilt,
zoom: control reads, which raise when the camera stopped answering) and returns an Image with NO pixels (0 x 0, stamped
now, the pose in meta as a real frame carries it, ``meta["idle"]`` saying why), ``configure`` and every utility but
``check_comms`` and ``identify`` are refused, and nothing is ever written to the device.

**A viewer asks for pixels with ``identify``** (the contract's standard "Identify (snapshot)"): a SEPARATE, short-lived
camera object opens the stream with no controls applied (``controls={}``, ``image_controls=None``: nothing written, the
gimbal untouched), lets auto exposure settle for a few frames, keeps one frame and closes; every later read carries that
frame, still ``meta["stream"] = "idle"`` with ``meta["snapshot_stamp"]``, until the next identify. identify only STARTS
the snapshot (a background thread) and answers at once, so the deployment's tick never waits for a stream open; a
failure (a stream another process holds is a refusal, never a fight) is the next identify's answer. WHY (2026-12-11, RobotDx's frame
store asks a camera/rgb owner's part for a snapshot while a page is open; driver_realsense idle.py d01883f does the
same): read-only and idle unless a viewer asks. Decision: docs/peps/0005.

**A viewer keeps the stream warm by asking again** (the viewer window, 2026-12-11): the snapshot's stream stays open for
``VIEW_WINDOW_S`` after the last identify, and every frame it reads replaces the one reads carry (``meta["snapshot_seq"]``).
A page that asks once a second sees the camera at its own rate; ``VIEW_WINDOW_S`` after the last ask it closes and the part
is idle again. No warm-up frames are skipped: exposure settles on screen. WHY (Zach, 2026-12-11: "it takes a really long
time for the stream to basically show up ... I'm expecting the performance here to basically be like looking inside of a
Foxglove viewer"): one open + five warm-up frames + close per picture gave one picture every 2 s (io-monitor
reports/stream-latency-2026-12-11.html).
"""

from __future__ import annotations

import dataclasses
import threading
import time
from typing import Any

from robot_drivers import camera as camera_contract
from robot_models.interfaces.base import PartBase
from robot_msgs.sensor import CameraInfo, CameraConfig, Image
from robot_msgs.std import Header

from . import msgs
from .config import BACKEND_ALIASES, ObsbotConfig, make_camera
from .controls import BY_NAME, MASTERS, PTZ_CONTROLS, TINY_4K, kernel_write_value
from .optics import pinhole_model, zoomed

#: The part's default camera: no mount turn and no re-baselining of a live picture on open (as obsbot_node opens it).
DEFAULT_CONFIG = ObsbotConfig(mount=None, image_controls=None, warmup_frames=0)
#: Each automatic master's manual value (the value under which the controls it governs are writable).
MANUAL: dict[str, int] = {spec.master: spec.master_manual for spec in TINY_4K if spec.master is not None}
#: identify's frames before the kept one (auto exposure and white balance settle) and its whole budget (open, settle, close).
SNAPSHOT_WARMUP_FRAMES = 5
SNAPSHOT_TIMEOUT_S = 10.0
VIEW_WINDOW_S = 3.0  # a viewer's identify keeps the stream this long after its last ask (module docstring)


class ObsbotPart(PartBase):
    """The OBSBOT as a robot_models ``CAMERA_RGB`` part. ``backend``: ``"firmware_twin"`` (simulated) or ``"real"``."""

    settings_type = CameraConfig
    kind = "rgb"
    UTILITIES = camera_contract.UTILITIES

    def __init__(self, name: str = "obsbot", *, config: ObsbotConfig = DEFAULT_CONFIG,
                 backend: str = "firmware_twin", read_only: bool = False, **twin_plugs: Any) -> None:
        super().__init__(name)
        self.read_only = bool(read_only)
        self.config = config
        self.backend = BACKEND_ALIASES.get(backend, backend)
        self.simulated = self.backend == "firmware_twin"
        if twin_plugs and not self.simulated:
            raise TypeError(f"{sorted(twin_plugs)} plug robot_models physics into the firmware twin only")
        self._twin_plugs = dict(twin_plugs)  # model= / scene= (robot_models' physics), usb= (its identity): twin only
        self._camera: Any = None
        self._snapshot: Image | None = None  # read-only: the last identify's frame, carried by every read
        self._snapshot_job: threading.Thread | None = None  # the snapshot being taken, off the deployment's tick
        self._snapshot_started = 0.0
        self._snapshot_error: str | None = None  # why the last snapshot failed; the next identify's answer
        self._view_until = 0.0  # monotonic: the viewer window's end
        self._view_frames = 0  # frames the current viewer stream has read
        self._view_seq = 0  # every frame any viewer stream read (meta["snapshot_seq"])
        if self.read_only:
            self._stored: dict[str, int] | None = None  # WHY: nothing is ever written back; and nothing opens until used
        else:
            self.camera = self._open()
            self._stored = self._image_controls()

    @property
    def camera(self) -> Any:
        """The opened camera. A read-only part opens its control plane at the first call that needs it, so building
        one (``from_device``, a launcher building its deployment) opens nothing."""

        if self._camera is None:
            if self._closed:
                raise RuntimeError(f"{self.name!r} is closed")
            self._camera = self._open()
        return self._camera

    @camera.setter
    def camera(self, value: Any) -> None:
        self._camera = value

    @classmethod
    def from_device(cls, device: Any, **options: Any) -> ObsbotPart:
        """The read-only, idle part of the plugged camera ``device`` names (a robot_msgs DeviceAddress, the robot_drivers
        PEP 0006 name, a USB port, ``/dev/videoN``, a serial, or ``"twin"``): what a plug-in launcher builds. Finds
        the camera (driver_obsbot.layout, passive and bounded) and opens nothing; raises LookupError when it is not
        there. ``options`` go to layout() (``timeout_s``, ``seams``)."""

        from .layout import camera_part, layout

        result = layout(device, **options)
        if not result.children:
            raise LookupError(result.note)
        row = result.children[0]
        return camera_part(*row.args_list, **row.args)

    def _open(self) -> Any:
        camera = make_camera(self.config, backend=self.backend, **self._twin_plugs)
        if self.read_only:
            camera.open_controls()  # WHY: the control plane only; the stream (and any process holding it) is left alone
        else:
            camera.open()
        return camera

    # ---- the device's controls
    def _controls(self) -> dict[str, int]:
        return {name: self.camera.conf_get(name) for name in self.camera.conf_names()}

    def _image_controls(self) -> dict[str, int]:
        return {name: value for name, value in self._controls().items() if name not in PTZ_CONTROLS}

    # ---- the stream
    def _read(self) -> Image:
        if self.read_only:
            idle = msgs.idle_image(self.camera.ptz, frame_id=f"{self.name}_optical")
            if self._snapshot is None:
                return idle
            meta = {**idle.header.meta, "snapshot_stamp": repr(float(self._snapshot.header.stamp)),
                    "snapshot_seq": str(self._view_seq),
                    **{f"snapshot_{key}": value for key, value in self._snapshot.header.meta.items()}}
            return Image(data=self._snapshot.data, encoding="bgr8",
                         header=Header(stamp=idle.header.stamp, frame_id=idle.header.frame_id, meta=meta))
        return msgs.image_from_frame(self.camera.read(with_pose=True), frame_id=f"{self.name}_optical")

    def identity(self) -> dict[str, Any]:
        """Who the camera says it is (its USB descriptor; the twin's is seeded with ``usb=``): manufacturer, model,
        serial_number, firmware_version, usb_vendor/usb_product/usb_bcd_device, ``unknown`` {field: why} for what the
        device does not report, and the ``route`` it was read by. What a deployment check matches against its record."""

        return self.camera.identity()

    def camera_info(self) -> CameraInfo:
        """The pinhole of the picture now: the lens (the twin's plugged robot_models model, the real camera's measured
        one) through the digital zoom it holds, turned with the mount."""

        lens = self.camera.model.lens
        base = getattr(self.camera, "camera_model", None)  # the firmware twin's plugged optics
        if base is None:
            base = pinhole_model(self.camera.width, self.camera.height, lens=lens)
        optics = zoomed(base, self.camera.ptz.zoom, lens=lens)
        if self.camera.mount.picture_rotation_deg % 180 == 90:  # a quarter turn swaps the picture's axes
            optics = type(optics)(width=optics.height, height=optics.width, fx=optics.fy, fy=optics.fx, cx=optics.cy,
                                  cy=optics.cx, distortion=optics.distortion,
                                  exposure_response=optics.exposure_response)
        return optics.camera_info(frame_id=f"{self.name}_optical")

    # ---- settings
    def _settings(self) -> CameraConfig:
        return msgs.settings_from_controls(self._controls(), frame_rate=self.config.rate_hz, frame_id=self.name)

    def _apply(self, changes: dict[str, Any]) -> None:
        if self.read_only:
            raise ValueError(f"{self.name!r} is read-only (the plug-in owner's camera): configure it through a writer")
        if "frame_rate" in changes:
            raise ValueError(f"{self.name!r}: frame_rate is the stream mode, chosen at open (ObsbotConfig.rate_hz)")
        writes = msgs.controls_from_settings(CameraConfig(**changes))
        before = self._controls()
        held = dict(before)
        # The camera's own rules, masters first (as apply_controls writes them): refuse what it would not hold as is.
        for name in sorted(writes, key=lambda control: control not in MASTERS):
            spec, value = BY_NAME[name], writes[name]
            if spec.master is not None and held[spec.master] != spec.master_manual:
                raise ValueError(f"{self.name!r}: {name} is inactive while {spec.master}={held[spec.master]} "
                                 f"(the camera refuses it; set the automatic mode off in the same configure)")
            try:
                stored = kernel_write_value(spec, value)
            except OSError as refused:
                raise ValueError(f"{self.name!r}: the camera refuses {name}={value}: {refused.strerror}") from None
            if stored != value:
                raise ValueError(f"{self.name!r}: {name}={value} would be held as {stored} (the camera snaps it)")
            held[name] = stored
        try:
            self.camera.apply_controls(writes)
        except OSError as refused:  # the real camera disagreed with the table: put back what was there, then refuse
            self._write_back({name: before[name] for name in writes})
            raise ValueError(f"{self.name!r}: the camera refused {writes}: {refused}") from None

    def _write_back(self, values: dict[str, int]) -> None:
        """Write ``values`` back whatever the automatic masters hold now: masters to manual first, the controls under
        them, then the masters' own values."""

        masters = [name for name in values if name in MASTERS]
        for name in masters:
            self.camera.conf_set(name, MANUAL[name])
        for name, value in values.items():
            if name not in MASTERS:
                self.camera.conf_set(name, value)
        for name in masters:
            self.camera.conf_set(name, values[name])

    # ---- utilities
    def utilities(self) -> tuple[Any, ...]:
        # WHY read-only offers no reset: it reopens and writes controls back. identify is a viewer's one ask for pixels.
        if self.read_only:
            return tuple(u for u in self.UTILITIES if u.name in ("check_comms", "identify"))
        return tuple(self.UTILITIES)

    def _reset(self) -> None:
        self.camera.close()
        self.camera = self._open()
        self._write_back(self._stored)

    def _identify(self) -> dict[str, Any]:
        if self.read_only:
            return self._start_snapshot()
        frame = self.read()
        return {"kind": self.kind, "stamp": float(frame.header.stamp), "width": int(frame.width),
                "height": int(frame.height), "mean_level": round(float(frame.data.mean()), 2)}

    @property
    def viewing(self) -> bool:
        job = self._snapshot_job
        return job is not None and job.is_alive()

    def _start_snapshot(self) -> dict[str, Any]:
        """identify on the read-only part: START the viewer stream (or keep it open) and answer at once; reads carry
        its newest frame.

        WHY not wait (2026-12-11, the watcher, live): a 1080p snapshot taken inside identify held the component's tick
        ("31 ticks skipped" on the PIXY's row). One stream at a time: an ask while it runs extends its window. A failed
        stream is the next identify's answer (raised, so the utility result says why)."""

        if self._snapshot_error is not None:
            why, self._snapshot_error = self._snapshot_error, None
            raise RuntimeError(why)
        self._view_until = time.monotonic() + VIEW_WINDOW_S
        if self.viewing:
            if not self._view_frames and time.monotonic() - self._snapshot_started > SNAPSHOT_TIMEOUT_S:
                raise RuntimeError(f"{self.name!r}: the snapshot has not answered for {SNAPSHOT_TIMEOUT_S:g} s")
        else:
            self._snapshot_started, self._view_frames = time.monotonic(), 0
            self._snapshot_job = threading.Thread(target=self._snapshot_in_background, name=f"{self.name} snapshot",
                                                  daemon=True)  # WHY daemon: a wedged uvcvideo call must not hold exit
            self._snapshot_job.start()
        last = self._snapshot
        values: dict[str, Any] = {"kind": self.kind, "pending": not self._view_frames, "viewer_window_s": VIEW_WINDOW_S}
        if last is not None:
            values |= {"stamp": float(last.header.stamp), "width": int(last.data.shape[1]),
                       "height": int(last.data.shape[0])}
        return values

    def _snapshot_in_background(self) -> None:
        try:
            camera = self._open_view()
            try:
                while True:
                    self._snapshot = self._view_frame(camera)
                    self._view_frames += 1
                    self._view_seq += 1
                    if time.monotonic() > self._view_until or self._closed:
                        break
            finally:
                camera.close()
        except Exception as error:  # noqa: BLE001  WHY: reported by the next identify, never lost in a thread
            self._snapshot_error = f"{type(error).__name__}: {error}"

    def _open_view(self) -> Any:
        """A separate camera with its stream open: no control written (the gimbal stays where it is). Refuses
        (RuntimeError) when another process holds the stream: a refusal, never a fight."""

        config = dataclasses.replace(self.config, controls={}, image_controls=None, warmup_frames=0)
        device_path = self.camera.device_path or self.config.device_path  # the node this part's control plane resolved
        camera = make_camera(dataclasses.replace(config, device_path=device_path), backend=self.backend, **self._twin_plugs)
        try:
            camera.open()
        except BaseException:
            camera.close()
            raise
        return camera

    def _view_frame(self, camera: Any) -> Image:
        """One frame of the viewer stream, stamped when it was read (epoch: the monotonic sample time moved over)."""

        frame = camera.read()
        image = msgs.image_from_frame(frame, frame_id=f"{self.name}_optical")
        taken = time.time() - (time.monotonic() - float(frame.sample_time_s))
        meta = {**image.header.meta, "taken_epoch": repr(taken)}
        return Image(data=image.data, encoding="bgr8", header=Header(stamp=taken, frame_id=image.header.frame_id, meta=meta))

    def _take_snapshot(self) -> Image:
        """One frame from a separate, short-lived stream (warm-up frames first): no control written, closed after."""

        config = dataclasses.replace(self.config, controls={}, image_controls=None, warmup_frames=SNAPSHOT_WARMUP_FRAMES)
        device_path = self.camera.device_path or self.config.device_path
        camera = make_camera(dataclasses.replace(config, device_path=device_path), backend=self.backend, **self._twin_plugs)
        try:
            camera.open()
            return self._view_frame(camera)
        finally:
            camera.close()

    def _close(self) -> None:
        self._view_until = 0.0
        job = self._snapshot_job
        if job is not None and job.is_alive():
            job.join(2.0)
        if self._camera is not None:
            self._camera.close()


__all__ = ["DEFAULT_CONFIG", "MANUAL", "ObsbotPart"]
