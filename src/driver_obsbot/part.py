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

``read_only=True`` is the plug-in owner's camera (driver_obsbot_owner, robot_drivers PEP 0006): it opens the V4L2
control plane for the pose (``open_controls``: no image controls written), and its stream is a separate camera object
that writes nothing either (below); ``read()`` reads the pose the gimbal holds (pan, tilt, zoom: control reads, which
raise when the camera stopped answering) with the newest frame, ``configure`` and every utility but ``check_comms`` and
``identify`` are refused, and nothing is ever written to the device.

**The stream runs while the deployment runs** (driver_obsbot PEP 0006, which supersedes PEP 0005's "idle unless a viewer
asks" and its viewer window): the first ``read`` starts a background thread that opens a SEPARATE camera object's MJPG
stream with no controls applied (``controls={}``, ``image_controls=None``: nothing written, the gimbal untouched) and
keeps it open until ``close``, reading the camera's own JPEG buffers (``read_encoded``: no decode on the way).
``compressed()`` hands back the newest as a robot_msgs CompressedImage (what robot_components' ``compressed`` port
publishes, stamped with the capture time in epoch seconds); ``read()`` is the newest frame decoded (``cv2.imdecode``,
once per new frame, in a decoder thread off the tick), ``meta["stream"] = "streaming"``, the pose the gimbal holds in
``ptz.*``. Before the first frame a read is the idle, pixel-less Image. A stream another process holds is a refusal,
never a fight: the thread tries the open again every ``STREAM_RETRY_S`` and ``identify`` answers why. WHY (Zach, 2026-12-11: "we're expecting it to be able to show the
state and achieve Foxglove level latency"): a viewer window paid a stream open and a cold start on every page view.
``identify`` answers at once from the running stream (it opens nothing new).
"""

from __future__ import annotations

import dataclasses
import threading
import time
from typing import Any

from robot_drivers import camera as camera_contract
from robot_models.interfaces.base import PartBase
from robot_msgs.sensor import CameraInfo, CameraConfig, CompressedImage, Image
from robot_msgs.std import Header

from . import msgs
from .config import BACKEND_ALIASES, ObsbotConfig, make_camera
from .controls import BY_NAME, MASTERS, PTZ_CONTROLS, TINY_4K, kernel_write_value
from .optics import pinhole_model, zoomed

#: The part's default camera: no mount turn and no re-baselining of a live picture on open (as obsbot_node opens it).
DEFAULT_CONFIG = ObsbotConfig(mount=None, image_controls=None, warmup_frames=0)
#: Each automatic master's manual value (the value under which the controls it governs are writable).
MANUAL: dict[str, int] = {spec.master: spec.master_manual for spec in TINY_4K if spec.master is not None}
#: A stream that would not open (another process holds it) or stopped is tried again after this long: never a fight.
STREAM_RETRY_S = 2.0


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
        # read-only: the stream, read in a background thread for the part's life (module docstring)
        self._stream_job: threading.Thread | None = None
        self._stream_stop = threading.Event()
        self._newest: tuple[int, CompressedImage] | None = None  # (frame number, the camera's own frame), swapped whole
        self._decoded: tuple[int, Image] | None = None  # the newest frame's pixels, decoded once (the decoder thread)
        self._decode_job: threading.Thread | None = None
        self._frame_ready = threading.Event()
        self._stream_error: str | None = None  # why the stream is not running (open refused, stopped); identify says it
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
            self._ensure_stream()
            decoded = self._decoded
            if decoded is None:
                if self._stream_error is not None:
                    return idle.replace(header=idle.header.replace(meta={**idle.header.meta,
                                                                         "stream_error": self._stream_error}))
                return idle
            pixels = decoded[1]
            meta = {**pixels.header.meta, **{key: value for key, value in idle.header.meta.items()
                                             if key.startswith("ptz.")}}
            if self._stream_error is not None:  # the stream stopped after this frame: it is getting old, say why
                meta["stream_error"] = self._stream_error
            return pixels.replace(header=pixels.header.replace(meta=meta))
        return msgs.image_from_frame(self.camera.read(with_pose=True), frame_id=f"{self.name}_optical")

    def compressed(self) -> CompressedImage | None:
        """The camera's newest frame as it sent it (a JPEG), stamped with its capture time (epoch s); None before the
        first frame, and on a writer part (it reads pixels synchronously). What robot_components' CameraComponent
        publishes on its ``compressed`` port (robot_components PEP 0008)."""

        if not self.read_only:
            return None
        self._ensure_stream()
        newest = self._newest
        return None if newest is None else newest[1]

    def _decode(self, newest: tuple[int, CompressedImage]) -> None:
        """The frame decoded to bgr8 (``cv2.imdecode``), kept for reads; a later read re-stamps it, no copy."""

        frame = newest[1]
        image = frame.decode("bgr8")
        image = image.replace(header=Header(stamp=frame.header.stamp, frame_id=frame.header.frame_id,
                                            meta={"stream": "streaming", "clock": "epoch", "pixel_format": "MJPG",
                                                  "frame_seq": str(newest[0]), "compressed_bytes": str(frame.data.size),
                                                  **frame.header.meta}))
        self._decoded = (newest[0], image)

    # ---- the stream (read-only part): one background reader for the part's life
    @property
    def streaming(self) -> bool:
        """The background stream thread is running (opening, reading, or waiting to retry a refused open)."""

        job = self._stream_job
        return job is not None and job.is_alive()

    def _ensure_stream(self) -> None:
        if self.streaming or self._closed:
            return
        device_path = self.camera.device_path or self.config.device_path  # resolved here, on the caller's thread
        self._stream_stop.clear()
        self._stream_job = threading.Thread(target=self._stream_in_background, args=(device_path,),
                                            name=f"{self.name} stream", daemon=True)  # WHY daemon: a wedged uvcvideo
        self._stream_job.start()                                                   # call must not hold exit
        # WHY a decoder thread of its own: a 1080p decode took 20-40 ms at load 60 (2026-12-11), more than a 50 Hz tick
        # and close to a frame period; here it never delays a tick or the next read, and decodes the NEWEST frame once
        # (frames that arrive while it works are skipped, never queued). cv2.imdecode releases the GIL.
        if self._decode_job is None or not self._decode_job.is_alive():
            self._decode_job = threading.Thread(target=self._decode_in_background, name=f"{self.name} decode",
                                                daemon=True)
            self._decode_job.start()

    def _decode_in_background(self) -> None:
        while not self._stream_stop.is_set():
            self._frame_ready.wait(0.5)
            self._frame_ready.clear()
            newest, decoded = self._newest, self._decoded
            if newest is None or (decoded is not None and decoded[0] == newest[0]):
                continue
            try:
                self._decode(newest)
            except Exception as error:  # noqa: BLE001  WHY: a frame that does not decode is said, the next one tried
                self._stream_error = f"decode: {type(error).__name__}: {error}"

    def _stream_in_background(self, device_path: Any) -> None:
        frame_id = f"{self.name}_optical"
        number = 0
        while not self._stream_stop.is_set():
            camera = None
            try:
                camera = self._open_stream(device_path)
                while not self._stream_stop.is_set():
                    encoded = camera.read_encoded()
                    # epoch: the monotonic capture time moved over (robot_msgs stamps are epoch seconds)
                    taken = time.time() - (time.monotonic() - float(encoded.sample_time_s))
                    number += 1
                    self._newest = (number, CompressedImage(data=encoded.data, format=encoded.format,
                                                            header=Header(stamp=taken, frame_id=frame_id)))
                    self._frame_ready.set()
                    self._stream_error = None
            except Exception as error:  # noqa: BLE001  WHY: said by reads and identify, never lost in a thread
                self._stream_error = f"{type(error).__name__}: {error}"
            finally:
                if camera is not None:
                    camera.close()
            self._stream_stop.wait(STREAM_RETRY_S)

    def _open_stream(self, device_path: Any) -> Any:
        """A separate camera with its stream open: no control written (the gimbal stays where it is). Refuses
        (RuntimeError) when another process holds the stream: a refusal, never a fight."""

        config = dataclasses.replace(self.config, controls={}, image_controls=None, warmup_frames=0,
                                     device_path=device_path)
        camera = make_camera(config, backend=self.backend, **self._twin_plugs)
        try:
            camera.open()
        except BaseException:
            camera.close()
            raise
        return camera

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
            return self._stream_answer()
        frame = self.read()
        return {"kind": self.kind, "stamp": float(frame.header.stamp), "width": int(frame.width),
                "height": int(frame.height), "mean_level": round(float(frame.data.mean()), 2)}

    def _stream_answer(self) -> dict[str, Any]:
        """identify on the read-only part: what the running stream holds, at once (no new stream, no wait). A stream
        that never gave a frame because the open was refused raises its reason, so the utility result says why."""

        self._ensure_stream()
        newest = self._newest
        if newest is None and self._stream_error is not None:
            raise RuntimeError(self._stream_error)
        values: dict[str, Any] = {"kind": self.kind, "pending": newest is None, "streaming": self.streaming}
        if newest is not None:
            number, frame = newest
            values |= {"stamp": float(frame.header.stamp), "frame_seq": number, "format": frame.format,
                       "compressed_bytes": int(frame.data.size)}
            decoded = self._decoded
            if decoded is not None:
                values |= {"width": int(decoded[1].data.shape[1]), "height": int(decoded[1].data.shape[0])}
        if self._stream_error is not None:
            values["stream_error"] = self._stream_error
        return values

    def _close(self) -> None:
        self._stream_stop.set()
        self._frame_ready.set()
        for job in (self._stream_job, self._decode_job):
            if job is not None and job.is_alive():
                job.join(2.0)
        if self._camera is not None:
            self._camera.close()


__all__ = ["DEFAULT_CONFIG", "MANUAL", "ObsbotPart"]
