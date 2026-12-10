"""
02 · The OBSBOT as a like_keras component (rung D3)
====================================================

like_keras wraps any robot_models part as a component of its contract's class (``like_keras.part.part_component``):
its ports are the CAMERA_RGB outside's surfaces, ``read`` (robot_msgs Image), ``settings`` and ``configure``
(CameraSettings), ``diagnostics`` and the utilities. The component holds no camera logic: every value on a port is the
part's own answer. Here the part is :class:`driver_obsbot.part.ObsbotPart` over the firmware twin; ``backend="real"``
runs the same lines on the camera.

First one component on its own (``update`` is one step), then the same part wired into a System beside a tuner that
changes the exposure through the ``configure`` port and reads the settings back, run by a like_keras Deployment.
"""

import like_keras as lk
from like_keras.part import part_component
from robot_msgs.sensor import CameraSettings

from driver_obsbot import ObsbotConfig
from driver_obsbot.part import ObsbotPart

CONFIG = ObsbotConfig(device_path="twin:d3", width=320, height=180, rate_hz=60.0, mount=None, image_controls=None,
                      warmup_frames=0)

# %%
# One component, one step at a time
# ---------------------------------
camera = ObsbotPart("obsbot", config=CONFIG)
component = part_component(camera)
print(type(component).__name__, "ports:", sorted(type(component)._lk_ports))

out = component.update()
print("read:", out.read.encoding, f"{out.read.width}x{out.read.height}", "mean level", round(float(out.read.data.mean()), 1))
print("settings: auto_exposure", out.settings.auto_exposure)

out = component.update(configure=CameraSettings(auto_exposure=False, exposure_time=0.002))
print("configured: auto_exposure", out.settings.auto_exposure, "exposure_time", round(out.settings.exposure_time, 6))
out = component.update()
print("read after: mean level", round(float(out.read.data.mean()), 1), "(half the exposure, half the light)")
camera.close()


# %%
# Wired in a System: a tuner changes the exposure through the configure port
# --------------------------------------------------------------------------
class Tuner(lk.Component):
    """Asks for manual exposure at 20 ms once and keeps every settings value it reads back."""

    settings = lk.In(CameraSettings, fresh=True)
    configure = lk.Out(CameraSettings)

    def activate(self):
        self.seen, self.sent = [], False

    def forward(self, settings):
        if settings is not None:
            self.seen.append(settings)
        if self.sent:
            return None
        self.sent = True
        return CameraSettings(auto_exposure=False, exposure_time=0.02)


camera = ObsbotPart("obsbot", config=CONFIG)
with lk.System("d3_cell") as cell:
    tuner = Tuner()
    obsbot = part_component(camera)
    camera_out = obsbot(configure=tuner.configure)
    tuner(settings=camera_out.settings)
deployment = lk.Deployment(cell)
deployment.place(cell.tuner, hz=50)
deployment.place(obsbot, hz=30)
deployment.start(until=1.0)
deployment.stop()
camera.close()

final = tuner.seen[-1]
print("tuner saw", len(tuner.seen), "settings; the last: auto_exposure", final.auto_exposure,
      "exposure_time", round(final.exposure_time, 6))
