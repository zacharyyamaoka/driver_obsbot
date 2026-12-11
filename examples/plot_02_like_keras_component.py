"""
02 · The OBSBOT as a like_keras component (rung D3)
====================================================

like_keras wraps any robot_models part as a component of its contract's class (``robot_components.hardware.part_component``):
its ports are the CAMERA_RGB outside's surfaces, ``read`` (robot_msgs Image), ``settings`` and ``configure``
(CameraSettings), ``diagnostics`` and the utilities. The component holds no camera logic: every value on a port is the
part's own answer. Here the part is :class:`driver_obsbot.part.ObsbotPart` over the firmware twin; ``backend="real"``
runs the same lines on the camera.

First one component on its own (``update`` is one step), then the same part wired into a System beside a tuner that
changes the exposure through the ``configure`` port and reads the settings back, run by a like_keras Deployment.
The figure shows the frames at each exposure: auto, the 2 ms set through ``configure`` by hand, and the 20 ms the tuner
set inside the Deployment, with their mean levels.
"""

import like_keras as lk
import matplotlib.pyplot as plt
from robot_components.hardware import part_component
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
first_frame = out.read
print("read:", out.read.encoding, f"{out.read.width}x{out.read.height}", "mean level", round(float(out.read.data.mean()), 1))
print("settings: auto_exposure", out.settings.auto_exposure)

out = component.update(configure=CameraSettings(auto_exposure=False, exposure_time=0.002))
print("configured: auto_exposure", out.settings.auto_exposure, "exposure_time", round(out.settings.exposure_time, 6))
out = component.update()
configured_frame = out.read
print("read after: mean level", round(float(out.read.data.mean()), 1), "(half the exposure, half the light)")
camera.close()


# %%
# Wired in a System: a tuner changes the exposure through the configure port
# --------------------------------------------------------------------------
class Tuner(lk.Component):
    """Once it has read the settings, asks for manual exposure at 20 ms, and keeps every settings value it reads back."""

    settings = lk.In(CameraSettings, fresh=True)
    configure = lk.Out(CameraSettings)

    def activate(self):
        self.seen, self.sent = [], False

    def forward(self, settings):
        if settings is not None:
            self.seen.append(settings)
        # WHY wait for the first settings: it is the "before" reading; asking earlier raced the camera's first step
        # under load, and the tuner then only ever saw the settings after its own change.
        if self.sent or not self.seen:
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
tuned_frame = camera.read()  # the part's own read, after the tuner's 20 ms
camera.close()

final = tuner.seen[-1]
print("tuner saw", len(tuner.seen), "settings; the last: auto_exposure", final.auto_exposure,
      "exposure_time", round(final.exposure_time, 6))


# %%
# What the ports carried
# ----------------------
def bgr_to_rgb(image):
    return image.data[..., ::-1]  # robot_msgs Image, bgr8: (height, width, 3)


plt.rcParams.update({"font.size": 12})
frames = [(first_frame, "auto exposure"), (configured_frame, "2 ms, by hand"), (tuned_frame, "20 ms, by the tuner")]
figure, axes_grid = plt.subplots(2, 2, figsize=(6.4, 4), constrained_layout=True)
for axes, (frame, label) in zip(axes_grid.flat, frames):
    axes.imshow(bgr_to_rgb(frame))
    axes.set_title(label, fontsize=12)
    axes.set_xlabel("x (px)", fontsize=11)
    axes.set_ylabel("y (px)", fontsize=11)
    axes.tick_params(labelsize=9)
levels = axes_grid[1, 1]
levels.bar([label.split(",")[0].replace(" exposure", "") for _, label in frames],
           [float(frame.data.mean()) for frame, _ in frames], color=["0.55", "C0", "C1"])
levels.axhline(255, color="C3", linestyle="--", linewidth=1)
levels.set(ylabel="mean level", ylim=(0, 270), title="brightness (255 = white)")
levels.title.set_fontsize(12)
levels.grid(axis="y", alpha=0.3)
plt.show()
