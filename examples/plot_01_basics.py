"""
01 · The twin answers like the camera
=====================================

Open the OBSBOT's twin, aim it in degrees, and set V4L2 controls: the twin clamps, steps and refuses exactly as the
real camera's uvcvideo driver does. Swap ``backend="twin"`` for ``"real"`` to run the same lines on the camera.

The figure asks the gimbal for a sweep of angles and plots where it ends up: pan clamps at its +-130 deg travel, and
tilt lands on the firmware's 2 deg steps.
"""

import matplotlib.pyplot as plt
import numpy as np

from driver_obsbot import ObsbotConfig, V4l2ControlError, make_camera

camera = make_camera(ObsbotConfig(mount=None), backend="twin")
camera.open_controls()

print("aim:", camera.move_to(pan_deg=33.4, tilt_deg=-11, zoom=250))
print("brightness 140 ->", camera.conf_set("brightness", 140))
camera.conf_set("white_balance_automatic", 0)
print("white balance 4300 K ->", camera.conf_set("white_balance_temperature_k", 4300))
try:
    camera.conf_set("auto_exposure", 2)
except V4l2ControlError as refused:
    print("auto_exposure 2 refused:", refused)

# %%
# Ask for an angle, see what the camera holds
# -------------------------------------------
# ``move_to`` returns the pose the device reports back after its clamping and stepping.
pan_asked = np.linspace(-170.0, 170.0, 69)
pan_held = [camera.move_to(pan_deg=float(pan), tilt_deg=0.0, zoom=100).pan_deg for pan in pan_asked]
tilt_asked = np.linspace(-7.0, 7.0, 57)
tilt_held = [camera.move_to(pan_deg=0.0, tilt_deg=float(tilt), zoom=100).tilt_deg for tilt in tilt_asked]
limits = camera.limits
camera.close()

plt.rcParams.update({"font.size": 12})
figure, (pan_axes, tilt_axes) = plt.subplots(1, 2, figsize=(6.4, 4), constrained_layout=True)
pan_axes.plot(pan_asked, pan_asked, "--", color="0.6", label="asked")
pan_axes.plot(pan_asked, pan_held, color="C0", linewidth=2.5, label="held")
pan_axes.axhspan(limits.pan_max_deg, 180, color="C3", alpha=0.12)
pan_axes.axhspan(-180, limits.pan_min_deg, color="C3", alpha=0.12)
pan_axes.set(xlabel="pan asked (deg)", ylabel="pan held (deg)", title=f"pan clamps at ±{limits.pan_max_deg:.0f}°",
             ylim=(-180, 180))
pan_axes.legend(loc="upper left", fontsize=11)
tilt_axes.plot(tilt_asked, tilt_asked, "--", color="0.6")
tilt_axes.step(tilt_asked, tilt_held, where="mid", color="C1", linewidth=2.5)
tilt_axes.set(xlabel="tilt asked (deg)", ylabel="tilt held (deg)", title=f"tilt steps by {limits.tilt_step_deg:.0f}°")
for axes in (pan_axes, tilt_axes):
    axes.grid(alpha=0.3)
figure.suptitle("The twin holds what the camera would", fontsize=14)
plt.show()
