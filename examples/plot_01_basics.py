"""
01 · The twin answers like the camera
=====================================

Open the OBSBOT's twin, aim it in degrees, and set V4L2 controls: the twin clamps, steps and refuses exactly as the
real camera's uvcvideo driver does. Swap ``backend="twin"`` for ``"real"`` to run the same lines on the camera.
"""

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
camera.close()
