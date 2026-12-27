"""drone-nn: a neural network that learns to fly a Crazyflie in MuJoCo."""

import os

# Headless rendering for the preview. MuJoCo reads this when it is first imported,
# so it is set here, before any drone_nn module imports mujoco. MuJoCo opens the GPU
# through EGL's device platform explicitly, so the desktop's EGL_PLATFORM=wayland
# does not affect it, and Qt keeps using Wayland.
os.environ.setdefault("MUJOCO_GL", "egl")
