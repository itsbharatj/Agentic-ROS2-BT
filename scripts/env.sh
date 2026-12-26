# source this. Activates the ROS 2 Jazzy conda env and a virtual display for Gazebo's camera.
export MAMBA_ROOT_PREFIX=${MAMBA_ROOT_PREFIX:-/root/micromamba}
MM=${MICROMAMBA:-/root/micromamba/micromamba}
eval "$($MM shell hook -s bash)"; micromamba activate ${YAM_ENV:-yam}
export DISPLAY=${DISPLAY:-:99} LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=offscreen
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
pgrep -x Xvfb >/dev/null || { Xvfb :99 -screen 0 1280x1024x24 +extension GLX >/dev/null 2>&1 & sleep 1; }
_R="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; [ -f "$_R/install/setup.bash" ] && source "$_R/install/setup.bash"; true
