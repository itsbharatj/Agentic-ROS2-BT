# source this. ROS environment plus the LIBERO-Pro 2.0 simulator in .deps/libero_pro (see src/libero_bridge/README.md).
_P="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$_P/scripts/env.sh"
export LIBERO_ROOT=$_P/.deps/libero_pro/simulator LIBERO_CONFIG_PATH=$_P/.deps/libero_pro/cfg LIBERO_PRO_BDDL=$_P/.deps/libero_pro/bddl_libero_object
export LIBERO_PYTHON=${LIBERO_PRO_PYTHON:-${MAMBA_ROOT_PREFIX:-/root/micromamba}/envs/libero-pro/bin/python}
export MUJOCO_GL=glx LP_NUM_THREADS=${LP_NUM_THREADS:-4} OMP_NUM_THREADS=1 ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-31}
