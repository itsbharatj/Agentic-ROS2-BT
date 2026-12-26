#!/usr/bin/env bash
# The RoboStack build of gz_ros2_control needs libabseil 20260526; the yam env resolves to a newer one.
# Installs the old library in its own prefix (<repo>/.deps/abseil). The yam env is not changed.
# sim.launch.py adds it to the library path of the Gazebo process only.
set -e
root="$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)"
mm="${MICROMAMBA:-/root/micromamba/micromamba}"
prefix="${YAM_ABSEIL_PREFIX:-$root/.deps/abseil}"
[ -e "$prefix/lib/libabsl_log_internal_check_op.so.2605.0.0" ] && { echo "already there: $prefix"; exit 0; }
"$mm" create -y -p "$prefix" -c conda-forge --override-channels --no-deps "libabseil=20260526"
echo "installed: $prefix"
