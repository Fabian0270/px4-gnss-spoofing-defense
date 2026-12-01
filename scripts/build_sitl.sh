#!/usr/bin/env bash
# Build PX4 SITL (px4_sitl_default) together with this repo's out-of-tree modules.
#
# Usage: scripts/build_sitl.sh [extra make args...]
#
# PX4's Makefile reconfigures CMake whenever the arguments change, so it is
# safe to run this on an existing build directory. Settings: scripts/px4_env.sh
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/px4_env.sh"

make -C "$PX4_DIR" px4_sitl "${PX4_MAKE_ARGS[@]}" "$@"
