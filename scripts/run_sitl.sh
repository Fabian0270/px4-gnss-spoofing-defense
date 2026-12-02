#!/usr/bin/env bash
# Build (if needed) and start PX4 SITL with Gazebo (gz), including this repo's
# out-of-tree modules. Opens the pxh> shell in this terminal.
#
# Usage: scripts/run_sitl.sh [--headless] [--world NAME] [--model MODEL]
#   --headless     run Gazebo without its GUI (HEADLESS=1)
#   --world NAME   Gazebo world, e.g. default, windy (PX4_GZ_WORLD)
#   --model MODEL  PX4 gz target, default gz_x500
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/px4_env.sh"

MODEL="gz_x500"
while [ $# -gt 0 ]; do
	case "$1" in
		--headless) export HEADLESS=1; shift ;;
		--world)    export PX4_GZ_WORLD="$2"; shift 2 ;;
		--model)    MODEL="$2"; shift 2 ;;
		-h|--help)  sed -n '2,10p' "$0"; exit 0 ;;
		*) echo "[run_sitl] unknown option: $1" >&2; exit 1 ;;
	esac
done

"$REPO_ROOT/scripts/apply_patches.sh"

# Install the extra logged topics (config/logger_topics.txt) into the SITL rootfs.
# Done before every start, because a rebuild regenerates the rootfs etc/ folder.
# If the build dir doesn't exist yet, build first so the rootfs exists.
ROOTFS_ETC="$PX4_DIR/build/px4_sitl_default/etc"
if [ ! -d "$ROOTFS_ETC" ]; then
	make -C "$PX4_DIR" px4_sitl "${PX4_MAKE_ARGS[@]}"
fi
mkdir -p "$ROOTFS_ETC/logging"
cp "$REPO_ROOT/config/logger_topics.txt" "$ROOTFS_ETC/logging/logger_topics.txt"

exec make -C "$PX4_DIR" px4_sitl "$MODEL" "${PX4_MAKE_ARGS[@]}"
