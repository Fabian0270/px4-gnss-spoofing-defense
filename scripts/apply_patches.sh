#!/usr/bin/env bash
# Apply this repo's patches (patches/*.patch, in name order) to the PX4-Autopilot
# submodule. Safe to run repeatedly: patches that are already applied are skipped.
#
# Usage: scripts/apply_patches.sh            apply all patches
#        scripts/apply_patches.sh --revert   remove all patches (reverse order)
#
# The patches are the only sanctioned changes to PX4. To see exactly what they
# change: git -C PX4-Autopilot diff
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/px4_env.sh"

mapfile -t PATCHES < <(find "$REPO_ROOT/patches" -maxdepth 1 -name '*.patch' | sort)
[ ${#PATCHES[@]} -gt 0 ] || { echo "[apply_patches] no patches"; exit 0; }

revert=false
[ "${1:-}" = "--revert" ] && revert=true

if $revert; then
	for (( i=${#PATCHES[@]}-1; i>=0; i-- )); do
		p="${PATCHES[$i]}"; name="$(basename "$p")"
		if git -C "$PX4_DIR" apply --reverse --check "$p" 2>/dev/null; then
			git -C "$PX4_DIR" apply --reverse "$p"
			echo "[apply_patches] reverted  $name"
		else
			echo "[apply_patches] not applied, skipping  $name"
		fi
	done
	exit 0
fi

for p in "${PATCHES[@]}"; do
	name="$(basename "$p")"
	if git -C "$PX4_DIR" apply --reverse --check "$p" 2>/dev/null; then
		echo "[apply_patches] already applied  $name"
	elif git -C "$PX4_DIR" apply --check "$p" 2>/dev/null; then
		git -C "$PX4_DIR" apply "$p"
		echo "[apply_patches] applied  $name"
	else
		echo "[apply_patches] ERROR: $name does not apply cleanly to $(git -C "$PX4_DIR" describe --tags --always)." >&2
		echo "  Details: git -C PX4-Autopilot apply --check -v $p" >&2
		exit 1
	fi
done
