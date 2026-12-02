#!/usr/bin/env bash
# Apply this repo's patches (patches/*.patch, in name order) to the PX4-Autopilot
# submodule. Safe to run repeatedly: only the patches not yet applied are applied.
#
# Usage: scripts/apply_patches.sh            apply all patches
#        scripts/apply_patches.sh --status   show how many patches are applied
#        scripts/apply_patches.sh --revert   remove all patches (reverse order)
#
# The patches form a stack: later patches may change lines earlier ones added,
# so "is patch N applied?" can only be answered for the stack as a whole. The
# script copies the touched files to a scratch folder and undoes the patches
# there from the top down; the number that undo cleanly is the number applied.
#
# The patches are the only sanctioned changes to PX4. To see what they change:
# git -C PX4-Autopilot diff
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/px4_env.sh"

mapfile -t PATCHES < <(find "$REPO_ROOT/patches" -maxdepth 1 -name '*.patch' | sort)
N=${#PATCHES[@]}
[ "$N" -gt 0 ] || { echo "[apply_patches] no patches"; exit 0; }

# Number of patches (from the bottom of the stack) currently applied to PX4_DIR.
count_applied() {
	local tmp files f k
	tmp="$(mktemp -d)"
	files=$(sed -n 's|^diff --git a/\([^ ]*\) b/.*|\1|p' "${PATCHES[@]}" | sort -u)
	for f in $files; do
		if [ -e "$PX4_DIR/$f" ]; then
			mkdir -p "$tmp/$(dirname "$f")"
			cp "$PX4_DIR/$f" "$tmp/$f"
		fi
	done
	k=0
	for (( i=N-1; i>=0; i-- )); do
		# Try to undo the top i+1 patches; the largest stack that undoes cleanly wins.
		rm -rf "$tmp.try"; cp -r "$tmp" "$tmp.try"
		local ok=true
		for (( j=i; j>=0; j-- )); do
			if ! (cd "$tmp.try" && git apply --reverse "${PATCHES[$j]}" 2>/dev/null); then ok=false; break; fi
		done
		if $ok; then k=$((i+1)); break; fi
	done
	rm -rf "$tmp" "$tmp.try"
	echo "$k"
}

APPLIED=$(count_applied)

case "${1:-}" in
--status)
	echo "[apply_patches] $APPLIED of $N patches applied"
	for (( i=0; i<N; i++ )); do
		[ $i -lt "$APPLIED" ] && s="applied" || s="not applied"
		echo "  $(basename "${PATCHES[$i]}"): $s"
	done
	;;
--revert)
	for (( i=APPLIED-1; i>=0; i-- )); do
		git -C "$PX4_DIR" apply --reverse "${PATCHES[$i]}"
		echo "[apply_patches] reverted  $(basename "${PATCHES[$i]}")"
	done
	[ "$APPLIED" -gt 0 ] || echo "[apply_patches] nothing to revert"
	;;
"")
	for (( i=0; i<N; i++ )); do
		name="$(basename "${PATCHES[$i]}")"
		if [ $i -lt "$APPLIED" ]; then
			echo "[apply_patches] already applied  $name"
		elif git -C "$PX4_DIR" apply --check "${PATCHES[$i]}" 2>/dev/null; then
			git -C "$PX4_DIR" apply "${PATCHES[$i]}"
			echo "[apply_patches] applied  $name"
		else
			echo "[apply_patches] ERROR: $name does not apply cleanly to $(git -C "$PX4_DIR" describe --tags --always)" \
				"with $i earlier patch(es) applied." >&2
			echo "  Details: git -C PX4-Autopilot apply --check -v ${PATCHES[$i]}" >&2
			exit 1
		fi
	done
	;;
*)
	echo "usage: $0 [--status|--revert]" >&2; exit 2 ;;
esac
