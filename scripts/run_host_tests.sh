#!/usr/bin/env bash
# Build and run the host unit tests (plain g++, no PX4 build needed).
# Applies the PX4 patches first, because some tested code lives in them.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/px4_env.sh"
"$REPO_ROOT/scripts/apply_patches.sh" > /dev/null

OUT="$REPO_ROOT/build/host_tests"
mkdir -p "$OUT"

g++ -std=c++17 -Wall -Wextra -Werror -O1 \
	-I "$PX4_DIR/src/modules/simulation/gz_bridge" \
	"$REPO_ROOT/tests/test_gnss_spoofer.cpp" -o "$OUT/test_gnss_spoofer"
"$OUT/test_gnss_spoofer"
