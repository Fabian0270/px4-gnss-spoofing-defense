#!/usr/bin/env bash
# Session 1 manual test: hover in SITL, run one spoofing attack, save the log.
#
# Usage: scripts/spoof_hover_test.sh <name> <mode 0=naive|1=consistent> <rate m/s> <ramp s> [dir deg] [attack s]
# Example: scripts/spoof_hover_test.sh consistent_0p5_r30 1 0.5 30 0 90
# Optional: SITL_WORLD=<gz world> to fly in another world (default: default)
#
# Sequence: start SITL headless + stand-in GCS -> take off to 10 m -> hover 20 s
# -> enable the attack (SPF_EN=1) for <attack s> seconds -> stop SITL.
# The ULog is copied to logs/session1/<name>.ulg (logs/ is git-ignored).
# This is a quick manual tool; the full scenario runner comes in Session 2.
set -uo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/px4_env.sh"

NAME="$1"; MODE="$2"; RATE="$3"; RAMP="$4"; DIR="${5:-0}"; ATTACK_S="${6:-90}"
BIN="$PX4_DIR/build/px4_sitl_default/bin"
LOGDIR="$REPO_ROOT/logs/session1"
mkdir -p "$LOGDIR"
CONSOLE="$LOGDIR/$NAME.console.txt"
px4cmd() { "$BIN/px4-$1" "${@:2}" > /dev/null 2>&1; }

stop_sitl() {
	kill -INT $(pgrep -x px4) 2>/dev/null; sleep 4
	for p in $(pgrep -f "^gz sim"); do kill "$p" 2>/dev/null; done
	[ -n "${GCS_PID:-}" ] && kill "$GCS_PID" 2>/dev/null
	[ -n "${SITL_PID:-}" ] && { pkill -x sleep -P "$SITL_PID" 2>/dev/null; kill "$SITL_PID" 2>/dev/null; }
	sleep 1
}
trap stop_sitl EXIT

if pgrep -x px4 > /dev/null; then echo "[spoof_test] PX4 already running, stop it first" >&2; exit 1; fi

# Keep stdin open so the pxh> shell doesn't exit
( sleep 3600 | "$REPO_ROOT/scripts/run_sitl.sh" --headless ${SITL_WORLD:+--world "$SITL_WORLD"} > "$CONSOLE" 2>&1 ) &
SITL_PID=$!
for _ in $(seq 1 180); do grep -q "Startup script returned successfully" "$CONSOLE" 2>/dev/null && break; sleep 1; done
grep -q "Startup script returned successfully" "$CONSOLE" || { echo "[spoof_test] SITL did not start"; exit 1; }

python3 "$REPO_ROOT/scripts/fake_gcs.py" 900 > /dev/null 2>&1 &
GCS_PID=$!
for _ in $(seq 1 60); do grep -q "Ready for takeoff" "$CONSOLE" && break; sleep 1; done
grep -q "Ready for takeoff" "$CONSOLE" || { echo "[spoof_test] not ready for takeoff"; exit 1; }

LOG=$(grep -o "\./log/[^ ]*\.ulg" "$CONSOLE" | head -1)

px4cmd param set MIS_TAKEOFF_ALT 10
px4cmd param set SPF_MODE "$MODE"
px4cmd param set SPF_RATE "$RATE"
px4cmd param set SPF_RAMP "$RAMP"
px4cmd param set SPF_DIR "$DIR"
px4cmd param set SPF_DELAY 0
px4cmd commander takeoff
sleep 30   # climb + 20 s settled hover

echo "[spoof_test] $NAME: attack on (mode=$MODE rate=$RATE m/s ramp=$RAMP s dir=$DIR deg) for $ATTACK_S s"
px4cmd param set SPF_EN 1
sleep "$ATTACK_S"
px4cmd param set SPF_EN 0
sleep 3

stop_sitl
trap - EXIT
cp "$PX4_DIR/build/px4_sitl_default/rootfs/$LOG" "$LOGDIR/$NAME.ulg"
echo "[spoof_test] log: logs/session1/$NAME.ulg"
