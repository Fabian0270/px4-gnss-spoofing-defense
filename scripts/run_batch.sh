#!/usr/bin/env bash
# Run a batch of scenarios headless, one fresh SITL per scenario, and save each log.
#
# Usage: scripts/run_batch.sh <batch.json> [--speed-factor N] [--out DIR] [--only NAME ...]
#   --speed-factor N  simulation speed (PX4_SIM_SPEED_FACTOR), default 1
#   --out DIR         output folder, default datasets/<batch name>
#   --only NAME ...   run only these scenarios
#
# Per scenario: clean SITL state (parameters, mission storage) -> world with the
# scenario's wind -> Gazebo server -> PX4 (daemon, scenario parameters via
# PX4_PARAM_* env vars) -> scenario_runner flies it -> stop everything ->
# <out>/<name>.ulg + <name>.result.json + <name>.console.txt.
# Scenarios whose .ulg already exists are skipped, so an interrupted batch resumes.
set -uo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/px4_env.sh"

BATCH="$(readlink -f "$1")"; shift
SPEED=1
OUT=""
ONLY=()
while [ $# -gt 0 ]; do
	case "$1" in
		--speed-factor) SPEED="$2"; shift 2 ;;
		--out) OUT="$2"; shift 2 ;;
		--only) shift; while [ $# -gt 0 ] && [[ "$1" != --* ]]; do ONLY+=("$1"); shift; done ;;
		*) echo "[run_batch] unknown option $1" >&2; exit 2 ;;
	esac
done

BUILD="$PX4_DIR/build/px4_sitl_default"
ROOTFS="$BUILD/rootfs"
RUNNER="$REPO_ROOT/build/scenarios/scenario_runner"

# --- build what's needed (patches, PX4 SITL, scenario runner) --------------------
"$REPO_ROOT/scripts/build_sitl.sh" > /dev/null || { echo "[run_batch] PX4 build failed (run scripts/build_sitl.sh)" >&2; exit 1; }
cmake -S "$REPO_ROOT/scenarios" -B "$REPO_ROOT/build/scenarios" -DCMAKE_BUILD_TYPE=RelWithDebInfo > /dev/null && \
	cmake --build "$REPO_ROOT/build/scenarios" -j 8 > /dev/null || { echo "[run_batch] scenario_runner build failed" >&2; exit 1; }

BATCH_NAME=$(python3 -c "import json,sys; print(json.load(open(sys.argv[1])).get('batch','batch'))" "$BATCH")
OUT="${OUT:-$REPO_ROOT/datasets/$BATCH_NAME}"
mkdir -p "$OUT/worlds"
cp "$BATCH" "$OUT/batch.json"

# Provenance: exactly which code and settings produced this dataset
{
	echo "started: $(date -Iseconds)"
	echo "speed_factor: $SPEED"
	echo "repo_commit: $(git -C "$REPO_ROOT" rev-parse HEAD)$(git -C "$REPO_ROOT" diff --quiet -- . ':!PX4-Autopilot' || echo ' (+ uncommitted changes)')"
	echo "px4: $(git -C "$PX4_DIR" describe --tags --always)"
	echo "patches: $("$REPO_ROOT/scripts/apply_patches.sh" --status | head -1)"
	for p in "$REPO_ROOT"/patches/*.patch; do echo "  $(sha256sum "$p" | cut -c1-16)  $(basename "$p")"; done
	echo "batch_sha256: $(sha256sum "$BATCH" | cut -c1-16)"
	echo "host: $(uname -sr), $(nproc) cores"
} >> "$OUT/provenance.txt"
mapfile -t NAMES < <("$RUNNER" "$BATCH" --list)
[ ${#ONLY[@]} -gt 0 ] && NAMES=("${ONLY[@]}")

PX4_PID=""; GZ_PID=""
stop_sim() {
	if [ -n "$PX4_PID" ] && kill -0 "$PX4_PID" 2>/dev/null; then
		kill -INT "$PX4_PID" 2>/dev/null
		for _ in $(seq 1 50); do kill -0 "$PX4_PID" 2>/dev/null || break; sleep 0.2; done
		kill -9 "$PX4_PID" 2>/dev/null
	fi
	for p in $(pgrep -f "^gz sim"); do kill "$p" 2>/dev/null; done
	for _ in $(seq 1 50); do pgrep -f "^gz sim" > /dev/null || break; sleep 0.2; done
	for p in $(pgrep -f "^gz sim"); do kill -9 "$p" 2>/dev/null; done
	PX4_PID=""; GZ_PID=""
}
trap 'stop_sim; exit 130' INT TERM

if pgrep -x px4 > /dev/null || pgrep -f "^gz sim" > /dev/null; then
	echo "[run_batch] PX4 or Gazebo already running; stop them first" >&2; exit 1
fi

# Logger topic list (same as scripts/run_sitl.sh)
mkdir -p "$BUILD/etc/logging"
cp "$REPO_ROOT/config/logger_topics.txt" "$BUILD/etc/logging/logger_topics.txt"

n_ok=0; n_fail=0; n_skip=0
batch_start=$(date +%s)
echo "[run_batch] $BATCH_NAME: ${#NAMES[@]} scenarios, speed factor $SPEED -> $OUT"

for NAME in "${NAMES[@]}"; do
	if [ -f "$OUT/$NAME.ulg" ]; then n_skip=$((n_skip + 1)); continue; fi
	t_start=$(date +%s)
	CONSOLE="$OUT/$NAME.console.txt"

	# Per-scenario settings: wind + PX4 parameters (from the batch file, via the runner)
	ENV_LINES=$("$RUNNER" "$BATCH" "$NAME" --print-env) || { echo "[run_batch] $NAME: bad scenario" >&2; n_fail=$((n_fail + 1)); continue; }
	WIND_EAST=$(sed -n 's/^WIND_EAST_M_S=//p' <<< "$ENV_LINES")
	WIND_NORTH=$(sed -n 's/^WIND_NORTH_M_S=//p' <<< "$ENV_LINES")
	mapfile -t PX4_PARAMS < <(grep '^PX4_PARAM_' <<< "$ENV_LINES")
	DURATION=$(python3 -c "import json,sys
b=json.load(open(sys.argv[1])); s=next(x for x in b['scenarios'] if x['name']==sys.argv[2])
print(s.get('flight_duration_s', b.get('defaults',{}).get('flight_duration_s',240)))" "$BATCH" "$NAME")

	# Clean SITL state: no parameters or missions carried over from earlier runs
	rm -f "$ROOTFS/parameters.bson" "$ROOTFS/parameters_backup.bson" "$ROOTFS/dataman"
	mkdir -p "$ROOTFS/log"
	LOGS_BEFORE=$(find "$ROOTFS/log" -name '*.ulg' | sort)

	WORLD="$OUT/worlds/$NAME.sdf"
	sed -e "s/@WIND_EAST@/$WIND_EAST/" -e "s/@WIND_NORTH@/$WIND_NORTH/" "$REPO_ROOT/config/gz_world_template.sdf" > "$WORLD"

	# Gazebo server with the scenario world (PX4 attaches to the running world)
	(
		set +u  # PX4's gz_env.sh expands variables that may be unset
		source "$ROOTFS/gz_env.sh"
		GZ_IP=127.0.0.1 exec gz sim --verbose=1 -r -s "$WORLD"
	) > "$CONSOLE" 2>&1 &
	GZ_PID=$!
	for _ in $(seq 1 60); do
		GZ_IP=127.0.0.1 gz topic -l 2>/dev/null | grep -q "^/world/scenario/clock" && break
		sleep 0.5
	done

	# PX4 in daemon mode
	(
		cd "$ROOTFS"
		export PX4_SIM_MODEL=gz_x500 GZ_IP=127.0.0.1 HEADLESS=1 PX4_GZ_NO_FOLLOW=1 PX4_SIM_SPEED_FACTOR="$SPEED"
		for kv in "${PX4_PARAMS[@]}"; do export "$kv"; done
		exec "$BUILD/bin/px4" -d
	) >> "$CONSOLE" 2>&1 &
	PX4_PID=$!

	# Fly. Wall-clock budget: simulated flight + generous margins, scaled by the speed factor.
	BUDGET=$(python3 -c "print(int(($DURATION + 400) / $SPEED * 1.5 + 120))")
	timeout "$BUDGET" "$RUNNER" "$BATCH" "$NAME" --fly --result "$OUT/$NAME.result.json" >> "$CONSOLE" 2>&1
	rc=$?
	[ $rc -eq 124 ] && echo "[run_batch] $NAME: wall-clock timeout after ${BUDGET}s" >> "$CONSOLE"

	stop_sim

	NEWLOG=$(comm -13 <(echo "$LOGS_BEFORE") <(find "$ROOTFS/log" -name '*.ulg' | sort) | tail -1)
	if [ $rc -eq 0 ] && [ -n "$NEWLOG" ]; then
		mv "$NEWLOG" "$OUT/$NAME.ulg"
		n_ok=$((n_ok + 1)); status="ok"
	else
		[ -n "$NEWLOG" ] && mv "$NEWLOG" "$OUT/$NAME.failed.ulg"
		n_fail=$((n_fail + 1)); status="FAILED (see $NAME.console.txt)"
	fi
	echo "[run_batch] $NAME: $status in $(( $(date +%s) - t_start )) s"
done

echo "[run_batch] done: $n_ok ok, $n_fail failed, $n_skip skipped (already present), $(( ($(date +%s) - batch_start) / 60 )) min"
[ $n_fail -eq 0 ]
