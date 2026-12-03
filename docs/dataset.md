# Dataset: how it's built and how to reproduce it

The dataset that Sessions 3–6 build on is `datasets/dataset_full` (git-ignored, ~16 GB). It is
regenerated from the repository by one command. Design decisions behind it: `docs/decisions.md`
D8–D11; findings made while building it: `docs/notes.md` §10–11.

## Reproduce

```sh
# PX4 SITL + Gazebo Harmonic environment as in Session 0 (CLAUDE.md "Commands")
python3 scenarios/make_dataset_configs.py      # only needed if the generator changed (configs are committed)
scripts/run_batch.sh scenarios/configs/dataset_full.json --speed-factor 1
python3 analysis/dataset_summary.py datasets/dataset_full
```

`run_batch.sh` builds what it needs (applies the PX4 patches, builds SITL and the scenario runner),
then flies every scenario in a fresh SITL at **1× real time**. An interrupted run resumes where it
stopped (scenarios whose `.ulg` exists are skipped). Each dataset folder contains `provenance.txt`
(repo commit, PX4 version, patch checksums, speed factor, batch file checksum), the batch file, the
generated Gazebo worlds, and per flight: `<name>.ulg`, `<name>.result.json` (status and event times
in simulation time), `<name>.console.txt`.

The PC must stay on and awake for the whole run; nothing needs attention while it runs.

## Contents

From `results/dataset_dataset_full_summary.md` (`analysis/dataset_summary.py`):

| | |
|---|---|
| Attack flights | **90**: 5 drift rates (0.05, 0.1, 0.3, 1, 2 m/s) × 3 directions (0°, 120°, 240°) × 3 attacker variants (naive; consistent without ramp; consistent with 60 s ramp) × 2 GPS noise profiles. 5 min mission, attack starts 60 s in and lasts 240 s until the land command. All 90 attacks ran as configured. |
| Healthy flights | **40** × 15 min mission: **10.00 h in the evaluation window** (mission start → land command), 10.44 h arm-to-disarm. Half with each noise profile. |
| Every flight | Random wind 0–8 m/s from a random direction, own noise seed; rectangle mission 150 × 80 m at 20 m, 5 m/s |
| GPS noise profiles | `sim`: PX4's built-in model (~2 cm). `realistic`: 1.5 m per axis, 120 s correlation; 0.05 m/s velocity (patch 0002) |
| Sanity checks | 0 GNSS samples rejected by EKF2 on healthy flights; 0 EKF2 filter faults; 0 failsafes during the mission |
| Special outcome | 11 of the 12 consistent attacks at 2 m/s: `ok_landing_not_detected`. PX4 never detects the landing because the spoofed velocity keeps EKF2's estimate above `LNDMC_XY_VEL_MAX` (`docs/notes.md` §11). The evaluation window is complete. In this dataset they were marked after the run (`datasets/dataset_full/postprocessing.txt`, original runner error kept); the runner now handles the case itself (verified in SITL after the run), so a regeneration produces the same status with no manual step. |
| Generated | 2026-12-02 04:41 → 2026-12-03 00:48, commit `b97c705`, PX4 v1.18.0 |

## Runtime (1×, measured)

| Flight type | Count | Wall-clock per flight |
|---|---|---|
| Attack flight, landing detected | 79 | 6.0 min (5.9–8.6) |
| Attack flight, landing not detected | 11 | 8.6 min (3 min landing timeout) |
| Healthy flight | 40 | 16.0 min (15.8–16.1) |
| **Total** | 130 | **20.1 h** |

Overhead per flight beyond the mission itself (startup, takeoff, landing, shutdown) is ~1 min.
Log files are 78–218 MB each.

## Rules for using it

- Results come only from this dataset. The pilot (`dataset_pilot`, 4×) and the speed-factor test data
  are never used for results.
- Evaluation window for both groups: mission start → land command. Detection is measured from the
  attack onset logged by the spoofer (`gnss_spoof_status.active`); false-alarm exposure is the healthy
  flights' time in the window (10.00 h). See `docs/notes.md` §10.
- The detector must never read `gnss_spoof_status` (ground truth).
