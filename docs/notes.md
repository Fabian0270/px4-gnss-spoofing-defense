# Notes: PX4 internals relevant to GNSS spoofing

Findings from reading the PX4 source and docs at the pinned version (**PX4 v1.18.0**, released 2026-11-24), plus checks in SITL. File paths are relative to `PX4-Autopilot/`. Each statement is marked as **[source]** (read in code/docs) or **[SITL]** (observed in a run).

## 1. Where simulated GPS comes from (gz SITL)

**Short answer: for `gz_x500`, GPS comes from Gazebo's NavSat sensor, through the `gz_bridge` PX4 module.** PX4's own GPS simulator (`sensor_gps_sim`) is *not* used with Gazebo. **[source]**

The data path:

```
Gazebo NavSat sensor (x500_base/model.sdf, 30 Hz, no noise in SDF)
  └─ gz-transport topic /world/<world>/model/<model>/link/base_link/sensor/navsat_sensor/navsat
       └─ GZBridge::navSatCallback()            src/modules/simulation/gz_bridge/GZBridge.cpp
            ├─ publish vehicle_global_position_groundtruth   (true lat/lon/alt, before noise)
            ├─ addGpsNoise(lat, lon, alt, vN, vE, vD)       (PX4-side noise model, see §2)
            └─ fill + publish sensor_gps                     (lat/lon/alt, vel N/E/D, eph/epv, fix, sats)
                 └─ sensors module → vehicle_gps_position → EKF2
```

- `SIM_GZ_EN_GPS` (default 1) enables the NavSat subscription in `gz_bridge`. **[source]**
- `SIM_GPS_USED` (satellites) controls fix type: ≥ 4 gives a 3D fix with fixed `eph = 0.9 m`, `epv = 1.78 m`, `s_variance_m_s = 0.4`. **[source]**
- `sensor_gps.spoofing_state` and `jamming_state` are always 0 in simulation. **[source]**
- **Where the Session 1 spoofer should go:** in `navSatCallback()`, *after* `addGpsNoise()` and *before* `sensor_gps` is filled in. At that point the true position has already been published as ground truth, noise is applied, and every downstream consumer (sensors, EKF2, logger) sees the spoofed data exactly as it would from a real receiver. This is a patch against `gz_bridge` (Session 1 decides the details).
- `sensor_gps_sim` (`src/modules/simulation/sensor_gps_sim`) is the GPS simulator for SIH/other simulators (`SENS_EN_GPSSIM`); `simulator_mavlink` is for the old MAVLink-based simulators. Neither runs with gz. **[source]**

## 2. Simulated GPS noise model

`GZBridge::addGpsNoise()` applies a first-order Gauss-Markov (AR(1)) process per axis, with **hardcoded constants** (not parameters) in `GZBridge.hpp`. **[source]**

| Axis | AR(1) coefficient | Input std | Steady-state std |
|---|---|---|---|
| Position N/E | 0.93 | 0.008 m | **≈ 0.022 m** |
| Position D | 0.93 | 0.012 m | ≈ 0.033 m |
| Velocity N/E | 0.85 | 0.010 m/s | **≈ 0.019 m/s** |
| Velocity D | 0.85 | 0.012 m/s | ≈ 0.023 m/s |

(Steady-state std = input std / √(1 − a²).)

**Implications:**
- The noise is **~2 cm, i.e. RTK level**, while a standalone GNSS receiver is typically 1–3 m (and the bridge itself *reports* `eph = 0.9 m`). Simulated GPS is far cleaner than reality, so false-alarm rates measured with it are optimistic. This must be stated as a limitation of every false-alarm result.
- Changing the noise requires a patch to `gz_bridge`, the same file the spoofer patches. Session 1/2 can add a noise-scale parameter in the same patch.
- The noise uses `rand()` and is never seeded (`generate_wgn()`), so every run starts the same noise sequence. Good for reproducibility, but healthy flights will be less varied than expected unless the patch adds a seed parameter.

## 3. EKF2 topics for GNSS integrity

All definitions are in `msg/`. EKF2 can run several instances (multi-EKF); the `estimator_*` topics are multi-instance, and `estimator_selector_status` says which instance is in use. **[source]**

### Per-measurement GNSS fusion details (best detector inputs)
`estimator_aid_src_gnss_pos` (`EstimatorAidSource2d`, N/E), `estimator_aid_src_gnss_vel` (`EstimatorAidSource3d`, N/E/D) and `estimator_aid_src_gnss_hgt` (`EstimatorAidSource1d`):

| Field | Meaning |
|---|---|
| `observation`, `observation_variance` | the GNSS measurement as EKF2 sees it, and its assumed variance |
| `innovation` | measurement − EKF prediction (m or m/s) |
| `innovation_variance` | expected variance of the innovation (prediction + measurement uncertainty) |
| `test_ratio` | normalised innovation squared: innovation² / (gate² · innovation_variance). ≥ 1 means rejected |
| `innovation_filtered`, `test_ratio_filtered` | low-pass filtered innovation and **signed** filtered test ratio, which shows a persistent bias in one direction; directly relevant to slow drift |
| `innovation_rejected`, `fused` | whether this sample was rejected by the gate / actually fused |

Also available for cross-sensor checks: `estimator_aid_src_baro_hgt` (barometer vs. EKF height).

### Summary innovation topics
`estimator_innovations`, `estimator_innovation_variances`, `estimator_innovation_test_ratios` all use `EstimatorInnovations.msg`: `gps_hpos[2]`, `gps_vpos`, `gps_hvel[2]`, `gps_vvel`, plus baro, mag, heading, etc. For vector fields the *test ratio* is stored in the first element. These overlap with the aid-source topics, which carry more information.

### Status topics
- `estimator_status`: `gps_check_fail_flags` (bitmask of pre-flight GNSS quality checks, including bit 10 `SPOOFED` and bit 11 `JAMMED`), `control_mode_flags` (what's being fused, e.g. `CS_GPS_HGT`), `filter_fault_flags`, `pos_test_ratio`/`vel_test_ratio`/`hgt_test_ratio` (low-pass filtered largest test ratios), `pos_horiz_accuracy`, and reset counters (`reset_count_pos_ne` etc.; resets show up as jumps).
- `estimator_status_flags`: the same control-status and fault bits as named booleans (e.g. `cs_gnss_pos`, `cs_gnss_vel`, `cs_gps_hgt`), easier to read in logs.
- `estimator_gps_status`: the GNSS quality checks as booleans (`check_fail_*`), plus `position_drift_rate_horizontal_m_s` and `filtered_horizontal_speed_m_s`. The drift checks only apply when the vehicle is stationary (pre-flight).

### What EKF2 already does against spoofing (and why it misses slow drift)
- **Innovation gates:** `EKF2_GPS_P_GATE` = 5.0 and `EKF2_GPS_V_GATE` = 5.0 (in standard deviations), with assumed GNSS noise `EKF2_GPS_P_NOISE` = 0.5 m and `EKF2_GPS_V_NOISE` = 0.3 m/s. A single position innovation of roughly 2.5–3 m still passes. A drift that moves less than that between corrections is absorbed sample by sample. **[source]**
- **Spoofing flag:** the `spoofed` check (`EKF/aid_sources/gnss/gnss_checks.cpp`) only relays the receiver's own `spoofing_state == DETECTED`. EKF2 has no spoofing detection of its own, and in SITL the flag is always 0. **[source]**
- **Related parameters:** `EKF2_GPS_CTRL` (bitmask, default 7: lon/lat + altitude + 3D velocity; relevant to stopping GNSS fusion in Session 5), `EKF2_GPS_CHECK` (which quality checks apply), `EKF2_NOAID_TOUT` = 5 s (maximum inertial dead-reckoning time before horizontal position is declared invalid; relevant to Session 5's descend behaviour). **[source]**

## 4. GPS failure injection in gz SITL

- `SYS_FAILURE_EN` enables failure injection. The `failure <component> <type>` command sends `MAV_CMD_INJECT_FAILURE` to the **`failure_injection_manager`** module (new in this version), which publishes a `failure_injection` topic. Each simulator module has to apply the failures itself (`src/lib/failure_injection/FailureInjection.hpp`). **[source]**
- For GPS, `off`, `stuck` and `wrong` are listed as supported. `wrong` adds **+1° to lat and lon** (≈ 111 km jump), which EKF2 rejects immediately. It is useless as a stand-in for slow drift, which confirms the need for our own spoofer. **[source]**
- **The modules that apply GPS failures are `sensor_gps_sim` and `simulator_mavlink`, not `gz_bridge`.** So in gz SITL, `failure gps off|stuck|wrong` is **accepted but has no effect on GPS**, even though the docs say the simulated GPS supports these modes. **[source + SITL]**
  - Verified in flight (hover at 2.5 m, `SYS_FAILURE_EN = 1`): after `failure gps off`, the console printed `inject failure unit: gps (4), type: off (1)`, but `sensor_gps` kept publishing (timestamps 28.2 s → 29.2 s) and EKF2 kept fusing GNSS (`cs_gnss_vel: True`).
  - Consequence: PX4's failure injection can't be used for GPS experiments in gz SITL at all. All GPS manipulation goes through our own `gz_bridge` patch.

## 5. Logging

- Topic selection: `src/modules/logger/logged_topics.cpp`. `SDLOG_PROFILE` is a bitmask of topic groups (bit 0 default set, bit 1 estimator replay, bit 7 vision/avoidance, …). **SITL sets it to 131 = default + estimator replay + vision/avoidance** (`ROMFS/px4fmu_common/init.d-posix/rcS`). The estimator-replay group is why `vehicle_gps_position` is logged at the full GPS rate. **[source]**
- In SITL builds (`CONFIG_ARCH_BOARD_PX4_SITL`), the default set additionally logs the ground-truth topics and all `estimator*` topics at up to 100 Hz. **[source]** In SITL the logger runs from boot (`mode=all`), so a log exists even without arming. **[SITL]**
- Measured rates in a real SITL log (`gz_x500`, default `SDLOG_PROFILE`): **[SITL]**

  | Topic | Logged rate | Note |
  |---|---|---|
  | `estimator_aid_src_gnss_pos` / `_vel` / `_hgt` | 30 Hz | every GPS sample: best detector inputs |
  | `estimator_gps_status` | 30 Hz | |
  | `estimator_aid_src_baro_hgt` | 20 Hz | |
  | `estimator_innovations`, `_test_ratios`, `_variances`, `estimator_status` | 100 Hz | |
  | `estimator_status_flags` | ~1 Hz | published on change only |
  | `vehicle_gps_position` | 30 Hz | the GPS data EKF2 uses (after the sensors module) |
  | `sensor_gps` | 1 Hz by default; **30 Hz** with `config/logger_topics.txt` (Session 1) | raw simulated receiver output, after the spoofer |
  | `gnss_spoof_status` | 30 Hz (via `config/logger_topics.txt`) | spoofer ground truth (Session 1) |
  | `vehicle_global_position_groundtruth` | 10 Hz | true lat/lon/alt |
  | `vehicle_local_position_groundtruth` | 50 Hz | true local position: compare with `vehicle_local_position` (125 Hz) |
  | `failure_injection` | not logged | |
- **Adding custom topics without editing the submodule:** the logger reads `PX4_STORAGEDIR/etc/logging/logger_topics.txt`, one topic per line: `<topic_name> [<interval_ms> [<instance>]]`. Topics in it are added **on top of** the profile's topics (the profile is applied first; the default set is only used as a fallback when the profile is 0 and the file is empty). In SITL, `PX4_STORAGEDIR` is the rootfs directory, i.e. `build/px4_sitl_default/rootfs/etc/logging/logger_topics.txt`; `rootfs/etc` links to `build/px4_sitl_default/etc`, a build-time copy, not the PX4 sources. This repo keeps the list in `config/logger_topics.txt`, and `scripts/run_sitl.sh` copies it there before every start. **[source + SITL]**

## 6. Log replay

`docs/en/debug/system_wide_replay.md`: replay is generic, not EKF2-only. Build with `export replay=<abs path to .ulg>` and `make px4_sitl_default`; a rules file (`orb_publisher.rules`) restricts the replayed input topics so only the `replay` module publishes them, and the module under test then runs on the logged inputs. The replay module publishes at the recorded speed. There is also a faster EKF2-specific mode (`replay_mode=ekf2`). **Conclusion:** `gnss_integrity` can be run against recorded ULogs in Session 4, provided all its inputs are in the log. **[source]**

## 7. Parameter naming

PX4 parameter names are limited to **16 characters**; the parameter parser rejects longer names (`src/lib/parameters/px4params/srcparser.py`). By convention, names are uppercase with a short module prefix, e.g. `EKF2_GPS_P_GATE`, `SIM_GZ_EN_GPS`. A 4-character prefix like `SPF_` (spoofer) or `GNI_` (gnss_integrity) leaves 12 characters. Check new prefixes don't collide with existing ones. **[source]**

## 8. Build notes

- **Out-of-tree layout:** PX4 builds external modules from `$EXTERNAL_MODULES_LOCATION/src/` (list in `src/CMakeLists.txt`) and messages from `$EXTERNAL_MODULES_LOCATION/msg/` (list in `msg/CMakeLists.txt`). This repo's root is the external location, so modules live in `src/modules/` (not a top-level `modules/` as originally planned). **[source]**
- **Arming needs a ground station:** PX4 v1.18 refuses to arm with "Preflight Fail: No connection to the GCS" until it receives GCS heartbeats (data-link check, `NAV_DLL_ACT`). Session 0's test used a minimal pymavlink heartbeat sender on the QGC port (14550); the Session 2 scenario runner will take that role. **[SITL]**
- **Stopping SITL from scripts:** `px4-shutdown` from another terminal hung waiting for a reply. Sending SIGINT to the `px4` process stopped it cleanly (logger closed the file), after which `gz sim` must be stopped separately. The Session 2 batch runner needs a reliable stop routine. **[SITL]**
- **OpenCV:** this machine has a broken self-built OpenCV 4.9 under `/usr/local` (its CMake files point to a missing `liblibprotobuf.a`), which breaks PX4's CMake configure via the gz optical-flow plugin. The scripts point CMake at the distro OpenCV instead (`scripts/px4_env.sh`, override with `PX4_OPENCV_DIR`). **[SITL]**

## 9. How EKF2 responds to the simulated spoofer (Session 1)

**Setup:** `gz_x500` hovering at 10 m in Hold mode, default EKF2 parameters, attack toward north for 90 s. One flight per case, made with `scripts/spoof_hover_test.sh`; table and plot from `analysis/session1_ekf2_response.py` (`results/session1_ekf2_response.md`, `results/session1_ekf2_response.png`). **[SITL]**

![EKF2 response to simulated GNSS spoofing: true position error and GNSS position test ratio over time, per attacker model and drift rate](../results/session1_ekf2_response.png)

| Attacker | Drift rate | GNSS pos / vel samples rejected | Max GNSS pos test ratio | Max GNSS vel test ratio | True position error after 90 s |
|---|---|---|---|---|---|
| Naive | 0.1 / 0.5 / 2.0 m/s | 0% / 0% in all | 0.004 / 0.065 / **0.966** | 0.002 / 0.011 / 0.13 | 8.8 / 43.8 / 175 m |
| Consistent, no ramp | 0.1 / 0.5 / 2.0 m/s | 0% / 0% in all | ≤ 0.004 | 0.004 / 0.055 / **0.976** (at onset) | 9.0 / 44.9 / 179.6 m |
| Consistent, 30 s ramp | 0.1 / 0.5 / 2.0 m/s | 0% / 0% in all | ≤ 0.0005 | ≤ 0.003 | 7.5 / 37.4 / 149.6 m |

(Test ratio ≥ 1 means EKF2 rejects the sample. The ramp cases end with smaller errors only because the drift is slower during the first 30 s.)

**Findings:**
1. **EKF2 rejects none of these attacks.** In all 9 cases: no rejected GNSS sample, no position reset, GNSS fusion never stopped, no failsafe. The position controller holds the *estimated* position, so the vehicle is dragged opposite to the spoofed drift: up to ~180 m in 90 s, while the estimate says it hasn't moved. This is the gap the project targets.
2. **Naive attacker: a steady, signed position-innovation bias.** Because the reported velocity stays true, EKF2's position estimate lags slightly behind the drifting GNSS position, giving a constant innovation in the drift direction. Its test ratio settles at a level that grows with the square of the drift rate (0.003 → 0.065 → 0.97 for 0.1 → 0.5 → 2.0 m/s), so EKF2 would only start rejecting just above ~2 m/s. Below that, a persistent bias that stays *inside* the gate is exactly what a CUSUM can accumulate: the most promising feature for Session 3.
3. **Consistent attacker: invisible to EKF2's GNSS checks.** The position test ratio stays at the noise floor (~1e-4) and the true error equals the attacker's offset exactly: EKF2 follows the attacker completely. The only visible trace is the **velocity step at onset** without a ramp (velocity test ratio 0.976 at 2 m/s, 0.055 at 0.5 m/s, decaying within ~10 s). **A 30 s ramp removes it** (≤ 0.003 at 2 m/s, about 400× smaller). This confirms the hard case: detecting it needs information that doesn't come from GNSS itself (IMU/accelerometer consistency, barometer for altitude attacks, etc.); Session 3 decides.

**Caveats:**
- Hover only. Moving flight (Session 2) may change the innovation behaviour.
- One flight per case and one drift direction (north); direction shouldn't matter in hover, but Session 2's dataset covers several.
- Simulated GPS noise is ~2 cm (§2), so EKF2's noise floor is unrealistically low. Test ratios scale with innovation²/innovation variance, and the innovation variance is set by EKF2's assumed GNSS noise (`EKF2_GPS_P_NOISE` = 0.5 m), not by the actual simulation noise, so the attack-induced bias levels above should carry over; the *noise around them* will be larger on real hardware, which makes small biases harder to separate.

## 10. Where a consistent attack does (not) show up: guidance for Session 3

*Observation from the Session 2 pilot flights (pipeline-check data, flown at 4×; not used for results). To be confirmed on the full dataset in Session 3.* **[SITL]**

- **Sign convention:** PX4's innovations are *prediction − measurement*. A GNSS position drifting along a direction gives a **negative** innovation in that direction. Any detector feature must account for this.
- **Naive attacker:** clearly visible in the GNSS position innovation. Along the drift direction, normalised by EKF2's own predicted innovation std, the mean is about +2.4σ at 1 m/s and +0.23σ at 0.1 m/s. A simple CUSUM (slack 0.5, threshold 50) fires ~3 s after onset at 1 m/s, but not at 0.1 m/s (the mean stays below the slack).
- **Consistent attacker (with or without ramp, 0.1 or 1 m/s): no trace in the GNSS position innovation.** The normalised mean stays within ±0.03σ while the true position error grows to 20–240 m. EKF2 follows the attacker completely. **The Session 3 detector therefore cannot rely on GNSS position innovations for this attacker.** Candidate places to look:
  - EKF2's **accelerometer bias estimate** (`estimator_states[13..15]` in v1.18), where EKF2 may "explain away" the inconsistency
  - **IMU vs GNSS** consistency over longer windows (integrated acceleration vs GNSS velocity change)
  - **barometer vs GNSS altitude**, only useful against attacks that also spoof altitude (ours are horizontal only)
  - EKF2's **wind estimate**: **off by default** (`EKF2_DRAG_CTRL = 0`, wind states always 0), so it would need drag fusion enabled
- Practical: normalise features by EKF2's predicted innovation variance rather than a short baseline window. Realistic GNSS error drifts slowly (120 s correlation in our noise model), and a 60 s baseline made a CUSUM fire on noise alone within ~2 s.

### Evaluation rules for Session 3 onward (decided after the pilot)

1. **Normalise against EKF2's predicted spread, never against a short window before the attack.** For a Gauss-Markov error with τ = 120 s and σ = 1.5 m, the expected spread seen within a window is ≈ 0.86σ ≈ 1.3 m over 15 min but only ≈ 0.4σ ≈ 0.6 m over 60 s, matching the pilot (0.9–1.3 m on healthy flights, 0.4–0.8 m before attacks). A 60 s baseline underestimates the true spread by ~2.5× and produces false alarms.
2. **Slow spoofing is physically indistinguishable from real GNSS error at first.** A 0.1 m/s drift can't be separated from a slowly wandering metre-level GNSS error until it has moved a few metres, i.e. roughly 20–30 s, however good the method. Detection time of slow attacks therefore has a floor set by the GNSS noise, and the **false-alarm rate on healthy flights is the key metric of the whole project**: any detector can be made fast by making it trigger-happy. The README must say this plainly.
3. **Same evaluation window for both groups: mission start → land command.** Detection on attack flights is measured from the logged attack onset to the land command; false alarms on healthy flights are counted only in the same mission phase, and the false-alarm exposure (flight hours) is the time in that window, not arm-to-disarm. Takeoff, landing, ground effect and disarm cause different motion that could trigger alarms; including them in one group but not the other would bias the false-alarm rate. (`analysis/dataset_summary.py` reports the evaluation-window hours.) The pre-attack part of attack flights (mission start → onset) is also healthy data in the same window and may be added to the false-alarm exposure, counted the same way.

### Hypothesis for Session 3: a detectability limit for the consistent attacker (REFUTED, see §12)

> **Refuted in Session 3.** The ~0.005 m/s² "variation" this hypothesis relies on is EKF2's estimation noise, not IMU error: the simulated IMU has no bias at all. The real limit is different and stronger (§12): EKF2 absorbs the consistent attack into its attitude estimate. Kept here as the record of the earlier reasoning.

*From the speed-factor attack test (`docs/speed_factor_attack_test.md`), exploratory; to be tested on the full dataset.*

- EKF2's **accelerometer bias estimate does not carry a clear attack signature**: a consistent attack with 1.0 m/s (fake acceleration 0.0167 m/s² during the ramp) and one with 0.1 m/s (0.0017 m/s²) give the same bias levels.
- The bias estimate varies by **~0.005 m/s² between healthy flights**. The slow attacker's acceleration (0.0017 m/s²) is ~3× *below* that variation, the fast one's (0.0167 m/s²) ~3× *above*.
- **Hypothesis:** a slow, ramped consistent attack is **fundamentally undetectable with IMU + GNSS alone**: the inconsistency it creates is smaller than the IMU's own bias uncertainty. Faster consistent attacks may be detectable.
- **Session 3 goal for this attacker:** don't try to "solve" the slow case with IMU; **measure where the limit lies** (attacker acceleration, or drift rate × ramp, at which detection becomes possible at the target false-alarm rate). If confirmed, it's a strong result: a quantified limit of what onboard IMU + GNSS can detect, and the motivation for Phase 2 (a healthy neighbour provides a reference that doesn't depend on the own IMU's bias).

## 11. A consistent attacker above 1.5 m/s prevents PX4 from disarming after landing

*Observed in the full dataset (1×), 11 of the 12 consistent attacks at 2 m/s.* **[SITL]**

- After the land command the vehicle descends and touches down normally (true altitude 0, true speed 0). But the spoofed GNSS keeps reporting a 2 m/s horizontal velocity, EKF2 fuses it, and its horizontal velocity estimate stays at ~2.0 m/s while the vehicle stands still.
- PX4's land detector requires the horizontal velocity estimate to be below `LNDMC_XY_VEL_MAX` (default 1.5 m/s), so it **never declares "landed" and never disarms**. On a real vehicle the motors would keep running on the ground indefinitely.
- At 1 m/s (below the limit) landing is detected normally. The one 2 m/s consistent flight that did land (`atk_consistentramp60_2_d0_sim`) is presumably a borderline case; not investigated.
- **Relevance:** a consistent spoofer faster than the land detector's limit can keep a landed drone "flying" (armed, motors on). The Session 5 response (stop GNSS fusion, then descend) should remove this: without GNSS velocity, EKF2's horizontal velocity no longer follows the attacker. Session 5 should verify it.
- **Dataset handling:** the 11 flights completed the mission and the full 240 s attack; the failure happened after the land command, outside the evaluation window. They are kept, with status `ok_landing_not_detected` and the runner's original error preserved (`datasets/dataset_full/postprocessing.txt`). The runner now handles this case itself (checks relative altitude, which isn't spoofed, then force-disarms and records `landing_detected: false`), so a regeneration needs no manual step. The runner change was verified in SITL after the full run: the same 2 m/s attack now ends as `ok_landing_not_detected` with a forced disarm on the ground 180 s after the land command.

## 12. IMU realism and the IMU-vs-GNSS error budget (Session 3)

**The simulated IMU has no bias.** `Tools/simulation/gz/models/x500_base/model.sdf` gives the IMU white Gaussian noise only (accel 0.00637 m/s², gyro 0.000873 rad/s per sample at 250 Hz, mean 0): no bias, no drift, no random walk. The noise matches the IIM-42653 named in the model's comments exactly (datasheet DS-000529 rev 1.1: 0.65 mg-rms, 0.05 °/s-rms at 100 Hz), but none of its bias terms do. **[source]**

IIM-42653 bias specifications (DS-000529 rev 1.1, Tables 1–2, pp. 11–12): accel zero-g initial tolerance ±20 mg, change vs temperature **±0.15 mg/°C**; gyro initial ZRO ±0.5 °/s, ZRO change vs temperature **±0.04 °/s/°C**; scale factor ±0.5 %, cross-axis ±1 % (accel) / ±1.25 % (gyro). Bias instability: not listed. The initial offsets are removed by calibration and EKF2's bias estimation; what matters in flight is how much the biases *change* during it, mainly with temperature.

**Error budget** (`analysis/imu_error_budget.py` → `results/imu_error_budget.md`; 20 healthy and 30 consistent-attack flights with realistic GNSS noise, perfect simulated IMU). Feature: the change in GNSS velocity over 60 s minus the change the IMU explains (specific force rotated to North/East and integrated). A consistent attacker's fake acceleration appears only in GNSS, so the feature should equal the drift rate at the end of a ramp. **[SITL]**

| Attitude used to rotate the IMU | Attack signal vs. expected | Attacks separated from all healthy flights |
|---|---|---|
| **EKF2's** (what an onboard detector has) | noise: e.g. −0.19 for 0.1 m/s, +0.02 for 1 m/s, +0.08 for 2 m/s | **0 / 30** (healthy threshold 2.07 m/s) |
| Simulator's **true** attitude (reference only) | as expected: +0.07 / +1.02 / +2.00 | 0/6 at 0.05–0.1 m/s, 3/6 at 0.3, **6/6 at ≥ 1 m/s** (threshold 0.31 m/s) |

Findings:
1. **EKF2 hides the consistent attack in its attitude estimate.** It fuses the spoofed GNSS velocity and explains the fake acceleration by a slightly tilted attitude (0.0017 m/s² ↔ 0.01°). A feature that rotates the IMU with EKF2's attitude reproduces the fake acceleration and cancels the signal. This is an **observability limit**, not a noise floor: any detector built on EKF2's outputs (innovations, attitude, bias estimates) inherits it.
2. **EKF2's tilt error is 0.17–0.31° RMS in normal flight, even with a perfect IMU**, i.e. 0.029–0.052 m/s² of gravity leakage: 17–30× attack C's fake acceleration (0.0017 m/s²).
3. **The physics allows detection** given a correct attitude: with the true attitude every consistent attack ≥ 1 m/s separates with this simple feature.
4. **Consequence:** detecting the consistent attacker needs a **GNSS-independent attitude estimate** (gyro + accelerometer, no GNSS). Over a 60 s window its tilt drift is set by the **gyro bias**: 0.01 °/s → 0.6° → ~0.1 m/s² of leakage, 60× attack C. The datasheet allows ±0.04 °/s per °C of temperature change. So IMU realism decides the result, and for the **gyro**, not the accelerometer. Accel temperature drift (0.0015 m/s² per °C) is second-order against EKF2's tilt error.
5. **The naive attacker is unaffected:** it shows directly in the GNSS position innovation (§10).

Next (decision D12): sweep a seeded gyro (and accel) bias offline through a GNSS-independent attitude estimator built from the logged raw IMU, giving the detectability of the consistent attacker as a function of IMU bias stability.

### Offline gyro-bias sweep: a GNSS-independent attitude doesn't rescue the IMU-vs-GNSS feature

`analysis/imu_bias_sweep.py` → `results/imu_bias_sweep.md`, `.png`. Same flights, feature and yardstick as the error budget, but the IMU is rotated with a **GNSS-independent** attitude estimated offline from the logged raw IMU (`analysis/gnssdefense/ahrs.py`: pure gyro integration, or accelerometer leveling with τ = 300 s), initialised from EKF2's attitude at arming, with a seeded gyro bias drift added (σ per axis 0–0.03 °/s; the IIM-42653 allows ±0.04 °/s per °C). **[SITL + offline]**

| GNSS-independent attitude | Gyro bias drift σ | Tilt error RMS, healthy (max) | Healthy threshold | Consistent attacks separated |
|---|---|---|---|---|
| pure gyro integration | 0 (perfect gyro) | 0.16° (0.28°) | 4.1 m/s | 0 / 30 |
| pure gyro integration | 0.001 °/s | 0.17° (0.68°) | 13 m/s | 0 / 30 |
| pure gyro integration | 0.01 °/s | 0.25° (6.9°) | 131 m/s | 0 / 30 |
| leveling, τ 300 s | 0 (perfect gyro) | 0.13° (0.16°) | 3.6 m/s | 0 / 30 |
| leveling, τ 300 s | 0.01 °/s | 0.21° (3.2°) | 53 m/s | 0 / 30 |

- **Even with a perfect gyro**, a simple GNSS-independent attitude stays at 0.13–0.16° tilt error (initialisation error; leveling is disturbed by the vehicle's own accelerations in turns, and shorter leveling time constants made it worse: 0.8° at τ = 30 s, 1.7° at τ = 10 s on a test flight). Seeing an attacker with fake acceleration *a* needs a tilt accuracy of about *a*/g: **0.01° for 0.1 m/s over a 60 s ramp, 0.1° for 1 m/s**.
- **With realistic gyro drift it degrades quickly**: pure integration accumulates error over the whole flight (0.001 °/s alone gives up to 0.7°); the datasheet's temperature drift is 40× larger per °C.
- **Conclusion for the ramped consistent attacker:** with IMU-vs-GNSS consistency features on this platform, its fake acceleration must exceed roughly g × the achievable tilt accuracy, i.e. **~0.02–0.05 m/s² even in the best case** (a ramp faster than ~1–3 m/s per minute). The attacks in the dataset with a 60 s ramp (≤ 0.033 m/s²) lie below or at that. This is the detectability limit Session 3 was asked to map, now based on the actual mechanism (attitude accuracy) rather than the refuted accelerometer-bias argument.
- **Caveats:** valid for this feature family and these simple filters. A constant tilt error can partly be removed by high-pass filtering (only its variation within the window matters), so a refined detector may get somewhat closer, but not the ~10× needed for 0.1 m/s. **The consistent attacker without a ramp** has a different weakness, the velocity step at onset, visible in EKF2's GNSS velocity innovation (§9), not through the IMU. **The naive attacker** is visible in the GNSS position innovation (§10). Accelerometer bias was not injected here (optimistic).
