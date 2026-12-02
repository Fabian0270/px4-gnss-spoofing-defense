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
