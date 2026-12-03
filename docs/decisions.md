# Design decisions

Each entry: what was decided, why, and the alternatives considered. Newest last.

## Session 0: Setup

### D1. Pin PX4 v1.18.0
- **What:** `PX4-Autopilot/` is a git submodule pinned to the `v1.18.0` tag.
- **Why:** the latest stable release at project start (released 2026-11-24). The current docs match it, and its gz/Gazebo Harmonic setup matches Ubuntu 24.04.
- **Alternatives:** v1.17.0 (six months older, no point releases). Rejected: older docs and APIs, and the project would start out behind. Risk accepted: a `.0` release may have bugs; moving to a `v1.18.x` patch release later is a one-line change, re-checked against `docs/notes.md`.

### D2. Repo root is the external modules location
- **What:** `EXTERNAL_MODULES_LOCATION` = repo root. Modules live in `src/modules/<name>/` (listed in `src/CMakeLists.txt`), uORB messages in `msg/`.
- **Why:** PX4's CMake only looks for external modules in `<location>/src/` and messages in `<location>/msg/` (`PX4-Autopilot/CMakeLists.txt`, `msg/CMakeLists.txt`). Using the repo root keeps one flat structure with no extra nesting.
- **Alternatives:** a top-level `modules/` folder as originally planned (doesn't work with PX4's layout); a separate `px4_external/{src,msg}` folder (works, but adds nesting for no benefit).

### D3. Build against the distro OpenCV
- **What:** `scripts/px4_env.sh` passes `-DOpenCV_DIR=/usr/lib/x86_64-linux-gnu/cmake/opencv4` to PX4's build (override: `PX4_OPENCV_DIR`).
- **Why:** a self-built OpenCV 4.9 under `/usr/local` on the development machine has broken CMake files and fails PX4's configure step (only the gz optical-flow plugin uses OpenCV). Pointing at the distro package fixes the build without touching the system install, which other projects may rely on.
- **Alternatives:** repair or remove the `/usr/local` OpenCV (affects other projects; not this repo's business); disable the optical-flow plugin (requires editing PX4).

### D4. BSD-3-Clause license
- **What:** the repo is licensed BSD-3-Clause.
- **Why:** the same license as PX4, so patches and modules derived from PX4 code carry no license mismatch and could go upstream. Permissive, so readers can reuse the code.
- **Alternatives:** MIT, Apache-2.0 (both permissive, but differ from PX4's license).

## Session 1: Spoofer

### D5. Inject the spoofing offset in `gz_bridge`, after noise, before `sensor_gps`
- **What:** a patch (`patches/0001-gz_bridge-simulated-gnss-spoofing.patch`) adds the attacker's offset in `GZBridge::navSatCallback()`, right after `addGpsNoise()` and before `sensor_gps` is filled in and published.
- **Why:** this is where a real receiver's output enters PX4, so sensors, EKF2, logger and QGC all see the attack as on a real drone. The ground truth (`vehicle_global_position_groundtruth`) is published *before* this point, so it stays true. The change is a few lines plus one new file.
- **Alternatives:** (a) a separate PX4 module that rewrites `sensor_gps`: no PX4 patch, but the real GPS would still be published, so EKF2 would see two receivers and select or blend them, which is not an attack. (b) Gazebo side (plugin or moved NavSat sensor): `gz_bridge` derives ground truth from the same NavSat message, so ground truth would be spoofed too. (c) later in PX4 (sensors module): after receiver selection and GPS quality checks, which is not where a real attack enters.

### D6. Attack model details
- **Horizontal only.** Altitude is not spoofed, which keeps the barometer cross-check meaningful; listed as a limitation (an attacker can also spoof altitude).
- **Linear ramp, position = integral of velocity.** Both attacker models use the same position profile; only the consistent one also reports the matching velocity offset. Ramp 0 reproduces a velocity step at onset for comparison.
- **Offsets applied with PX4's `MapProjection`** around the same reference as the ground truth: correct at any latitude. (The existing noise code adds its east offset without the cos(latitude) correction; harmless at noise scale, not copied.)
- **Parameters latched when the attack is enabled; disabling removes the offset immediately.** Makes each attack deterministic even if parameters are changed mid-flight; "off" behaves like a transmitter switching off.
- **Simulation time** (`hrt_absolute_time()`, lockstep), so the attack stays correct when SITL runs faster than real time.
- **Math in a PX4-independent class** (`GnssSpoofer.hpp`) with host unit tests (`tests/test_gnss_spoofer.cpp`).

### D7. Ground truth as an out-of-tree uORB message
- **What:** `gnss_spoof_status` is defined in this repo's `msg/` and published by the patched `gz_bridge` with every GPS sample (30 Hz), active or not. Logged via `config/logger_topics.txt`.
- **Why:** keeps the PX4 patch smaller, and exercises the out-of-tree message mechanism that the Session 4 detector needs anyway.
- **Trade-off:** the patched PX4 only builds with `EXTERNAL_MODULES_LOCATION` set to this repo, which all repo scripts do.
- **Rule:** the onboard detector must never read this topic; it exists only for evaluation.

## Session 2: Scenario runner and dataset

### D8. Configurable, realistic GPS noise (patch 0002)
- **What:** `patches/0002-gz_bridge-configurable-gps-noise.patch` adds an optional first-order Gauss-Markov noise model with its own seeded generator (`SIM_GZ_GPS_PSTD/PTAU/VSTD/VTAU/SEED`). With PSTD = VSTD = 0 (default) PX4's original model runs unchanged. The dataset uses two profiles: **sim** (PX4's built-in ~2 cm) and **realistic** (1.5 m position std per axis, 120 s correlation time; 0.05 m/s velocity std, 0.5 s).
- **Why:** PX4's built-in noise is RTK level and identical in every run. A detector tuned on it gets thresholds far too tight, and its false-alarm rate says nothing about real hardware. Slowly drifting metre-level error is also the natural "look-alike" of slow spoofing, which the clean model hides.
- **Caveat:** the realistic profile is an order-of-magnitude assumption for a standalone single-frequency receiver, not calibrated against a specific receiver. Real GNSS errors also have multipath, satellite-geometry changes and jumps that a Gauss-Markov model doesn't capture.
- **Alternatives:** scale PX4's existing constants (keeps its very short ~0.5 s correlation, which is unrealistic); keep the 2 cm model (simpler, but optimistic results).

### D9. Wind via generated Gazebo worlds, Gazebo started by the batch script
- **What:** `config/gz_world_template.sdf` (derived from PX4's `windy.sdf`) gets the scenario's wind vector; `scripts/run_batch.sh` starts `gz sim` with it and PX4 attaches to the running world.
- **Why:** PX4's worlds have fixed wind (0 or 5.4 m/s) and live in a nested submodule; PX4 attaches to an already running Gazebo world without any change. Verified: 5 m/s wind gives ~3.5° steady tilt in hover, calm gives 0°.
- **Note:** PX4 doesn't load Gazebo's `WindEffects` system; the wind reaches the x500 through the motor model, which reads the world's `<wind>` velocity.

### D10. Scenario runner design
- **MAVSDK C++, JSON batch files** (nlohmann-json is installed; yaml-cpp isn't). Each scenario = batch defaults + its own fields; `scenarios/make_dataset_configs.py` generates the dataset batches deterministically.
- **Simulation-time clock from PX4's IMU timestamps**, so trigger times and durations stay correct at any speed factor.
- **The runner is the ground station** (MAVSDK `GroundStation` heartbeats satisfy PX4's GCS arming check). It waits for `is_armable` and retries arming / mission start briefly, because PX4's checks settle a few seconds after boot and an uploaded mission is validated asynchronously.
- **Rectangle mission** (150 × 80 m, 20 m altitude, 5 m/s, repeated laps): turns, accelerations and braking are when sensors naturally disagree most, so healthy data must include them. Landing is commanded in place after the flight duration.

### D11. Fresh SITL per scenario; pilot at 4×, full dataset at 1× real time, one flight per attack configuration
- **Full dataset at 1× (real time), pilot at 4×.** The pilot only checks the pipeline (every flight works, data complete, noise/wind/attack as intended), which doesn't depend on the speed. **Pilot data is never used for results.** For the full dataset, a pre-registered 1×-vs-4× attack test (`docs/speed_factor_attack_test.md`) passed all its criteria, which by its rule meant 4×. An exploratory look at a signal the criterion didn't cover (EKF2's accelerometer bias estimate) showed a possible shift at 4× of the size of its natural flight-to-flight variation (one effective observation; can't be established as systematic). 1× is chosen to rule that out: a deliberate, documented deviation from the rule in the conservative direction, costing ~14 h of machine time. 1× is not treated as ground truth (it has more timing jitter); Session 3 may iterate on 4× data but evaluates on the 1× dataset, and re-checks 1× vs 4× on the signal the detector actually uses.
- **One flight per attack configuration** (90 attack flights), each with its own random wind and noise seed. The three drift directions act as near-equivalent replicates, so every point of the main "detection time vs drift rate" curve rests on **3 flights**: enough to show the trend and a rough spread, not a precise one. Results must be reported with that in mind.
- **Alternative considered:** 3 repeats per configuration (270 attack flights, 9 per curve point, ~35 h instead of ~20 h at 1×). Rejected to keep the project's scope proportionate to a portfolio project. If Session 3 shows the spread is too large to read, repeats can be added later as a separate, additional batch (`scenarios/make_dataset_configs.py` has a `repeats` argument); the existing flights stay valid.
- **Cost:** 17.5 h of mission flight, ~20 h wall-clock at 1×.

How the batch runs and why the speed factor was considered at all:
- **Fresh state:** `parameters.bson` and `dataman` are deleted before every scenario; scenario parameters come in via `PX4_PARAM_*` environment variables (supported by v1.18's `rcS`). No state leaks between runs.
- **Speed factor check** (`results/speed_factor_check.md`): at a requested 4×, this PC reaches ~3.3× real time (8× gives no further gain). Compared with 1×, sensor and EKF2 fusion rates are identical, EKF2 innovation statistics agree within a few percent, and there are no logger dropouts or EKF2 faults. The flight path is the same shape but ~0.5 s out of phase (0.6 m RMS after alignment, vs 1.5 m realistic GPS noise); two 4× runs agree within 0.13 m.

## Session 3: Analysis

Decisions D12–D13 were taken after an LLM-council review (five independent advisors, anonymous peer review, synthesis) of the options listed under each.

### D12. IMU realism: offline bias sweep + short closed-loop validation; keep the current dataset as "ideal IMU"
- **Finding that triggered it:** the simulated IMU has no bias (`docs/notes.md` §12). Any IMU-based detector would look far better than on real hardware.
- **What:** don't regenerate the full dataset at one datasheet bias value. Instead:
  1. keep `datasets/dataset_full` as the **ideal-IMU condition** (its results are reported as such);
  2. sweep seeded IMU errors (gyro and accel bias: per-flight offset plus slow drift; scale factor) **offline** on the logged raw IMU, from zero to worse than the IIM-42653 datasheet, and report detectability as a **curve against IMU bias stability**;
  3. write patch 0003 (gyro **and** accel bias in the simulated IMU) only for a **short closed-loop validation batch** at 2–3 bias levels, to check effects offline injection can't reproduce (EKF2's own closed loop, and through it the naive detector's false alarms). Smoke-test at 4× first; stop if EKF2 doesn't converge.
- **Why:** the result for the consistent attacker hinges on one quantity nobody knows for a specific vehicle: the IMU's bias stability. Regenerating 20 h at one datasheet value would turn a guess into a precise-looking headline; a curve answers "what IMU grade would be needed?" instead. The error budget (`results/imu_error_budget.md`) then showed the decisive term is **gyro** bias (through attitude), which the offline sweep handles through a GNSS-independent attitude estimator built from the raw IMU.
- **Alternatives rejected:** (a) patch + regenerate the full dataset at datasheet values (~20 h; one assumed value); (b) report IMU-based results only as optimistic upper bounds (says nothing about real hardware); (c) patch, regenerate, then analyse (same as (a), plus 20 h idle).

### D13. Held-out evaluation: lock the detector, then a fresh batch that is mostly varied healthy flight
- **What:** Session 3 tunes on `datasets/dataset_full`. Before the Session 6 evaluation batch exists, the detector configuration and thresholds are committed (hash recorded). The evaluation batch is then generated with new seeds and is **mostly (~15 h) varied healthy flight**: other mission shapes, sustained turns, aggressive manoeuvres, gusts, takeoff/landing phases, independently drawn IMU bias per flight; plus a **thin attack subset** with new seeds as a sanity check. False-alarm bounds are reported with the effective number of independent samples (samples within a flight are correlated), and every rate with a confidence interval.
- **Why:** given a threshold, detection time on attack flights is close to deterministic; what overfits is the **false-alarm rate**, and the current healthy data is one rectangle mission repeated. New seeds on the same mission would only test overfitting to seeds, not to the scenario.
- **Alternatives rejected:** re-flying the full attack grid with new seeds (tests the wrong thing); generating tuning and evaluation data now (~40 h, no added credibility, and the healthy data would still lack variety); splitting the existing dataset (~5 h healthy per side, visibly weak false-alarm bounds).
- **Also noted for Session 6:** attack-side cells hold 1–3 flights each, so detectability results are pooled across cells (or repeats added only where the curve is steep) and reported with confidence intervals.
