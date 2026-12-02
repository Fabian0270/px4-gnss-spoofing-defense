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
