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
