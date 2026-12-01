# Shared settings for the build/run scripts. Source it, don't run it.
# Defines REPO_ROOT, PX4_DIR and PX4_MAKE_ARGS (extra args for PX4's make).

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PX4_DIR="$REPO_ROOT/PX4-Autopilot"

if [ ! -f "$PX4_DIR/Makefile" ]; then
	echo "[px4_env] PX4-Autopilot submodule missing, initialising it..."
	git -C "$REPO_ROOT" submodule update --init PX4-Autopilot
fi

# This repo is the external modules location: PX4 builds src/CMakeLists.txt
# and msg/CMakeLists.txt from here.
PX4_MAKE_ARGS=("EXTERNAL_MODULES_LOCATION=$REPO_ROOT")

# Use the distro OpenCV for the gz optical-flow plugin, so a broken or
# different OpenCV under /usr/local can't break the build. Override by
# exporting PX4_OPENCV_DIR (empty = let CMake search as usual).
PX4_OPENCV_DIR="${PX4_OPENCV_DIR-/usr/lib/x86_64-linux-gnu/cmake/opencv4}"
if [ -n "$PX4_OPENCV_DIR" ] && [ -f "$PX4_OPENCV_DIR/OpenCVConfig.cmake" ]; then
	PX4_MAKE_ARGS+=("CMAKE_ARGS=-DOpenCV_DIR=$PX4_OPENCV_DIR")
fi
