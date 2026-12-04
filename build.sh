#!/bin/bash
set -e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS2_WS="$(cd "$SCRIPT_DIR/../.." && pwd)"

echo "=== TDF-Loc - Unicorn Racing ==="
echo "Package dir: $SCRIPT_DIR"
echo "Colcon workspace: $ROS2_WS"

NUM_JOBS=${NUM_JOBS:-$(nproc)}

# ── 1. Thirdparty superbuild (GTSAM, ROBIN, gtsam_points, KISS-Matcher) ─────
THIRDPARTY_DIR="$SCRIPT_DIR/tdfloc/thirdparty"
INSTALL_DIR="$THIRDPARTY_DIR/install"

if [ ! -d "$INSTALL_DIR/lib" ]; then
  echo ""
  echo "=== [1/2] Building thirdparty dependencies ==="
  mkdir -p "$THIRDPARTY_DIR/build" && cd "$THIRDPARTY_DIR/build"
  cmake .. \
    -DCMAKE_BUILD_TYPE=Release \
    -DNUM_JOBS=$NUM_JOBS
  make -j$NUM_JOBS
else
  echo ""
  echo "=== [1/2] Thirdparty already built (skip). To rebuild: rm -rf $INSTALL_DIR ==="
fi

# ── 2. colcon build ──────────────────────────────────────────────────────────
echo ""
echo "=== [2/2] colcon build ==="
cd "$ROS2_WS"
source /opt/ros/jazzy/setup.bash
export CMAKE_PREFIX_PATH="$INSTALL_DIR:$CMAKE_PREFIX_PATH"

# Try with cv_bridge first; if it fails, retry without it
if ! colcon build --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_WITH_CUDA=OFF \
  -DBUILD_WITH_VIEWER=OFF \
  -DBUILD_WITH_CV_BRIDGE=ON 2>&1; then
  echo ""
  echo "=== cv_bridge build failed — retrying with CV_BRIDGE OFF ==="
  colcon build --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_WITH_CUDA=OFF \
    -DBUILD_WITH_VIEWER=OFF \
    -DBUILD_WITH_CV_BRIDGE=OFF
fi

echo ""
echo "=== Build complete ==="
echo "Run: export LD_LIBRARY_PATH=$INSTALL_DIR/lib:\$LD_LIBRARY_PATH"
echo "     source $ROS2_WS/install/setup.bash"
