#!/bin/bash
# Native (non-Docker) dependency install + build on Ubuntu 24.04 / ROS 2 Jazzy.
# Expects this repository to be cloned into <ros2_ws>/src/.
set -e
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS2_WS="$(cd "$REPO_DIR/../.." && pwd)"

echo "=== TDF-Loc ROS 2 Dependency Installer ==="
echo "Repository: $REPO_DIR"
echo "Colcon workspace: $ROS2_WS"

# ── apt packages ──────────────────────────────────────────────────────────────
sudo apt update && sudo apt install -y \
  build-essential cmake git \
  python3-colcon-common-extensions python3-rosdep \
  ros-jazzy-pcl-ros ros-jazzy-pcl-conversions \
  ros-jazzy-tf2-ros ros-jazzy-tf2-eigen \
  ros-jazzy-cv-bridge ros-jazzy-image-transport \
  libomp-dev libtbb-dev libboost-all-dev liblz4-dev libflann-dev \
  libfmt-dev libspdlog-dev libopenmpi-dev libeigen3-dev libyaml-cpp-dev

# ── git submodules ────────────────────────────────────────────────────────────
echo "=== Initializing git submodules ==="
cd "$REPO_DIR"
git submodule update --init --recursive

# ── thirdparty superbuild (GTSAM, ROBIN, gtsam_points, KISS-Matcher) ─────────
# ExternalProject_Add installs the four libraries into tdfloc/thirdparty/install.
echo "=== Building thirdparty dependencies (superbuild) ==="
THIRDPARTY_DIR="$REPO_DIR/tdfloc/thirdparty"
mkdir -p "$THIRDPARTY_DIR/build" && cd "$THIRDPARTY_DIR/build"
cmake .. \
  -DCMAKE_BUILD_TYPE=Release \
  -DNUM_JOBS=$(nproc)
make -j$(nproc)

# ── ROS 2 package deps via rosdep (rviz_common, rosbag2, pluginlib, ...) ─────
echo "=== Installing ROS 2 package dependencies (rosdep) ==="
cd "$ROS2_WS"
sudo rosdep init 2>/dev/null || true
rosdep update
bash -c "source /opt/ros/jazzy/setup.bash && \
  rosdep install --from-paths src --ignore-src -y \
    --skip-keys 'tdfloc gtsam_points gtsam robin kiss_matcher iridescence'"

echo ""
echo "=== All dependencies installed. Building workspace... ==="

# ── colcon build ──────────────────────────────────────────────────────────────
cd "$ROS2_WS"
bash -c "source /opt/ros/jazzy/setup.bash && \
  export CMAKE_PREFIX_PATH=\"$THIRDPARTY_DIR/install:\$CMAKE_PREFIX_PATH\" && \
  colcon build --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_WITH_CUDA=OFF \
  -DBUILD_WITH_VIEWER=OFF \
  -DBUILD_WITH_CV_BRIDGE=OFF"

echo ""
echo "=== Build complete ==="
echo "Run: export LD_LIBRARY_PATH=$THIRDPARTY_DIR/install/lib:\$LD_LIBRARY_PATH"
echo "     source $ROS2_WS/install/setup.bash"
