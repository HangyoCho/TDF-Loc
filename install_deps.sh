#!/bin/bash
# Native (non-Docker) dependency install + build on Ubuntu 20.04 / ROS Noetic.
# Expects this repository to be cloned into <catkin_ws>/src/.
set -e
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CATKIN_WS="$(cd "$REPO_DIR/../.." && pwd)"

echo "=== TDF-Loc ROS1 Dependency Installer ==="
echo "Repository: $REPO_DIR"
echo "Catkin workspace: $CATKIN_WS"

# ── apt packages ──────────────────────────────────────────────────────────────
sudo apt update && sudo apt install -y \
  build-essential cmake git \
  ros-noetic-pcl-ros ros-noetic-pcl-conversions \
  ros-noetic-tf2-ros ros-noetic-tf2-eigen \
  ros-noetic-cv-bridge ros-noetic-image-transport \
  libomp-dev libtbb-dev libboost-all-dev liblz4-dev libflann-dev \
  libfmt-dev libspdlog-dev libopenmpi-dev libyaml-cpp-dev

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

echo ""
echo "=== All dependencies installed. Building workspace... ==="

# ── catkin_make ────────────────────────────────────────────────────────────────
cd "$CATKIN_WS"
bash -c "source /opt/ros/noetic/setup.bash && \
  export CMAKE_PREFIX_PATH=\"$THIRDPARTY_DIR/install:\$CMAKE_PREFIX_PATH\" && \
  catkin_make \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_WITH_CUDA=OFF \
  -DBUILD_WITH_VIEWER=OFF \
  -DBUILD_WITH_CV_BRIDGE=ON"

echo ""
echo "=== Build complete ==="
echo "Run: export LD_LIBRARY_PATH=$THIRDPARTY_DIR/install/lib:\$LD_LIBRARY_PATH"
echo "     source $CATKIN_WS/devel/setup.bash"
