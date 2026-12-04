cmake_minimum_required(VERSION 3.16)
project(glim_thirdparty LANGUAGES C CXX)

# ─────────────────────────────────────────────────────────────────────────────
# Superbuild: build all GLIM third-party dependencies via ExternalProject_Add
#
# Usage:
#   cd src/tdfloc/thirdparty
#   mkdir -p build && cd build
#   cmake .. -DCMAKE_BUILD_TYPE=Release
#   make -j$(nproc)
#
# All libraries are installed into ${INSTALL_PREFIX} (default: ../install).
# ─────────────────────────────────────────────────────────────────────────────

include(ExternalProject)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(INSTALL_PREFIX "${CMAKE_CURRENT_SOURCE_DIR}/install"
    CACHE PATH "Installation prefix for all third-party libraries")

set(NUM_JOBS "4" CACHE STRING "Number of parallel build jobs")

# CUDA for gtsam_points (GPU VGICP). Default OFF (CPU superbuild). When ON, gtsam_points is
# built UNIVERSAL via its BUILD_WITH_CUDA_MULTIARCH path (CMAKE_CUDA_ARCHITECTURES="all-major":
# real SASS for every major arch + a compute_<max> PTX tail). The PTX tail lets newer GPUs with
# no matching SASS (e.g. Blackwell sm_120) run via the driver's JIT. NOTE: do NOT pass a
# semicolon CMAKE_CUDA_ARCHITECTURES list through ExternalProject CMAKE_ARGS — the ';' splits
# into separate args and only the first arch survives (drops the PTX tail -> no kernel on sm_120).
option(SUPERBUILD_WITH_CUDA "Build gtsam_points with CUDA (universal multiarch)" OFF)

# Detect the CUDA toolkit up front so the GPU/CPU decision is explicit and fails fast
# (instead of erroring deep inside gtsam_points' nvcc invocation).
if(SUPERBUILD_WITH_CUDA)
  find_package(CUDAToolkit QUIET)
  if(NOT CUDAToolkit_FOUND)
    message(FATAL_ERROR
      "[superbuild] SUPERBUILD_WITH_CUDA=ON but no CUDA toolkit (nvcc) was found. "
      "Build inside the CUDA devel image (docker/Dockerfile.noetic.cuda) or install the "
      "CUDA toolkit, or set -DSUPERBUILD_WITH_CUDA=OFF for a CPU-only build.")
  endif()
  message(STATUS "[superbuild] CUDA: ENABLED -> gtsam_points GPU VGICP, universal multiarch "
                 "(all-major real SASS + PTX tail). nvcc ${CUDAToolkit_VERSION} "
                 "(${CUDAToolkit_NVCC_EXECUTABLE})")
else()
  message(STATUS "[superbuild] CUDA: DISABLED -> CPU gtsam_points. "
                 "Pass -DSUPERBUILD_WITH_CUDA=ON to build GPU VGICP.")
endif()

# Common CMake arguments shared across projects
set(COMMON_CMAKE_ARGS
  -DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}
  -DCMAKE_INSTALL_PREFIX=${INSTALL_PREFIX}
  -DCMAKE_PREFIX_PATH=${INSTALL_PREFIX}
  -DCMAKE_POSITION_INDEPENDENT_CODE=ON
)

# ── 1. GTSAM 4.3a0 ──────────────────────────────────────────────────────────
ExternalProject_Add(gtsam_ep
  SOURCE_DIR    ${CMAKE_CURRENT_SOURCE_DIR}/gtsam
  CMAKE_ARGS
    ${COMMON_CMAKE_ARGS}
    -DGTSAM_USE_SYSTEM_EIGEN=ON
    -DGTSAM_WITH_TBB=OFF
    -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF
    -DGTSAM_BUILD_UNSTABLE=ON
    -DGTSAM_BUILD_TESTS=OFF
    -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF
  BUILD_COMMAND   cmake --build . --parallel ${NUM_JOBS}
  INSTALL_COMMAND cmake --build . --target install
)

# ── 2. ROBIN v1.2.4 ─────────────────────────────────────────────────────────
ExternalProject_Add(robin_ep
  SOURCE_DIR    ${CMAKE_CURRENT_SOURCE_DIR}/ROBIN
  CMAKE_ARGS
    ${COMMON_CMAKE_ARGS}
  BUILD_COMMAND   cmake --build . --parallel ${NUM_JOBS}
  INSTALL_COMMAND cmake --build . --target install
)

# ── 3. gtsam_points (depends on GTSAM) ──────────────────────────────────────
ExternalProject_Add(gtsam_points_ep
  SOURCE_DIR    ${CMAKE_CURRENT_SOURCE_DIR}/gtsam_points
  DEPENDS       gtsam_ep
  CMAKE_ARGS
    ${COMMON_CMAKE_ARGS}
    -DBUILD_WITH_CUDA=${SUPERBUILD_WITH_CUDA}
    # Universal arch via gtsam_points' own multiarch path -> "all-major" (real SASS per major
    # + compute_<max> PTX tail). Single token, so no ExternalProject ';'-splitting issue.
    -DBUILD_WITH_CUDA_MULTIARCH=${SUPERBUILD_WITH_CUDA}
    -DBUILD_WITH_OPENMP=ON
    -DBUILD_WITH_TBB=ON
  BUILD_COMMAND   cmake --build . --parallel ${NUM_JOBS}
  INSTALL_COMMAND cmake --build . --target install
)

# ── 4. KISS-Matcher (depends on ROBIN) ───────────────────────────────────────
ExternalProject_Add(kiss_matcher_ep
  SOURCE_DIR    ${CMAKE_CURRENT_SOURCE_DIR}/KISS-Matcher/cpp/kiss_matcher
  DEPENDS       robin_ep
  CMAKE_ARGS
    ${COMMON_CMAKE_ARGS}
    -DUSE_SYSTEM_ROBIN=ON
    -DUSE_SYSTEM_TBB=ON
    -DUSE_SYSTEM_EIGEN3=ON
  BUILD_COMMAND   cmake --build . --parallel ${NUM_JOBS}
  INSTALL_COMMAND cmake --build . --target install
)
