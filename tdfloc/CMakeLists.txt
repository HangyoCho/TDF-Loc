cmake_minimum_required(VERSION 3.16)
project(tdfloc VERSION 1.1.0 LANGUAGES C CXX)

# Align with package.xml build_type=catkin so devel/_setup_util.py is regenerated with the
# proper /opt/ros/noetic chain (ROS1 only). Without this, the plain-CMake configure bakes a
# broken CMAKE_PREFIX_PATH that wipes the ROS PYTHONPATH on the next `source devel/setup.bash`.
# ROS2 (ament/colcon) doesn't have this issue, so the call is gated.
if(DEFINED ENV{ROS_VERSION} AND $ENV{ROS_VERSION} EQUAL 1)
  find_package(catkin REQUIRED)
  catkin_package()
endif()

add_compile_options(-std=c++17)
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} "${CMAKE_CURRENT_LIST_DIR}/cmake")

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE "RelWithDebInfo" CACHE STRING "Choose the type of build." FORCE)
  set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Debug" "Release" "MinSizeRel" "RelWithDebInfo")
endif()

option(BUILD_WITH_CUDA "Build with GPU support" OFF)
option(BUILD_WITH_CUDA_MULTIARCH "Build with GPU cross-platform support" OFF)
option(BUILD_WITH_VIEWER "Build with visualizer" OFF)
option(BUILD_WITH_MARCH_NATIVE "Build with -march=native" OFF)
option(BUILD_WITH_OPENCV "Build with OpenCV to support camera images" OFF)

if(BUILD_WITH_MARCH_NATIVE)
  add_definitions(-march=native)
  add_definitions(-DBUILD_WITH_MARCH_NATIVE)
  set(CMAKE_C_FLAGS "-march=native ${CMAKE_C_FLAGS}")
  set(CMAKE_CXX_FLAGS "-march=native ${CMAKE_CXX_FLAGS}")
endif()

find_package(Boost REQUIRED serialization iostreams)
find_package(Eigen3 REQUIRED)
find_package(GTSAM 4.3 REQUIRED)
find_package(TBB REQUIRED)
find_package(gtsam_points 1.2.1 REQUIRED)
find_package(OpenMP REQUIRED)
find_package(spdlog REQUIRED)
find_package(MPI REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
# YAML configs (tdfloc/config/*.yaml, read by util/config.cpp).
# yaml-cpp >= 0.7 exports yaml-cpp::yaml-cpp; Focal's 0.6.2 exports a bare `yaml-cpp` target
# without include dirs (YAML_CPP_INCLUDE_DIR is set instead).
find_package(yaml-cpp REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
  set(TDFLOC_YAML_CPP_LIB yaml-cpp::yaml-cpp)
elseif(TARGET yaml-cpp)
  set(TDFLOC_YAML_CPP_LIB yaml-cpp)
else()
  set(TDFLOC_YAML_CPP_LIB ${YAML_CPP_LIBRARIES})
endif()

option(BUILD_WITH_KISS_MATCHER "Build with KISS-Matcher global relocalization" ON)
if(BUILD_WITH_KISS_MATCHER)
  # robin::robin is a transitive dependency of kiss_matcher not declared in its Config
  find_package(robin REQUIRED)
  # Prefer local fPIC build over system install
  set(KISS_MATCHER_PREFIX "${CMAKE_CURRENT_LIST_DIR}/../../kiss_matcher_install")
  list(PREPEND CMAKE_PREFIX_PATH "${KISS_MATCHER_PREFIX}")
  find_package(kiss_matcher REQUIRED)
  # Resolve to absolute path for config substitution
  get_filename_component(KISS_MATCHER_PREFIX "${KISS_MATCHER_PREFIX}" ABSOLUTE)
endif()

if(BUILD_WITH_VIEWER)
  find_package(Iridescence REQUIRED)
endif()

if(BUILD_WITH_OPENCV)
  set(TDFLOC_USE_OPENCV 1)
  find_package(OpenCV REQUIRED COMPONENTS core)
else()
  set(TDFLOC_USE_OPENCV 0)
endif()

#################
## ROS-related (catkin_package must come before add_library) ##
#################
if(DEFINED ENV{ROS_VERSION})
  if($ENV{ROS_VERSION} EQUAL 1)
    find_package(catkin REQUIRED)
    catkin_package(
      INCLUDE_DIRS include
      LIBRARIES tdfloc
    )
  endif()
endif()

###########
## Build ##
###########

# GPU-related
if(BUILD_WITH_CUDA)
  if(NOT GTSAM_POINTS_USE_CUDA)
    message(WARNING "gtsam_points is not built with CUDA!!")
    set(BUILD_WITH_CUDA OFF CACHE BOOL "gtsam_points is not built with CUDA" FORCE)
  else()
    # CUDA for our own kernel (GpuTDF, the GPU point-to-TDF query). Arch handling mirrors the
    # gtsam_points multiarch superbuild: real SASS per major arch + a PTX tail for newer GPUs.
    if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES OR CMAKE_CUDA_ARCHITECTURES STREQUAL "52")
      if(${CMAKE_VERSION} VERSION_GREATER_EQUAL "3.24.0")
        set(CMAKE_CUDA_ARCHITECTURES "all-major" CACHE STRING "CUDA architectures" FORCE)
      else()
        set(CMAKE_CUDA_ARCHITECTURES 75 80 87 89 90 CACHE STRING "CUDA architectures" FORCE)
      endif()
    endif()
    find_package(CUDAToolkit REQUIRED)
    enable_language(CUDA)
    set(CMAKE_CUDA_STANDARD 17)
    set(GPU_SRCS
      src/tdfloc/odometry/odometry_estimation_gpu.cpp
      src/tdfloc/odometry/localization_estimation_gpu.cpp
      src/tdfloc/odometry/gpu_tdf.cu
    )
  endif()
endif()
if(NOT BUILD_WITH_CUDA)
  # CPU-only build: the header-only point-to-TDF factor references GpuTDF, whose .cu is not
  # compiled here. Link an aborting stub; the CPU module only uses the CPU TDFPriorMap backend.
  set(GPU_SRCS src/tdfloc/odometry/gpu_tdf_stub.cpp)
endif()

add_library(tdfloc SHARED
  # util
  src/tdfloc/util/config.cpp
  src/tdfloc/util/logging.cpp
  src/tdfloc/util/export_factors.cpp
  src/tdfloc/util/time_keeper.cpp
  src/tdfloc/util/trajectory_manager.cpp
  src/tdfloc/util/extension_module.cpp
  src/tdfloc/util/load_module.cpp
  src/tdfloc/util/data_validator.cpp
  src/tdfloc/util/serialization.cpp
  src/tdfloc/util/debug.cpp
  # preprocess
  src/tdfloc/preprocess/callbacks.cpp
  src/tdfloc/preprocess/cloud_preprocessor.cpp
  # common process
  src/tdfloc/common/imu_integration.cpp
  src/tdfloc/common/cloud_deskewing.cpp
  src/tdfloc/common/cloud_covariance_estimation.cpp
  # odometry
  src/tdfloc/odometry/callbacks.cpp
  src/tdfloc/odometry/estimation_frame.cpp
  src/tdfloc/odometry/initial_state_estimation.cpp
  src/tdfloc/odometry/loose_initial_state_estimation.cpp
  src/tdfloc/odometry/odometry_estimation_base.cpp
  src/tdfloc/odometry/async_odometry_estimation.cpp
  src/tdfloc/odometry/odometry_estimation_imu.cpp
  src/tdfloc/odometry/odometry_estimation_ct.cpp
  src/tdfloc/odometry/odometry_estimation_cpu.cpp
  src/tdfloc/odometry/localization_estimation_cpu.cpp
  # mapping
  src/tdfloc/mapping/callbacks.cpp
  src/tdfloc/mapping/sub_map.cpp
  src/tdfloc/mapping/sub_mapping_base.cpp
  src/tdfloc/mapping/global_mapping_base.cpp
  src/tdfloc/mapping/async_sub_mapping.cpp
  src/tdfloc/mapping/async_global_mapping.cpp
  src/tdfloc/mapping/sub_mapping.cpp
  src/tdfloc/mapping/sub_mapping_passthrough.cpp
  src/tdfloc/mapping/global_mapping.cpp
  src/tdfloc/mapping/global_mapping_pose_graph.cpp
  # GPU-related
  ${GPU_SRCS}
)
target_include_directories(tdfloc PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/tdfloc>
  ${OpenCV_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${MPI_CXX_INCLUDE_PATH}
)
target_link_libraries(tdfloc
  Boost::boost
  Boost::serialization
  Boost::iostreams
  Eigen3::Eigen
  gtsam
  gtsam_points::gtsam_points
  TBB::tbb
  OpenMP::OpenMP_CXX
  spdlog::spdlog
  $<TARGET_NAME_IF_EXISTS:Iridescence::Iridescence>
  ${OpenCV_LIBRARIES}
  ${PCL_LIBRARIES}
  ${MPI_CXX_LIBRARIES}
  ${TDFLOC_YAML_CPP_LIB}
)
if(YAML_CPP_INCLUDE_DIR)
  target_include_directories(tdfloc PRIVATE ${YAML_CPP_INCLUDE_DIR})
endif()
if(BUILD_WITH_OPENCV)
  target_compile_definitions(tdfloc PUBLIC TDFLOC_USE_OPENCV)
endif()
if(BUILD_WITH_KISS_MATCHER)
  target_compile_definitions(tdfloc PUBLIC TDFLOC_USE_KISS_MATCHER)
  target_link_libraries(tdfloc kiss_matcher::kiss_matcher_core)
endif()
if(BUILD_WITH_CUDA)
  # gpu_tdf.cu: use the shared CUDA runtime (the one gtsam_points links), not a static copy.
  set_target_properties(tdfloc PROPERTIES CUDA_RUNTIME_LIBRARY Shared)
  target_link_libraries(tdfloc CUDA::cudart)
endif()
list(APPEND glim_LIBRARIES tdfloc)

# Create shared libraries for estimation modules
list(APPEND module_srcs
  src/tdfloc/odometry/odometry_estimation_ct_create.cpp
  src/tdfloc/odometry/odometry_estimation_cpu_create.cpp
  src/tdfloc/odometry/localization_estimation_cpu_create.cpp
  src/tdfloc/mapping/sub_mapping_create.cpp
  src/tdfloc/mapping/sub_mapping_passthrough_create.cpp
  src/tdfloc/mapping/global_mapping_create.cpp
  src/tdfloc/mapping/global_mapping_pose_graph_create.cpp
)
if(BUILD_WITH_CUDA)
  list(APPEND module_srcs
    src/tdfloc/odometry/odometry_estimation_gpu_create.cpp
    src/tdfloc/odometry/localization_estimation_gpu_create.cpp
  )
endif()

foreach(module_src IN LISTS module_srcs)
  get_filename_component(module_src_filename ${module_src} NAME_WE)
  string(REGEX REPLACE "_create" "" module_name ${module_src_filename})

  add_library(${module_name} SHARED
    ${module_src}
  )
  target_link_libraries(${module_name}
    tdfloc
  )
  list(APPEND glim_LIBRARIES ${module_name})
endforeach()


if(BUILD_WITH_VIEWER)
  # Standard viewer
  add_library(standard_viewer SHARED
    src/tdfloc/viewer/standard_viewer.cpp
    src/tdfloc/viewer/standard_viewer_mem.cpp
  )
  target_link_libraries(standard_viewer
    tdfloc
  )

  # Interactive viewer
  add_library(interactive_viewer SHARED
    src/tdfloc/viewer/interactive_viewer.cpp
    src/tdfloc/viewer/interactive/manual_loop_close_modal.cpp
    src/tdfloc/viewer/interactive/bundle_adjustment_modal.cpp
    src/tdfloc/viewer/offline_viewer.cpp
  )
  target_link_libraries(interactive_viewer
    tdfloc
  )

  # Map editor
  add_library(map_editor SHARED
    src/tdfloc/viewer/editor/map_cell.cpp
    src/tdfloc/viewer/editor/points_selector.cpp
    src/tdfloc/viewer/map_editor.cpp
  )
  target_link_libraries(map_editor
    tdfloc
  )

  # Memory monitor
  add_library(memory_monitor SHARED
    src/tdfloc/viewer/memory_monitor.cpp
  )
  target_link_libraries(memory_monitor
    tdfloc
  )

  list(APPEND glim_LIBRARIES standard_viewer interactive_viewer memory_monitor map_editor)
endif()

#############
## Install ##
#############

if(DEFINED ENV{ROS_VERSION})
  if($ENV{ROS_VERSION} EQUAL 1)
    # ROS1: install handled by catkin
    set(CMAKE_INSTALL_INCLUDEDIR "include/tdfloc")
    set(CMAKE_INSTALL_LIBDIR "lib")
    set(CMAKE_INSTALL_BINDIR "bin/glim")
    set(CMAKE_INSTALL_DATADIR "share/glim")
    set(CMAKE_CONFIG_INSTALL_DIR "share/glim")
  elseif($ENV{ROS_VERSION} EQUAL 2)
    set(CMAKE_INSTALL_INCLUDEDIR "include/tdfloc")
    set(CMAKE_INSTALL_LIBDIR "lib")
    set(CMAKE_INSTALL_BINDIR "bin/tdfloc")
    set(CMAKE_INSTALL_DATADIR "share/tdfloc")
    # ament installs the package config (tdflocConfig.cmake + CONFIG_EXTRAS glim-config.cmake)
    # to share/tdfloc/cmake/; glim-config.cmake includes ${CMAKE_CURRENT_LIST_DIR}/glim-targets.cmake,
    # so glim-targets.cmake must be exported to the same directory.
    set(CMAKE_CONFIG_INSTALL_DIR "share/tdfloc/cmake")
  else()
    message(FATAL_ERROR "Unsupported ROS version")
  endif()
else()
  include(GNUInstallDirs)
  set(CMAKE_CONFIG_INSTALL_DIR
    "${CMAKE_INSTALL_LIBDIR}/cmake/glim"
    CACHE PATH "Install directory for CMake config files"
  )
endif()

install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(TARGETS ${glim_LIBRARIES}
  EXPORT glim-targets
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
include(CMakePackageConfigHelpers)
install(EXPORT glim-targets
  FILE glim-targets.cmake
  NAMESPACE tdfloc::
  DESTINATION ${CMAKE_CONFIG_INSTALL_DIR}
)
configure_package_config_file(
  "${CMAKE_CURRENT_SOURCE_DIR}/cmake/glim-config.cmake.in"
  "${CMAKE_CURRENT_BINARY_DIR}/glim-config.cmake"
  INSTALL_DESTINATION ${CMAKE_CONFIG_INSTALL_DIR}
)
write_basic_package_version_file(
  "${CMAKE_CURRENT_BINARY_DIR}/glim-config-version.cmake"
  VERSION ${VERSION}
  COMPATIBILITY SameMajorVersion
)
install(FILES
  "${CMAKE_CURRENT_BINARY_DIR}/glim-config.cmake"
  "${CMAKE_CURRENT_BINARY_DIR}/glim-config-version.cmake"
  DESTINATION ${CMAKE_CONFIG_INSTALL_DIR}
)

#################
## ROS-related (install only, catkin_package already called above) ##
#################
if(DEFINED ENV{ROS_VERSION})
  if($ENV{ROS_VERSION} EQUAL 2)
    # ROS2
    find_package(ament_cmake REQUIRED)
    install(DIRECTORY config DESTINATION share/tdfloc)
    ament_export_include_directories(include ${EIGEN3_INCLUDE_DIR} ${OpenCV_INCLUDE_DIRS})
    ament_export_libraries(${glim_LIBRARIES} ${GTSAM_LIBRARIES} fmt spdlog::spdlog)
    ament_export_targets(glim-targets HAS_LIBRARY_TARGET)
    ament_package(CONFIG_EXTRAS "cmake/glim-config.cmake.in")
  elseif($ENV{ROS_VERSION} EQUAL 1)
    # ROS1: catkin_package already called above, just install config
    install(DIRECTORY config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
  endif()
endif()
