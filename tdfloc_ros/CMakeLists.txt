cmake_minimum_required(VERSION 3.16)
project(tdfloc_ros VERSION 1.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} "${CMAKE_CURRENT_LIST_DIR}/cmake")
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE "RelWithDebInfo" CACHE STRING "Choose the type of build." FORCE)
  set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Debug" "Release" "MinSizeRel" "RelWithDebInfo")
endif()

option(BUILD_WITH_CUDA "Build with GPU support" OFF)
option(BUILD_WITH_VIEWER "Build with visualizer" OFF)
option(BUILD_WITH_CV_BRIDGE "Build with cv_bridge" OFF)

# Find catkin packages
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rosbag
  cv_bridge
  image_transport
  nav_msgs
  sensor_msgs
  geometry_msgs
  tf2_ros
  std_srvs
  rviz
  pluginlib
  roslib
  dynamic_reconfigure
  tdfloc
)

# Dynamic reconfigure (rqt_reconfigure)
#   KissMatcher.cfg : global relocalization knobs
#   MiniMapViz.cfg  : map-frame z slab for the mini viz clouds
generate_dynamic_reconfigure_options(
  cfg/KissMatcher.cfg
  cfg/MiniMapViz.cfg
)

# Find non-catkin packages
find_package(tdfloc REQUIRED)
find_package(Boost REQUIRED COMPONENTS program_options serialization iostreams)
find_package(MPI REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

if(DEFINED TDFLOC_USE_OPENCV AND NOT TDFLOC_USE_OPENCV AND BUILD_WITH_CV_BRIDGE)
  message(WARNING "BUILD_WITH_CV_BRIDGE is disabled because tdfloc is not built with OpenCV.")
  set(BUILD_WITH_CV_BRIDGE OFF CACHE BOOL "tdfloc is not built with OpenCV" FORCE)
endif()

if(BUILD_WITH_CV_BRIDGE)
  add_definitions(-DBUILD_WITH_CV_BRIDGE)
  add_definitions(-DCV_BRIDGE_INCLUDE_H)
endif()

if(BUILD_WITH_CUDA)
  add_definitions(-DBUILD_GTSAM_POINTS_GPU)
endif()

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES tdfloc_ros rviz_viewer relocalize_panel
  CATKIN_DEPENDS
    roscpp rosbag cv_bridge image_transport
    nav_msgs sensor_msgs geometry_msgs
    tf2_ros std_srvs rviz pluginlib roslib dynamic_reconfigure
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${MPI_CXX_INCLUDE_PATH}
)

### tdfloc_ros ###
add_library(tdfloc_ros SHARED
  src/tdfloc_ros/tdfloc_ros.cpp
)
target_link_libraries(tdfloc_ros
  ${catkin_LIBRARIES}
)
# Ensure the dynamic_reconfigure config header is generated before building
add_dependencies(tdfloc_ros ${PROJECT_NAME}_gencfg)

### rviz_viewer ###
add_library(rviz_viewer SHARED
  src/tdfloc_ros/rviz_viewer.cpp
)
target_link_libraries(rviz_viewer
  ${catkin_LIBRARIES}
)
# Generated dynamic_reconfigure header (tdfloc_ros/MiniMapVizConfig.h) must build first.
add_dependencies(rviz_viewer ${PROJECT_NAME}_gencfg)

### imu_prediction (from glim_ext) ###
add_library(imu_prediction SHARED
  src/tdfloc_ext/imu_prediction_module.cpp
)
target_include_directories(imu_prediction PUBLIC include)
target_link_libraries(imu_prediction
  ${catkin_LIBRARIES}
)

### raw_aligned_publisher (custom glim_ext) ###
add_library(raw_aligned_publisher SHARED
  src/tdfloc_ext/raw_aligned_publisher.cpp
)
target_include_directories(raw_aligned_publisher PUBLIC include)
target_link_libraries(raw_aligned_publisher
  ${catkin_LIBRARIES}
)

### relocalize_panel (RViz plugin) ###
qt5_wrap_cpp(MOC_FILES include/tdfloc_ros/relocalize_panel.hpp)

add_library(relocalize_panel SHARED
  src/tdfloc_ros/relocalize_panel.cpp
  ${MOC_FILES}
)
target_include_directories(relocalize_panel PUBLIC include)
target_link_libraries(relocalize_panel
  Qt5::Widgets
  ${catkin_LIBRARIES}
)

### tdfloc_rosnode ###
add_executable(tdfloc_rosnode
  src/tdfloc_rosnode.cpp
)
target_link_libraries(tdfloc_rosnode
  tdfloc_ros
  rviz_viewer
  imu_prediction
  ${catkin_LIBRARIES}
)

### tdfloc_rosbag ###
add_executable(tdfloc_rosbag
  src/tdfloc_rosbag.cpp
)
target_link_libraries(tdfloc_rosbag
  tdfloc_ros
  rviz_viewer
  imu_prediction
  ${catkin_LIBRARIES}
)

### validator_node ###
add_executable(validator_node
  src/validator_node.cpp
)
target_link_libraries(validator_node
  ${catkin_LIBRARIES}
)

if(BUILD_WITH_VIEWER)
  ### offline_viewer ###
  add_executable(offline_viewer
    src/offline_viewer.cpp
  )
  target_include_directories(offline_viewer PUBLIC include)
  target_link_libraries(offline_viewer
    tdfloc::interactive_viewer
    Boost::program_options
  )

  ### map_editor ###
  add_executable(map_editor
    src/map_editor.cpp
  )
  target_link_libraries(map_editor
    tdfloc::map_editor
    Boost::program_options
  )
endif()

# Install
install(TARGETS tdfloc_ros rviz_viewer imu_prediction raw_aligned_publisher relocalize_panel
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)

install(TARGETS tdfloc_rosnode tdfloc_rosbag validator_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(DIRECTORY launch rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(FILES plugin_description.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
