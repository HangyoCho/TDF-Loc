cmake_minimum_required(VERSION 3.16)
project(tdfloc_ros2 VERSION 1.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} "${CMAKE_CURRENT_LIST_DIR}/cmake")
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE "RelWithDebInfo" CACHE STRING "Choose the type of build." FORCE)
  set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Debug" "Release" "MinSizeRel" "RelWithDebInfo")
endif()

option(BUILD_WITH_CUDA "Build with GPU support" ON)
option(BUILD_WITH_VIEWER "Build with visualizer" ON)
option(BUILD_WITH_CV_BRIDGE "Build with cv_bridge which enables support for processing of camera images" ON)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

find_package(tdfloc REQUIRED)
find_package(Boost REQUIRED COMPONENTS program_options serialization iostreams)
find_package(MPI REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)

if(DEFINED TDFLOC_USE_OPENCV AND NOT TDFLOC_USE_OPENCV AND BUILD_WITH_CV_BRIDGE)
  message(WARNING "BUILD_WITH_CV_BRIDGE is disabled because tdfloc is not built with OpenCV.")
  set(BUILD_WITH_CV_BRIDGE OFF CACHE BOOL "tdfloc is not built with OpenCV" FORCE)
endif()

if(BUILD_WITH_CV_BRIDGE)
  add_definitions(-DBUILD_WITH_CV_BRIDGE)
endif()

if(BUILD_WITH_CUDA)
  add_definitions(-DBUILD_GTSAM_POINTS_GPU)
endif()

set(OLD_DISTRO "humble;galactic;foxy")
if($ENV{ROS_DISTRO} IN_LIST OLD_DISTRO)
  add_definitions(-DCV_BRIDGE_INCLUDE_H)
else()
  add_definitions(-DCV_BRIDGE_INCLUDE_HPP)
endif()

### tdfloc_ros2 ###
ament_auto_add_library(tdfloc_ros2 SHARED
  src/tdfloc_ros/tdfloc_ros.cpp
  src/tdfloc_ros/imu_prediction.cpp
  src/tdfloc_ros/ros_qos.cpp
)
target_include_directories(tdfloc_ros2 PUBLIC
  include
)
target_link_libraries(tdfloc_ros2
  tdfloc::tdfloc
)
rclcpp_components_register_nodes(tdfloc_ros2 "tdfloc::TDFLocROS")

ament_auto_add_library(rviz_viewer SHARED
  src/tdfloc_ros/rviz_viewer.cpp
)

### raw_aligned_publisher (ext: full-density deskewed cloud) ###
ament_auto_add_library(raw_aligned_publisher SHARED
  src/tdfloc_ext/raw_aligned_publisher.cpp
)
target_include_directories(raw_aligned_publisher PUBLIC include)
target_link_libraries(raw_aligned_publisher
  tdfloc::tdfloc
)

### imu_prediction is built into the node (tdfloc_ros2 lib), not an ext plugin. ###

### relocalize_panel (RViz plugin) ###
find_package(Qt5 REQUIRED COMPONENTS Widgets)
find_package(pluginlib REQUIRED)
find_package(rviz_common REQUIRED)

qt5_wrap_cpp(MOC_FILES include/tdfloc_ros/relocalize_panel.hpp)

ament_auto_add_library(relocalize_panel SHARED
  src/tdfloc_ros/relocalize_panel.cpp
  ${MOC_FILES}
)
target_include_directories(relocalize_panel PUBLIC include)
target_link_libraries(relocalize_panel Qt5::Widgets rviz_common::rviz_common)

pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

### tdfloc_rosnode ###
ament_auto_add_executable(tdfloc_rosnode
  src/tdfloc_rosnode.cpp
)
target_link_libraries(tdfloc_rosnode
  tdfloc_ros2
)

### tdfloc_rosbag ###
ament_auto_add_executable(tdfloc_rosbag
  src/tdfloc_rosbag.cpp
)
target_link_libraries(tdfloc_rosbag
  tdfloc_ros2
)

### validator_node ###
ament_auto_add_executable(validator_node
  src/validator_node.cpp
)
target_link_libraries(validator_node
  tdfloc_ros2
)

if(BUILD_WITH_VIEWER)
  ### offline_viewer ###
  ament_auto_add_executable(offline_viewer
    src/offline_viewer.cpp
  )
  target_include_directories(offline_viewer PUBLIC
    include
  )
  target_link_libraries(offline_viewer
    tdfloc::interactive_viewer
    Boost::program_options
  )

  ### map_editor ###
  ament_auto_add_executable(map_editor
    src/map_editor.cpp
  )
  target_link_libraries(map_editor
    tdfloc::map_editor
    Boost::program_options
  )
endif()

install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})

ament_auto_package()
