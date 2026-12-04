#include <iostream>
#include <spdlog/spdlog.h>
#include <ros/ros.h>

#include <tdfloc_ros/tdfloc_ros.hpp>
#include <tdfloc/util/config.hpp>
#include <tdfloc/util/extension_module_ros.hpp>

int main(int argc, char** argv) {
  ros::init(argc, argv, "tdfloc_ros");

  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  std::string dump_path;
  bool dump_on_unload = false;
  pnh.param<std::string>("dump_path", dump_path, std::string("/tmp/dump"));
  pnh.param<bool>("dump_on_unload", dump_on_unload, false);

  auto node = std::make_shared<tdfloc::TDFLocROS>(nh, pnh);

  ros::spin();

  if (dump_on_unload && !dump_path.empty()) {
    spdlog::info("[tdfloc_rosnode] draining pipeline and finishing global mapping optimization");
    node->wait(true);
    spdlog::info("[tdfloc_rosnode] saving global map PCD to {}", dump_path);
    node->save(dump_path);
    spdlog::info("[tdfloc_rosnode] save done");
  }

  return 0;
}
