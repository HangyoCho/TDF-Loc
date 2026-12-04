#include <iostream>
#include <spdlog/spdlog.h>
#include <rclcpp/rclcpp.hpp>

#include <tdfloc_ros/tdfloc_ros.hpp>
#include <tdfloc/util/config.hpp>
#include <tdfloc/util/extension_module_ros2.hpp>

// Mirror the ROS1 tdfloc_rosnode behavior: on shutdown, drain the pipeline and
// save the global PCD only when dump_on_unload is true. Both `dump_on_unload`
// and `dump_path` are declared inside TDFLocROS, so we just read them back here.
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  // Don't enable automatically_declare_parameters_from_overrides — TDFLocROS
  // declares its own params explicitly, and turning it on would cause
  // ParameterAlreadyDeclaredException when launch passes overrides.

  auto glim = std::make_shared<tdfloc::TDFLocROS>(options);

  rclcpp::spin(glim);

  bool dump_on_unload = false;
  std::string dump_path;
  glim->get_parameter<bool>("dump_on_unload", dump_on_unload);
  glim->get_parameter<std::string>("dump_path", dump_path);

  if (dump_on_unload && !dump_path.empty()) {
    spdlog::info("[tdfloc_rosnode] draining pipeline and finishing global mapping optimization");
    glim->wait(true);
    spdlog::info("[tdfloc_rosnode] saving global map PCD to {}", dump_path);
    glim->save(dump_path);
    spdlog::info("[tdfloc_rosnode] save done");
  }

  rclcpp::shutdown();
  return 0;
}
