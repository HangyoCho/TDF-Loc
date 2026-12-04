#pragma once

#include <mutex>
#include <spdlog/spdlog.h>

#include <tdfloc/util/extension_module_ros2.hpp>
#include <tdfloc/odometry/estimation_frame.hpp>
#include <tdfloc/common/cloud_deskewing.hpp>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace tdfloc {

/// @brief Publishes the deskewed RAW (full-density) point cloud in the world frame
///        for downstream tasks (e.g. detection) that need original LiDAR density,
///        independent of GLIM's preprocess voxel size.
/// Optional spherical FoV crop in the LiDAR frame (azimuth h, elevation v).
class RawAlignedPublisher : public ExtensionModuleROS2 {
public:
  RawAlignedPublisher();
  ~RawAlignedPublisher();

  std::vector<GenericTopicSubscription::Ptr> create_subscriptions(rclcpp::Node& node) override;
  bool needs_wait() const override;

private:
  void on_update_new_frame(const EstimationFrame::ConstPtr& frame, bool corrected);

private:
  std::unique_ptr<CloudDeskewing> deskewing;

  rclcpp::Node* node_{nullptr};   // non-owning; valid for module lifetime
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr raw_aligned_pub;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr raw_aligned_corrected_pub;

  std::string map_frame_id;

  // FoV crop (LiDAR frame, 0=front, +y=left, +z=up)
  double hfov_min_deg, hfov_max_deg;
  double vfov_min_deg, vfov_max_deg;
  bool crop_enabled;

  // Distance filter (LiDAR frame, applied before FoV crop)
  double dist_near_thresh, dist_far_thresh;

  std::shared_ptr<spdlog::logger> logger;
  std::mutex mutex_;
};

}  // namespace tdfloc
