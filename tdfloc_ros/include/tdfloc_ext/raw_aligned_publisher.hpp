#pragma once

#include <mutex>
#include <spdlog/spdlog.h>

#include <tdfloc/util/extension_module_ros.hpp>
#include <tdfloc/odometry/estimation_frame.hpp>
#include <tdfloc/common/cloud_deskewing.hpp>

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

namespace tdfloc {

/// @brief Publishes the deskewed RAW (full-density) point cloud in the world frame
///        for downstream tasks (e.g. detection) that need original LiDAR density,
///        independent of TDF-Loc's preprocess voxel size.
/// Optional spherical FoV crop in the LiDAR frame (azimuth h, elevation v).
class RawAlignedPublisher : public ExtensionModuleROS {
public:
  RawAlignedPublisher();
  ~RawAlignedPublisher();

private:
  std::vector<GenericTopicSubscription::Ptr> create_subscriptions() override;
  bool needs_wait() const override;

  void on_update_new_frame(const EstimationFrame::ConstPtr& frame, bool corrected);

private:
  std::unique_ptr<CloudDeskewing> deskewing;

  ros::NodeHandle nh_;
  ros::Publisher raw_aligned_pub;
  ros::Publisher raw_aligned_corrected_pub;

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
