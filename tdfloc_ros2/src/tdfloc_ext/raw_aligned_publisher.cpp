#include <tdfloc_ext/raw_aligned_publisher.hpp>

#include <tdfloc/util/config.hpp>
#include <tdfloc/util/logging.hpp>
#include <tdfloc/odometry/callbacks.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

namespace tdfloc {

RawAlignedPublisher::RawAlignedPublisher() : logger(create_module_logger("rawpub")) {
  logger->info("Starting RawAlignedPublisher (full-density deskewed cloud in world frame)");

  deskewing.reset(new CloudDeskewing);

  const Config config_ros(GlobalConfig::get_config_path("config_ros"));
  map_frame_id = config_ros.param<std::string>("tdfloc_ros", "map_frame_id", "map");

  // FoV crop config (LiDAR frame, x=front, y=left, z=up)
  // azimuth: atan2(y, x) in deg, range [-180, +180]; 0 = front, +90 = left, ±180 = back
  // elevation: atan2(z, sqrt(x^2+y^2)) in deg, range [-90, +90] (RSAIRY hemisphere ~ [0, 90])
  // Defaults pass everything.
  hfov_min_deg = config_ros.param<double>("tdfloc_ros", "raw_aligned_hfov_min_deg", -180.0);
  hfov_max_deg = config_ros.param<double>("tdfloc_ros", "raw_aligned_hfov_max_deg", 180.0);
  vfov_min_deg = config_ros.param<double>("tdfloc_ros", "raw_aligned_vfov_min_deg", -90.0);
  vfov_max_deg = config_ros.param<double>("tdfloc_ros", "raw_aligned_vfov_max_deg", 90.0);
  crop_enabled = !(hfov_min_deg <= -180.0 && hfov_max_deg >= 180.0 &&
                   vfov_min_deg <= -90.0 && vfov_max_deg >= 90.0);
  if (crop_enabled) {
    logger->info("FoV crop enabled  H[{}, {}] deg  V[{}, {}] deg",
                 hfov_min_deg, hfov_max_deg, vfov_min_deg, vfov_max_deg);
  }

  // Distance filter (LiDAR frame, applied before FoV crop)
  dist_near_thresh = config_ros.param<double>("tdfloc_ros", "raw_aligned_dist_near_thresh", 0.5);
  dist_far_thresh  = config_ros.param<double>("tdfloc_ros", "raw_aligned_dist_far_thresh",  60.0);
  logger->info("Distance filter: [{}, {}] m", dist_near_thresh, dist_far_thresh);

  // Register callbacks. on_new_frame fires immediately per scan;
  // on_update_new_frame fires later when the frame leaves the smoothing window.
  OdometryEstimationCallbacks::on_new_frame.add(
    [this](const EstimationFrame::ConstPtr& frame) { on_update_new_frame(frame, false); });
  OdometryEstimationCallbacks::on_update_new_frame.add(
    [this](const EstimationFrame::ConstPtr& frame) { on_update_new_frame(frame, true); });
}

RawAlignedPublisher::~RawAlignedPublisher() {
  logger->info("RawAlignedPublisher stopped");
}

std::vector<GenericTopicSubscription::Ptr> RawAlignedPublisher::create_subscriptions(rclcpp::Node& node) {
  // ROS2: this is the only place we get access to the node, so create the
  // publishers here. The function name is "subscriptions" but we have none —
  // we just piggyback on it for setup. Topics are created on the parent node
  // namespace so they appear as /tdfloc_ros/raw_aligned_points by default.
  node_ = &node;
  raw_aligned_pub           = node.create_publisher<sensor_msgs::msg::PointCloud2>("~/raw_aligned_points", 5);
  raw_aligned_corrected_pub = node.create_publisher<sensor_msgs::msg::PointCloud2>("~/raw_aligned_points_corrected", 5);
  logger->info("Publishers ready: {}/raw_aligned_points  {}/raw_aligned_points_corrected",
               node.get_fully_qualified_name(), node.get_fully_qualified_name());
  return {};
}

bool RawAlignedPublisher::needs_wait() const {
  return false;
}

void RawAlignedPublisher::on_update_new_frame(const EstimationFrame::ConstPtr& frame, bool corrected) {
  std::lock_guard<std::mutex> lock(mutex_);

  if (!node_) {
    return;
  }
  if (!frame || !frame->raw_frame) {
    return;
  }
  const auto& raw = frame->raw_frame->raw_points;
  if (!raw || raw->size() == 0) {
    return;
  }

  auto& pub_ref = corrected ? raw_aligned_corrected_pub : raw_aligned_pub;
  if (!pub_ref || pub_ref->get_subscription_count() == 0) {
    return;
  }

  // 1. Deskew raw points using IMU-rate trajectory if available, else const-velocity fallback
  std::vector<Eigen::Vector4d> deskewed;
  const Eigen::Isometry3d T_imu_lidar = frame->T_lidar_imu.inverse();

  if (frame->imu_rate_trajectory.cols() > 1) {
    std::vector<double> imu_times;
    std::vector<Eigen::Isometry3d> imu_poses;
    imu_times.reserve(frame->imu_rate_trajectory.cols());
    imu_poses.reserve(frame->imu_rate_trajectory.cols());
    for (int i = 0; i < frame->imu_rate_trajectory.cols(); ++i) {
      const auto col = frame->imu_rate_trajectory.col(i);
      imu_times.push_back(col(0));
      Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
      T.translation() = col.segment<3>(1);
      T.linear() = Eigen::Quaterniond(col(7), col(4), col(5), col(6)).normalized().toRotationMatrix();
      imu_poses.push_back(T);
    }
    deskewed = deskewing->deskew(T_imu_lidar, imu_times, imu_poses,
                                 raw->stamp, raw->times, raw->points);
  } else {
    // Fallback: zero velocity (effectively no deskew)
    deskewed = deskewing->deskew(T_imu_lidar,
                                 Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                                 raw->times, raw->points);
  }

  // 2. Optional FoV crop (in LiDAR frame, before transform to world)
  std::vector<Eigen::Vector4d> kept_pts;
  std::vector<float> kept_intensities;
  kept_pts.reserve(deskewed.size());
  const bool has_intensity = raw->intensities.size() == raw->points.size();
  if (has_intensity) kept_intensities.reserve(deskewed.size());

  const double hmin = hfov_min_deg, hmax = hfov_max_deg;
  const double vmin = vfov_min_deg, vmax = vfov_max_deg;
  const double near_sq = dist_near_thresh * dist_near_thresh;
  const double far_sq  = dist_far_thresh  * dist_far_thresh;
  for (size_t i = 0; i < deskewed.size(); ++i) {
    const auto& p = deskewed[i];
    // Distance filter (NaN-safe via squaredNorm head<3>)
    const double r2 = p.x()*p.x() + p.y()*p.y() + p.z()*p.z();
    if (!std::isfinite(r2) || r2 < near_sq || r2 > far_sq) continue;
    if (crop_enabled) {
      const double az = std::atan2(p.y(), p.x()) * 180.0 / M_PI;  // [-180, 180]
      const double el = std::atan2(p.z(), std::sqrt(p.x()*p.x() + p.y()*p.y())) * 180.0 / M_PI;
      if (az < hmin || az > hmax) continue;
      if (el < vmin || el > vmax) continue;
    }
    kept_pts.push_back(p);
    if (has_intensity) kept_intensities.push_back(static_cast<float>(raw->intensities[i]));
  }

  if (kept_pts.empty()) {
    return;
  }

  // 3. Transform to world (T_world_lidar = T_world_imu * T_imu_lidar)
  const Eigen::Isometry3d T_world_lidar = frame->T_world_imu * T_imu_lidar;

  pcl::PointCloud<pcl::PointXYZI> world_cloud;
  world_cloud.reserve(kept_pts.size());
  for (size_t i = 0; i < kept_pts.size(); ++i) {
    const Eigen::Vector4d pw = T_world_lidar * kept_pts[i];
    pcl::PointXYZI pt;
    pt.x = static_cast<float>(pw.x());
    pt.y = static_cast<float>(pw.y());
    pt.z = static_cast<float>(pw.z());
    pt.intensity = has_intensity ? kept_intensities[i] : 0.0f;
    world_cloud.push_back(pt);
  }

  sensor_msgs::msg::PointCloud2 msg;
  pcl::toROSMsg(world_cloud, msg);
  // Convert frame->stamp (double seconds) to builtin_interfaces::msg::Time
  const int64_t sec = static_cast<int64_t>(frame->stamp);
  const uint32_t nsec = static_cast<uint32_t>((frame->stamp - sec) * 1e9);
  msg.header.stamp.sec = static_cast<int32_t>(sec);
  msg.header.stamp.nanosec = nsec;
  msg.header.frame_id = map_frame_id;
  pub_ref->publish(msg);
}

}  // namespace tdfloc

extern "C" tdfloc::ExtensionModule* create_extension_module() {
  return new tdfloc::RawAlignedPublisher();
}
