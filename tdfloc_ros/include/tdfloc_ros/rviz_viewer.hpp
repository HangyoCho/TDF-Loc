#pragma once

#include <any>
#include <atomic>
#include <thread>
#include <chrono>

#include <Eigen/Geometry>
#include <ros/ros.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>

#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_srvs/Trigger.h>
#include <std_srvs/Empty.h>

#include <dynamic_reconfigure/server.h>
#include <tdfloc_ros/MiniMapVizConfig.h>

#include <tdfloc/odometry/estimation_frame.hpp>
#include <tdfloc/mapping/sub_map.hpp>
#include <tdfloc/util/extension_module.hpp>
#include <tdfloc/util/extension_module_ros.hpp>

namespace spdlog {
class logger;
}

namespace tdfloc {

class TrajectoryManager;

class RvizViewer : public ExtensionModuleROS {
public:
  RvizViewer();
  ~RvizViewer();

  virtual std::vector<GenericTopicSubscription::Ptr> create_subscriptions() override;

  void setup_ros(ros::NodeHandle& nh);

private:
  void set_callbacks();
  void odometry_new_frame(const EstimationFrame::ConstPtr& new_frame, bool corrected);
  void globalmap_on_update_submaps(const std::vector<SubMap::Ptr>& submaps);
  void invoke(const std::function<void()>& task);

  void spin_once();

  bool relocalize_callback(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res);
  void mini_map_reconfigure_callback(tdfloc_ros::MiniMapVizConfig& config, uint32_t level);
  // Crop the cached prior map to the map-frame absolute z band and publish (latched).
  void publish_mini_prior_map();
  // Publish a set of map-frame points on the given publisher.
  void publish_points(ros::Publisher& pub, const std::vector<Eigen::Vector4d>& points, double stamp);

private:
  std::atomic_bool kill_switch;
  std::thread thread;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;

  ros::Time last_globalmap_pub_time;

  std::string imu_frame_id;
  std::string lidar_frame_id;
  std::string base_frame_id;
  std::string odom_frame_id;
  std::string map_frame_id;
  bool publish_imu2lidar;
  double tf_time_offset;

  ros::Publisher points_pub;
  ros::Publisher aligned_points_pub;
  ros::Publisher map_pub;
  ros::Publisher prior_map_pub;
  // Lightweight visualization clouds: robot-relative z slab of the prior map / aligned scan.
  ros::Publisher mini_prior_map_pub;
  ros::Publisher mini_aligned_points_corrected_pub;

  ros::Publisher odom_pub;
  ros::Publisher pose_pub;

  ros::Publisher points_corrected_pub;
  ros::Publisher aligned_points_corrected_pub;

  ros::Publisher odom_corrected_pub;
  ros::Publisher pose_corrected_pub;

  ros::Publisher imu_rate_odom_pub;
  ros::Publisher imu_rate_pose_pub;

  ros::Subscriber initialpose_sub;
  ros::Subscriber nav_goal_sub;
  ros::ServiceServer relocalize_srv;

  // Mini-map visualization, live-tunable via rqt_reconfigure. Both clouds are cropped in the
  // MAP frame (absolute z), but each keeps its own band so the prior map and the live scan
  // can show different layers.
  std::unique_ptr<dynamic_reconfigure::Server<tdfloc_ros::MiniMapVizConfig>> mini_map_cfg_server_;
  std::atomic<bool> mini_prior_enable_{true};
  std::atomic<double> mini_prior_z_min_{-0.5};
  std::atomic<double> mini_prior_z_max_{1.0};
  std::atomic<bool> mini_scan_enable_{true};
  std::atomic<double> mini_scan_z_min_{-0.5};
  std::atomic<double> mini_scan_z_max_{1.0};
  // Full prior map (map frame), cached so the mini slab can be re-cropped when params change.
  std::mutex prior_map_mutex_;
  std::vector<Eigen::Vector4d> prior_map_points_;

  ros::NodeHandle nh_;

  std::mutex trajectory_mutex;
  std::unique_ptr<TrajectoryManager> trajectory;

  std::vector<gtsam_points::PointCloud::ConstPtr> submaps;

  std::mutex invoke_queue_mutex;
  std::vector<std::function<void()>> invoke_queue;

  // Auto relocalize after N frames
  bool auto_relocalize_ = false;
  std::atomic<bool> relocalize_done_{false};
  std::atomic<bool> relocalize_in_progress_{false};
  Eigen::Isometry3d T_imu_base_;
  int auto_relocalize_frames_ = 20;
  int frame_count_ = 0;

  std::shared_ptr<spdlog::logger> logger;
};
}  // namespace tdfloc
