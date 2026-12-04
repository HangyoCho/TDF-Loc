#pragma once

#include <any>
#include <deque>
#include <mutex>
#include <memory>
#include <vector>
#include <unordered_set>
#include <Eigen/Core>
#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#ifdef BUILD_WITH_CV_BRIDGE
#include <image_transport/image_transport.hpp>
#include <sensor_msgs/msg/image.hpp>
#endif

namespace tdfloc {
class TimeKeeper;
class CloudPreprocessor;
class AsyncOdometryEstimation;
class AsyncSubMapping;
class AsyncGlobalMapping;
class ImuPrediction;

class ExtensionModule;
class GenericTopicSubscription;

class TDFLocROS : public rclcpp::Node {
public:
  TDFLocROS(const rclcpp::NodeOptions& options);
  ~TDFLocROS();

  bool needs_wait();
  void timer_callback();

  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg);
#ifdef BUILD_WITH_CV_BRIDGE
  void image_callback(const sensor_msgs::msg::Image::ConstSharedPtr msg);
#endif
  size_t points_callback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);

  void initial_pose_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg);
  void global_map_callback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);

  void wait(bool auto_quit = false);
  void save(const std::string& path);

  const std::vector<std::shared_ptr<GenericTopicSubscription>>& extension_subscriptions();

private:
  std::unique_ptr<tdfloc::TimeKeeper> time_keeper;
  std::unique_ptr<tdfloc::CloudPreprocessor> preprocessor;

  std::shared_ptr<tdfloc::AsyncOdometryEstimation> odometry_estimation;
  std::unique_ptr<tdfloc::AsyncSubMapping> sub_mapping;
  std::unique_ptr<tdfloc::AsyncGlobalMapping> global_mapping;

  // Built-in IMU prediction (fixed-rate base_odom/imu_odom publisher; not an ext plugin).
  std::unique_ptr<tdfloc::ImuPrediction> imu_prediction;

  bool keep_raw_points;
  double imu_time_offset;
  double points_time_offset;
  double acc_scale;

  // Adaptive KF for IMU acceleration filtering (handles saturation/spikes
  // without explicit thresholds via innovation-driven adaptive R)
  double acc_kf_tau;
  double acc_kf_Q;
  double acc_kf_R_base;
  double acc_kf_innov_scale;
  Eigen::Vector3d gravity_estimate;
  Eigen::Vector3d acc_kf_state;
  Eigen::Matrix3d acc_kf_cov;
  double last_imu_stamp;

  bool dump_on_unload;
  std::string dump_path;

  // Incremental voxel map — legacy point-accumulate at current pose
  struct VoxelKey {
    int x, y, z;
    bool operator==(const VoxelKey& o) const { return x == o.x && y == o.y && z == o.z; }
  };
  struct VoxelKeyHash {
    size_t operator()(const VoxelKey& k) const {
      return std::hash<int64_t>()(((int64_t)k.x * 73856093) ^ ((int64_t)k.y * 19349669) ^ ((int64_t)k.z * 83492791));
    }
  };
  std::mutex accumulated_points_mutex;
  std::unordered_set<VoxelKey, VoxelKeyHash> voxel_set_;
  std::vector<Eigen::Vector3f> accumulated_points;
  int pcd_save_interval_;
  int scan_count_;
  double pcd_voxel_size_;
  double inv_voxel_size_;
  bool use_legacy_pcd_accumulate_;

  std::string intensity_field, ring_field;

  // Extension modules
  std::vector<std::shared_ptr<ExtensionModule>> extension_modules;
  std::vector<std::shared_ptr<GenericTopicSubscription>> extension_subs;

  // ROS-related
  rclcpp::TimerBase::SharedPtr timer;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr points_sub;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr global_map_sub;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr kiss_matcher_refresh_sub;

  // on-demand PCD save via service (rosservice call /tdfloc_ros/save in ROS1)
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_srv_;
  void saveCb(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
              std::shared_ptr<std_srvs::srv::Trigger::Response> res);

#ifdef BUILD_WITH_CV_BRIDGE
  image_transport::Subscriber image_sub;
#endif
};

}  // namespace tdfloc
