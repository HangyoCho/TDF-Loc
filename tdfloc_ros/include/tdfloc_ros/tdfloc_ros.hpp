#pragma once

#include <any>
#include <deque>
#include <mutex>
#include <memory>
#include <vector>
#include <unordered_set>
#include <Eigen/Core>
#include <ros/ros.h>

#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <std_srvs/Trigger.h>

#include <dynamic_reconfigure/server.h>
#include <tdfloc_ros/KissMatcherConfig.h>

#ifdef BUILD_WITH_CV_BRIDGE
#include <image_transport/image_transport.h>
#include <sensor_msgs/Image.h>
#endif

namespace tdfloc {
class TimeKeeper;
class CloudPreprocessor;
class AsyncOdometryEstimation;
class AsyncSubMapping;
class AsyncGlobalMapping;

class ExtensionModule;
class GenericTopicSubscription;
class IMUPredictionModule;

class TDFLocROS {
public:
  TDFLocROS(ros::NodeHandle& nh, ros::NodeHandle& pnh);
  ~TDFLocROS();

  bool needs_wait();
  void timer_callback(const ros::TimerEvent& event);

  void imu_callback(const sensor_msgs::Imu::ConstPtr& msg);
#ifdef BUILD_WITH_CV_BRIDGE
  void image_callback(const sensor_msgs::Image::ConstPtr& msg);
#endif
  size_t points_callback(const sensor_msgs::PointCloud2::ConstPtr& msg);

  void initial_pose_callback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg);
  void global_map_callback(const sensor_msgs::PointCloud2::ConstPtr& msg);

  void wait(bool auto_quit = false);
  void save(const std::string& path);

  const std::vector<std::shared_ptr<GenericTopicSubscription>>& extension_subscriptions();

private:
  std::unique_ptr<tdfloc::TimeKeeper> time_keeper;
  std::unique_ptr<tdfloc::CloudPreprocessor> preprocessor;

  std::shared_ptr<tdfloc::AsyncOdometryEstimation> odometry_estimation;
  std::unique_ptr<tdfloc::AsyncSubMapping> sub_mapping;
  std::unique_ptr<tdfloc::AsyncGlobalMapping> global_mapping;

  // Handle to the IMU prediction extension module, so imu_callback can drive its forward
  // prediction directly on the ROS thread (decoupled from the odometry worker).
  std::shared_ptr<tdfloc::IMUPredictionModule> imu_pred_module_;

  bool keep_raw_points;
  double imu_time_offset;
  double points_time_offset;
  double acc_scale;

  // Adaptive KF for IMU acceleration filtering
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

  // Incremental voxel map (one point per voxel)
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
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Timer timer;
  ros::Subscriber imu_sub;
  ros::Subscriber points_sub;
  ros::Subscriber initial_pose_sub;
  ros::Subscriber global_map_sub;
  ros::Subscriber kiss_matcher_refresh_sub;

  // Dynamic reconfigure (rqt_reconfigure) server for live KISS-Matcher tuning
  std::unique_ptr<dynamic_reconfigure::Server<tdfloc_ros::KissMatcherConfig>> kiss_matcher_cfg_server_;
  void kiss_matcher_reconfigure_callback(tdfloc_ros::KissMatcherConfig& config, uint32_t level);

  // on-demand PCD save via service (no shutdown needed)
  ros::ServiceServer save_srv_;
  bool saveCb(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res);

#ifdef BUILD_WITH_CV_BRIDGE
  image_transport::Subscriber image_sub;
#endif
};

}  // namespace tdfloc
