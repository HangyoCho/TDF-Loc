#pragma once

#include <deque>
#include <atomic>
#include <thread>
#include <spdlog/spdlog.h>

#include <tdfloc/util/extension_module_ros.hpp>
#include <tdfloc/util/concurrent_vector.hpp>
#include <tdfloc/odometry/estimation_frame.hpp>

#include <gtsam/navigation/NavState.h>
#include <gtsam/navigation/ImuFactor.h>

#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseStamped.h>
#include <tf2_ros/transform_broadcaster.h>

#include <mutex> 

namespace tdfloc {

/// @brief IMU prediction module for ROS1 (ported from tdfloc_ext)
/// A module that predicts the current state of the IMU by integrating the IMU measurements
/// since the last point cloud frame using GTSAM's PreintegratedImuMeasurements.
class IMUPredictionModule : public ExtensionModuleROS {
public:
  IMUPredictionModule();
  ~IMUPredictionModule();

  void setup_ros(ros::NodeHandle& nh);

  // Forward-integrate one IMU sample from the last optimized anchor and update the prediction.
  // Called DIRECTLY from tdfloc_ros's IMU callback (ROS thread), NOT from the odometry worker,
  // so the prediction stays fresh even while the worker is busy with VGICP. Publishing is
  // handled separately by the wall-clock publish_loop().
  void predict_imu(const double stamp, const Eigen::Vector3d& linear_acc, const Eigen::Vector3d& angular_vel);

private:
  std::vector<GenericTopicSubscription::Ptr> create_subscriptions() override;
  bool needs_wait() const override;

  void on_update_new_frame(const EstimationFrame::ConstPtr& frame);

  void publish_pred_frame(const EstimationFrame::ConstPtr& frame);

  // Fixed-rate wall-clock publish loop. Decouples the OUTPUT cadence from the IMU input
  // cadence: prediction is updated per-IMU (on_insert_imu, low latency), but base_odom/odom
  // are emitted here on a steady wall-clock grid so bursty IMU delivery (rosbag) or a busy
  // worker thread can't make the output stutter/burst. No divergence guard: it simply
  // publishes the latest prediction.
  void publish_loop();

private:
  // Input and output queues
  std::deque<Eigen::Matrix<double, 7, 1>> imu_queue;                 // (t, ax, ay, az, wx, wy, wz)
  std::unique_ptr<gtsam::PreintegratedImuMeasurements> integration;  // Integration since the last frame
  EstimationFrame::ConstPtr last_frame;
  EstimationFrame::Ptr pred_frame;

  // ROS-related
  ros::NodeHandle nh_;
  std::string imu_frame_id;
  std::string base_frame_id;
  std::string odom_frame_id;
  std::string map_frame_id;

  double min_publish_interval;
  double last_publish_time;
  ros::Publisher pred_odom_pub;
  ros::Publisher pred_pose_pub;
  ros::Publisher base_odom_pub;
  ros::Publisher base_pose_pub;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // IMU-to-base_link extrinsic
  Eigen::Isometry3d T_base_imu;

  // logging
  std::shared_ptr<spdlog::logger> logger;

  std::mutex mutex_;

  // Fixed-rate output publisher (wall-clock thread)
  double publish_period_;            // [s] wall-clock publish interval (1 / publish rate)
  std::atomic<bool> publish_running_;
  std::thread publish_thread_;
  Eigen::Vector3d last_angular_vel_ = Eigen::Vector3d::Zero();  // latest gyro, for odom twist.angular

};

}  // namespace tdfloc
