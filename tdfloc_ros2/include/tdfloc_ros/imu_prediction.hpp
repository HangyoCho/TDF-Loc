#pragma once

#include <deque>
#include <mutex>
#include <atomic>
#include <thread>
#include <memory>
#include <string>

#include <spdlog/spdlog.h>
#include <Eigen/Core>
#include <Eigen/Geometry>

#include <tdfloc/odometry/estimation_frame.hpp>

#include <gtsam/navigation/NavState.h>
#include <gtsam/navigation/ImuFactor.h>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

namespace tdfloc {

/// @brief IMU prediction, built into the TDF-Loc ROS2 node (NOT an extension plugin).
///
/// Forward-integrates IMU measurements from the last optimized anchor frame using
/// GTSAM's PreintegratedImuMeasurements to produce a low-latency pose prediction.
/// predict_imu() is driven DIRECTLY from the node's IMU callback (ROS thread), so the
/// prediction never gets starved behind the heavy VGICP localization on the worker thread.
///
/// Output (imu_odom / imu_pose / base_odom / base_pose) is emitted on a steady wall-clock
/// grid by publish_loop() at config_imu_prediction.publish_rate, so bursty IMU delivery
/// (rosbag) or a busy worker can't make the output stutter or burst.
class ImuPrediction {
public:
  /// @param node  non-owning; publishers are created under this node's namespace.
  explicit ImuPrediction(rclcpp::Node* node);
  ~ImuPrediction();

  // Forward-integrate one IMU sample and update the prediction. Call from the IMU callback.
  void predict_imu(double stamp, const Eigen::Vector3d& linear_acc, const Eigen::Vector3d& angular_vel);

private:
  // Re-anchor on a freshly optimized frame (fires on the odometry worker thread).
  void on_update_new_frame(const EstimationFrame::ConstPtr& frame);
  void publish_pred_frame(const EstimationFrame::ConstPtr& frame);
  void publish_loop();

private:
  std::deque<Eigen::Matrix<double, 7, 1>> imu_queue;                 // (t, ax, ay, az, wx, wy, wz)
  std::unique_ptr<gtsam::PreintegratedImuMeasurements> integration;  // since the last frame
  EstimationFrame::ConstPtr last_frame;
  EstimationFrame::Ptr pred_frame;

  rclcpp::Node* node_{nullptr};  // non-owning
  std::string imu_frame_id;
  std::string base_frame_id;
  std::string odom_frame_id;
  std::string map_frame_id;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pred_odom_pub;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pred_pose_pub;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr base_odom_pub;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr base_pose_pub;

  Eigen::Isometry3d T_base_imu;  // T_base_lidar * T_lidar_imu

  std::shared_ptr<spdlog::logger> logger;
  std::mutex mutex_;

  // Fixed-rate wall-clock publisher
  double publish_period_;  // [s] = 1 / publish_rate
  std::atomic<bool> publish_running_;
  std::thread publish_thread_;
  Eigen::Vector3d last_angular_vel_ = Eigen::Vector3d::Zero();  // latest gyro, for odom twist.angular
};

}  // namespace tdfloc
