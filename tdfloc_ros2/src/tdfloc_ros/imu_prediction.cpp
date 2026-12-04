#include <tdfloc_ros/imu_prediction.hpp>

#include <chrono>

#include <tdfloc/util/config.hpp>
#include <tdfloc/util/logging.hpp>
#include <tdfloc/odometry/callbacks.hpp>

namespace tdfloc {

namespace {
inline rclcpp::Time from_sec(double t) {
  const int64_t sec = static_cast<int64_t>(t);
  const uint32_t nsec = static_cast<uint32_t>((t - sec) * 1e9);
  return rclcpp::Time(static_cast<int32_t>(sec), nsec);
}
}  // namespace

ImuPrediction::ImuPrediction(rclcpp::Node* node) : node_(node), logger(create_module_logger("imupred")) {
  logger->info("Starting IMU prediction (built-in, ROS2)");

  // GTSAM preintegration
  auto imu_params = gtsam::PreintegrationParams::MakeSharedU();
  imu_params->accelerometerCovariance = gtsam::Matrix3::Identity() * 1e-3;
  imu_params->gyroscopeCovariance = gtsam::Matrix3::Identity() * 1e-4;
  imu_params->integrationCovariance = gtsam::Matrix3::Identity() * 1e-8;
  integration = std::make_unique<gtsam::PreintegratedImuMeasurements>(imu_params);

  // Frames
  const Config config_ros(GlobalConfig::get_config_path("config_ros"));
  imu_frame_id = config_ros.param<std::string>("tdfloc_ros", "imu_frame_id", "imu");
  base_frame_id = config_ros.param<std::string>("tdfloc_ros", "base_frame_id", "base_link");
  odom_frame_id = config_ros.param<std::string>("tdfloc_ros", "odom_frame_id", "odom");
  map_frame_id = config_ros.param<std::string>("tdfloc_ros", "map_frame_id", "map");

  // T_base_imu = T_base_lidar * T_lidar_imu (works with any IMU orientation)
  const Config config_sensors(GlobalConfig::get_config_path("config_sensors"));
  const auto T_base_lidar_vec = config_sensors.param<std::vector<double>>("sensors", "T_base_lidar", {0, 0, 0, 0, 0, 0, 1});
  Eigen::Isometry3d T_base_lidar = Eigen::Isometry3d::Identity();
  T_base_lidar.translation() = Eigen::Vector3d(T_base_lidar_vec[0], T_base_lidar_vec[1], T_base_lidar_vec[2]);
  T_base_lidar.linear() = Eigen::Quaterniond(T_base_lidar_vec[6], T_base_lidar_vec[3], T_base_lidar_vec[4], T_base_lidar_vec[5]).normalized().toRotationMatrix();

  const auto T_lidar_imu_vec = config_sensors.param<std::vector<double>>("sensors", "T_lidar_imu", {0, 0, 0, 0, 0, 0, 1});
  Eigen::Isometry3d T_lidar_imu_ext = Eigen::Isometry3d::Identity();
  T_lidar_imu_ext.translation() = Eigen::Vector3d(T_lidar_imu_vec[0], T_lidar_imu_vec[1], T_lidar_imu_vec[2]);
  T_lidar_imu_ext.linear() = Eigen::Quaterniond(T_lidar_imu_vec[6], T_lidar_imu_vec[3], T_lidar_imu_vec[4], T_lidar_imu_vec[5]).normalized().toRotationMatrix();

  T_base_imu = T_base_lidar * T_lidar_imu_ext;

  // Fixed wall-clock OUTPUT rate. Prediction is updated per-IMU (low latency); publishing
  // happens on a steady wall-clock grid at this rate so the output never bursts or stutters.
  const Config config_imu_pred(GlobalConfig::get_config_path("config_imu_prediction"));
  const double publish_rate = config_imu_pred.param<double>("imu_prediction", "publish_rate", 50.0);
  publish_period_ = 1.0 / publish_rate;

  // Publishers (under the node namespace, matching the previous ext module's topics)
  pred_odom_pub = node_->create_publisher<nav_msgs::msg::Odometry>("~/imu_odom", 500);
  pred_pose_pub = node_->create_publisher<geometry_msgs::msg::PoseStamped>("~/imu_pose", 500);
  base_odom_pub = node_->create_publisher<nav_msgs::msg::Odometry>("~/base_odom", 500);
  base_pose_pub = node_->create_publisher<geometry_msgs::msg::PoseStamped>("~/base_pose", 500);

  // Re-anchor on each freshly optimized frame (fires on the odometry worker thread).
  OdometryEstimationCallbacks::on_update_new_frame.add([this](const EstimationFrame::ConstPtr& frame) { this->on_update_new_frame(frame); });

  // Start the fixed-rate wall-clock publisher thread.
  publish_running_ = true;
  publish_thread_ = std::thread(&ImuPrediction::publish_loop, this);

  logger->info("IMU prediction ready (publish rate: {} Hz, base_frame: {})", publish_rate, base_frame_id);
}

ImuPrediction::~ImuPrediction() {
  publish_running_ = false;
  if (publish_thread_.joinable()) {
    publish_thread_.join();
  }
  logger->info("IMU prediction stopped");
}

void ImuPrediction::predict_imu(double stamp, const Eigen::Vector3d& linear_acc, const Eigen::Vector3d& angular_vel) {
  std::lock_guard<std::mutex> lock(mutex_);

  last_angular_vel_ = angular_vel;  // latest gyro, emitted as odom twist.angular by publish_loop

  if (last_frame && pred_frame) {
    integration->integrateMeasurement(linear_acc, angular_vel, stamp - pred_frame->stamp);

    const gtsam::NavState nav_world_imu(gtsam::Pose3(last_frame->T_world_imu.matrix()), last_frame->v_world_imu);
    const gtsam::NavState pred_nav_world_imu = integration->predict(nav_world_imu, gtsam::imuBias::ConstantBias(last_frame->imu_bias));

    pred_frame->stamp = stamp;
    pred_frame->T_world_imu = Eigen::Isometry3d(pred_nav_world_imu.pose().matrix());
    pred_frame->v_world_imu = pred_nav_world_imu.velocity();
    // NOTE: do NOT publish here. publish_loop() emits on a steady wall-clock grid.
  }

  Eigen::Matrix<double, 7, 1> imu_data;
  imu_data << stamp, linear_acc.x(), linear_acc.y(), linear_acc.z(), angular_vel.x(), angular_vel.y(), angular_vel.z();
  imu_queue.emplace_back(imu_data);
}

void ImuPrediction::on_update_new_frame(const EstimationFrame::ConstPtr& frame) {
  std::lock_guard<std::mutex> lock(mutex_);

  last_frame = frame;
  pred_frame = frame->clone_wo_points();

  const gtsam::imuBias::ConstantBias imu_bias(frame->imu_bias);
  integration->resetIntegrationAndSetBias(imu_bias);

  gtsam::NavState nav_world_imu(gtsam::Pose3(frame->T_world_imu.matrix()), frame->v_world_imu);

  // Reintegrate all IMU measurements since the frame.
  int remove_loc = 0;
  int num_integrated = 0;
  double integrated_time = frame->stamp;

  for (size_t i = 0; i + 1 < imu_queue.size(); i++) {
    const auto& curr_imu = imu_queue[i];
    const auto& next_imu = imu_queue[i + 1];

    if (next_imu(0) <= frame->stamp) {
      remove_loc = i + 1;
      continue;
    }

    const double dt = next_imu(0) - integrated_time;
    if (dt < 1e-6) {
      continue;
    }

    num_integrated++;
    const auto& a = curr_imu.block<3, 1>(1, 0);
    const auto& w = curr_imu.block<3, 1>(4, 0);
    integration->integrateMeasurement(a, w, dt);

    const auto pred_nav_world_imu = integration->predict(nav_world_imu, imu_bias);

    integrated_time = next_imu(0);
    pred_frame->stamp = next_imu(0);
    pred_frame->T_world_imu = Eigen::Isometry3d(pred_nav_world_imu.pose().matrix());
    pred_frame->v_world_imu = pred_nav_world_imu.velocity();
  }

  imu_queue.erase(imu_queue.begin(), imu_queue.begin() + remove_loc);

  if (num_integrated > 0) {
    logger->debug("Reintegrated {} IMU measurements for frame at {:.3f}", num_integrated, frame->stamp);
  }
}

void ImuPrediction::publish_pred_frame(const EstimationFrame::ConstPtr& frame) {
  // Rate is governed by publish_loop()'s wall-clock grid; publish unconditionally here.
  const auto stamp = from_sec(frame->stamp);
  const Eigen::Quaterniond quat(frame->T_world_imu.linear());

  // imu_odom
  {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = map_frame_id;
    odom.child_frame_id = imu_frame_id;
    odom.pose.pose.position.x = frame->T_world_imu.translation().x();
    odom.pose.pose.position.y = frame->T_world_imu.translation().y();
    odom.pose.pose.position.z = frame->T_world_imu.translation().z();
    odom.pose.pose.orientation.x = quat.x();
    odom.pose.pose.orientation.y = quat.y();
    odom.pose.pose.orientation.z = quat.z();
    odom.pose.pose.orientation.w = quat.w();

    const Eigen::Vector3d v_body = frame->T_world_imu.linear().transpose() * frame->v_world_imu;
    odom.twist.twist.linear.x = v_body.x();
    odom.twist.twist.linear.y = v_body.y();
    odom.twist.twist.linear.z = v_body.z();
    odom.twist.twist.angular.x = last_angular_vel_.x();
    odom.twist.twist.angular.y = last_angular_vel_.y();
    odom.twist.twist.angular.z = last_angular_vel_.z();
    pred_odom_pub->publish(odom);
  }

  // imu_pose
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = stamp;
    pose.header.frame_id = map_frame_id;
    pose.pose.position.x = frame->T_world_imu.translation().x();
    pose.pose.position.y = frame->T_world_imu.translation().y();
    pose.pose.position.z = frame->T_world_imu.translation().z();
    pose.pose.orientation.x = quat.x();
    pose.pose.orientation.y = quat.y();
    pose.pose.orientation.z = quat.z();
    pose.pose.orientation.w = quat.w();
    pred_pose_pub->publish(pose);
  }

  // base_link odom/pose: T_world_base = T_world_imu * T_imu_base
  {
    const Eigen::Isometry3d T_world_base = frame->T_world_imu * T_base_imu.inverse();
    const Eigen::Quaterniond base_quat(T_world_base.linear());

    nav_msgs::msg::Odometry base_odom;
    base_odom.header.stamp = stamp;
    base_odom.header.frame_id = map_frame_id;
    base_odom.child_frame_id = base_frame_id;
    base_odom.pose.pose.position.x = T_world_base.translation().x();
    base_odom.pose.pose.position.y = T_world_base.translation().y();
    base_odom.pose.pose.position.z = T_world_base.translation().z();
    base_odom.pose.pose.orientation.x = base_quat.x();
    base_odom.pose.pose.orientation.y = base_quat.y();
    base_odom.pose.pose.orientation.z = base_quat.z();
    base_odom.pose.pose.orientation.w = base_quat.w();

    const Eigen::Vector3d v_base = T_world_base.linear().transpose() * frame->v_world_imu;
    base_odom.twist.twist.linear.x = v_base.x();
    base_odom.twist.twist.linear.y = v_base.y();
    base_odom.twist.twist.linear.z = v_base.z();
    const Eigen::Vector3d w_base = T_base_imu.linear() * last_angular_vel_;
    base_odom.twist.twist.angular.x = w_base.x();
    base_odom.twist.twist.angular.y = w_base.y();
    base_odom.twist.twist.angular.z = w_base.z();
    base_odom_pub->publish(base_odom);

    geometry_msgs::msg::PoseStamped base_pose;
    base_pose.header.stamp = stamp;
    base_pose.header.frame_id = map_frame_id;
    base_pose.pose = base_odom.pose.pose;
    base_pose_pub->publish(base_pose);
  }
}

void ImuPrediction::publish_loop() {
  // Steady wall-clock grid: emit the latest prediction every publish_period_ seconds,
  // independent of the IMU input cadence and the worker thread. sleep_until keeps the grid
  // from drifting even if a publish is briefly late.
  const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(publish_period_));
  auto next = std::chrono::steady_clock::now();

  while (publish_running_) {
    next += period;
    std::this_thread::sleep_until(next);

    std::lock_guard<std::mutex> lock(mutex_);
    if (last_frame && pred_frame) {
      publish_pred_frame(pred_frame);  // brief: reads pred_frame + last_angular_vel_ under lock
    }
  }
}

}  // namespace tdfloc
