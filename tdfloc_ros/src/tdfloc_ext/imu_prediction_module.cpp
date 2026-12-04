#include <tdfloc_ext/imu_prediction_module.hpp>

#include <chrono>

#include <tdfloc/util/config.hpp>
#include <tdfloc/util/logging.hpp>
#include <tdfloc/odometry/callbacks.hpp>
#include <tdfloc/util/ros_cloud_converter.hpp>

namespace tdfloc {

IMUPredictionModule::IMUPredictionModule() : logger(create_module_logger("imupred")) {
  logger->info("Starting IMU prediction module (ROS1)");

  // Initialize GTSAM PreintegratedImuMeasurements
  auto imu_params = gtsam::PreintegrationParams::MakeSharedU();
  imu_params->accelerometerCovariance = gtsam::Matrix3::Identity() * 1e-3;
  imu_params->gyroscopeCovariance = gtsam::Matrix3::Identity() * 1e-4;
  imu_params->integrationCovariance = gtsam::Matrix3::Identity() * 1e-8;
  integration = std::make_unique<gtsam::PreintegratedImuMeasurements>(imu_params);

  // Load config
  const Config config_ros(GlobalConfig::get_config_path("config_ros"));
  imu_frame_id = config_ros.param<std::string>("tdfloc_ros", "imu_frame_id", "imu");
  base_frame_id = config_ros.param<std::string>("tdfloc_ros", "base_frame_id", "base_link");
  odom_frame_id = config_ros.param<std::string>("tdfloc_ros", "odom_frame_id", "odom");
  map_frame_id = config_ros.param<std::string>("tdfloc_ros", "map_frame_id", "map");

  // Compute T_base_imu = T_base_lidar * T_lidar_imu (works with any IMU orientation)
  const Config config_sensors(GlobalConfig::get_config_path("config_sensors"));
  const auto T_base_lidar_vec = config_sensors.param<std::vector<double>>(
    "sensors", "T_base_lidar", {0, 0, 0, 0, 0, 0, 1});
  Eigen::Isometry3d T_base_lidar = Eigen::Isometry3d::Identity();
  T_base_lidar.translation() = Eigen::Vector3d(T_base_lidar_vec[0], T_base_lidar_vec[1], T_base_lidar_vec[2]);
  T_base_lidar.linear() = Eigen::Quaterniond(T_base_lidar_vec[6], T_base_lidar_vec[3], T_base_lidar_vec[4], T_base_lidar_vec[5]).normalized().toRotationMatrix();

  const auto T_lidar_imu_vec = config_sensors.param<std::vector<double>>(
    "sensors", "T_lidar_imu", {0, 0, 0, 0, 0, 0, 1});
  Eigen::Isometry3d T_lidar_imu_ext = Eigen::Isometry3d::Identity();
  T_lidar_imu_ext.translation() = Eigen::Vector3d(T_lidar_imu_vec[0], T_lidar_imu_vec[1], T_lidar_imu_vec[2]);
  T_lidar_imu_ext.linear() = Eigen::Quaterniond(T_lidar_imu_vec[6], T_lidar_imu_vec[3], T_lidar_imu_vec[4], T_lidar_imu_vec[5]).normalized().toRotationMatrix();

  T_base_imu = T_base_lidar * T_lidar_imu_ext;

  // Load IMU prediction config
  const Config config_imu_pred(GlobalConfig::get_config_path("config_imu_prediction"));
  // Fixed wall-clock OUTPUT rate. Prediction is updated per-IMU (low latency); publishing
  // happens on a steady wall-clock grid at this rate so the output never bursts or stutters
  // regardless of bursty IMU delivery (rosbag) or a busy worker thread.
  const double publish_rate = config_imu_pred.param<double>("imu_prediction", "publish_rate", 50.0);
  publish_period_ = 1.0 / publish_rate;
  min_publish_interval = 0.0;  // (legacy, unused: rate is now governed by the wall-clock thread)
  last_publish_time = 0.0;

  // Re-anchor callback (fires on the odometry worker thread): refreshes the optimized
  // pose/vel/bias the prediction extrapolates from. The forward prediction itself is NOT
  // registered on on_insert_imu (which fires on the worker thread, behind the heavy VGICP
  // localization in AsyncOdometryEstimation's queue). Instead predict_imu() is driven directly
  // from tdfloc_ros's IMU callback on the ROS thread, so the prediction never gets starved.
  OdometryEstimationCallbacks::on_update_new_frame.add(
    [this](const EstimationFrame::ConstPtr& frame) {
      this->on_update_new_frame(frame);
    });

  // Create ROS node handle and publishers directly in constructor
  ros::NodeHandle nh("~");
  pred_odom_pub = nh.advertise<nav_msgs::Odometry>("imu_odom", 500);
  pred_pose_pub = nh.advertise<geometry_msgs::PoseStamped>("imu_pose", 500);
  base_odom_pub = nh.advertise<nav_msgs::Odometry>("base_odom", 500);
  base_pose_pub = nh.advertise<geometry_msgs::PoseStamped>("base_pose", 500);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>();

  // Start the fixed-rate wall-clock publisher thread (publishers are advertised above).
  publish_running_ = true;
  publish_thread_ = std::thread(&IMUPredictionModule::publish_loop, this);

  logger->info("IMU prediction module ready (publish rate: {} Hz, base_frame: {})", publish_rate, base_frame_id);
}

IMUPredictionModule::~IMUPredictionModule() {
  publish_running_ = false;
  if (publish_thread_.joinable()) {
    publish_thread_.join();
  }
  logger->info("IMU prediction module stopped");
}

std::vector<GenericTopicSubscription::Ptr> IMUPredictionModule::create_subscriptions() {
  return {};
}

void IMUPredictionModule::setup_ros(ros::NodeHandle& nh) {
  nh_ = nh;

  // Create publishers
  pred_odom_pub = nh_.advertise<nav_msgs::Odometry>("imu_odom", 500);
  pred_pose_pub = nh_.advertise<geometry_msgs::PoseStamped>("imu_pose", 500);
  base_odom_pub = nh_.advertise<nav_msgs::Odometry>("base_odom", 500);
  base_pose_pub = nh_.advertise<geometry_msgs::PoseStamped>("base_pose", 500);

  logger->info("ROS publishers created (imu_odom + base_odom)");
}

bool IMUPredictionModule::needs_wait() const {
  return false;
}

void IMUPredictionModule::predict_imu(
  const double stamp,
  const Eigen::Vector3d& linear_acc,
  const Eigen::Vector3d& angular_vel) {

  std::lock_guard<std::mutex> lock(mutex_);

  last_angular_vel_ = angular_vel;  // latest gyro, emitted as odom twist.angular by publish_loop

  if (last_frame && pred_frame) {
    integration->integrateMeasurement(linear_acc, angular_vel, stamp - pred_frame->stamp);

    const gtsam::NavState nav_world_imu(
      gtsam::Pose3(last_frame->T_world_imu.matrix()),
      last_frame->v_world_imu);

    const gtsam::NavState pred_nav_world_imu = integration->predict(
      nav_world_imu,
      gtsam::imuBias::ConstantBias(last_frame->imu_bias));

    pred_frame->stamp = stamp;
    pred_frame->T_world_imu = Eigen::Isometry3d(pred_nav_world_imu.pose().matrix());
    pred_frame->v_world_imu = pred_nav_world_imu.velocity();

    // NOTE: do NOT publish here. Publishing is done on a steady wall-clock grid in
    // publish_loop() so the output cadence is decoupled from the (bursty) IMU input.
  }

  // Store IMU measurement for later reintegration
  Eigen::Matrix<double, 7, 1> imu_data;
  imu_data << stamp, linear_acc.x(), linear_acc.y(), linear_acc.z(),
              angular_vel.x(), angular_vel.y(), angular_vel.z();
  imu_queue.emplace_back(imu_data);
}

void IMUPredictionModule::on_update_new_frame(const EstimationFrame::ConstPtr& frame) {
  std::lock_guard<std::mutex> lock(mutex_);

#if 0  // [reanchor] disabled. Re-enable to log the re-anchor snap / extrapolation horizon /
       // anchor velocity (diagnoses base_odom slide as worker latency vs integration error).
  if (pred_frame) {
    const double horizon = pred_frame->stamp - frame->stamp;
    const double snap = (pred_frame->T_world_imu.translation() - frame->T_world_imu.translation()).norm();
    logger->debug(
      "[reanchor] horizon={:.3f}s snap={:.3f}m v_anchor={:.2f}m/s v_pred={:.2f}m/s queue={}",
      horizon, snap, frame->v_world_imu.norm(), pred_frame->v_world_imu.norm(), imu_queue.size());
  }
#endif

  last_frame = frame;
  pred_frame = frame->clone_wo_points();

  const gtsam::imuBias::ConstantBias imu_bias(frame->imu_bias);
  integration->resetIntegrationAndSetBias(imu_bias);

  gtsam::NavState nav_world_imu(gtsam::Pose3(frame->T_world_imu.matrix()), frame->v_world_imu);

  // Reintegrate all IMU measurements since the frame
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

  // Remove old IMU measurements
  imu_queue.erase(imu_queue.begin(), imu_queue.begin() + remove_loc);

  if (num_integrated > 0) {
    logger->debug("Reintegrated {} IMU measurements for frame at {:.3f}", num_integrated, frame->stamp);
  }
}

void IMUPredictionModule::publish_pred_frame(const EstimationFrame::ConstPtr& frame) {
  // Rate is governed by publish_loop()'s wall-clock grid; publish unconditionally here.
  const auto stamp = from_sec(frame->stamp);
  const Eigen::Quaterniond quat(frame->T_world_imu.linear());

  // Publish odometry (always publish, don't check subscribers)
  {
    nav_msgs::Odometry odom;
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

    // Velocity in body frame
    const Eigen::Vector3d v_body = frame->T_world_imu.linear().transpose() * frame->v_world_imu;
    odom.twist.twist.linear.x = v_body.x();
    odom.twist.twist.linear.y = v_body.y();
    odom.twist.twist.linear.z = v_body.z();

    // Angular velocity (latest gyro, IMU frame). Not bias-corrected.
    odom.twist.twist.angular.x = last_angular_vel_.x();
    odom.twist.twist.angular.y = last_angular_vel_.y();
    odom.twist.twist.angular.z = last_angular_vel_.z();

    pred_odom_pub.publish(odom);
  }

  // Publish pose (always publish, don't check subscribers)
  {
    geometry_msgs::PoseStamped pose;
    pose.header.stamp = stamp;
    pose.header.frame_id = map_frame_id;

    pose.pose.position.x = frame->T_world_imu.translation().x();
    pose.pose.position.y = frame->T_world_imu.translation().y();
    pose.pose.position.z = frame->T_world_imu.translation().z();
    pose.pose.orientation.x = quat.x();
    pose.pose.orientation.y = quat.y();
    pose.pose.orientation.z = quat.z();
    pose.pose.orientation.w = quat.w();

    pred_pose_pub.publish(pose);
  }

  // Publish base_link odom/pose (T_world_base = T_world_imu * T_imu_base)
  {
    const Eigen::Isometry3d T_world_base = frame->T_world_imu * T_base_imu.inverse();
    const Eigen::Quaterniond base_quat(T_world_base.linear());

    nav_msgs::Odometry base_odom;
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

    // Velocity in base_link frame
    const Eigen::Vector3d v_base = T_world_base.linear().transpose() * frame->v_world_imu;
    base_odom.twist.twist.linear.x = v_base.x();
    base_odom.twist.twist.linear.y = v_base.y();
    base_odom.twist.twist.linear.z = v_base.z();

    // Angular velocity (latest gyro) rotated from IMU into the base_link frame. Not bias-corrected.
    const Eigen::Vector3d w_base = T_base_imu.linear() * last_angular_vel_;
    base_odom.twist.twist.angular.x = w_base.x();
    base_odom.twist.twist.angular.y = w_base.y();
    base_odom.twist.twist.angular.z = w_base.z();

    base_odom_pub.publish(base_odom);

    geometry_msgs::PoseStamped base_pose;
    base_pose.header.stamp = stamp;
    base_pose.header.frame_id = map_frame_id;
    base_pose.pose = base_odom.pose.pose;
    base_pose_pub.publish(base_pose);
  }

}

void IMUPredictionModule::publish_loop() {
  // Steady wall-clock grid: emit the latest prediction every publish_period_ seconds,
  // independent of the IMU input cadence and the worker thread. sleep_until keeps the grid
  // from drifting even if a publish is briefly late.
  const auto period =
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(publish_period_));
  auto next = std::chrono::steady_clock::now();

  while (publish_running_) {
    next += period;
    std::this_thread::sleep_until(next);

    std::lock_guard<std::mutex> lock(mutex_);
    if (last_frame && pred_frame) {
      publish_pred_frame(pred_frame);  // publish under lock (brief): reads pred_frame + last_angular_vel_
    }
  }
}

}  // namespace tdfloc

// Export function for dynamic loading
extern "C" tdfloc::ExtensionModule* create_extension_module() {
  return new tdfloc::IMUPredictionModule();
}
