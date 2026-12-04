#include <tdfloc_ros/rviz_viewer.hpp>

#include <mutex>
#include <spdlog/spdlog.h>

#include <gtsam_points/types/point_cloud_cpu.hpp>
#include <tdfloc/odometry/callbacks.hpp>
#include <tdfloc/mapping/callbacks.hpp>
#include <tdfloc/util/logging.hpp>
#include <tdfloc/util/config.hpp>
#include <tdfloc/util/trajectory_manager.hpp>
#include <tdfloc/util/ros_cloud_converter.hpp>

namespace tdfloc {

RvizViewer::RvizViewer() : logger(create_module_logger("rviz")) {
  const Config config(GlobalConfig::get_config_path("config_ros"));

  imu_frame_id = config.param<std::string>("tdfloc_ros", "imu_frame_id", "imu");
  lidar_frame_id = config.param<std::string>("tdfloc_ros", "lidar_frame_id", "lidar");
  base_frame_id = config.param<std::string>("tdfloc_ros", "base_frame_id", "");
  if (base_frame_id.empty()) {
    base_frame_id = imu_frame_id;
  }

  odom_frame_id = config.param<std::string>("tdfloc_ros", "odom_frame_id", "odom");
  map_frame_id = config.param<std::string>("tdfloc_ros", "map_frame_id", "map");
  publish_imu2lidar = config.param<bool>("tdfloc_ros", "publish_imu2lidar", true);
  tf_time_offset = config.param<double>("tdfloc_ros", "tf_time_offset", 1e-6);

  // Compute T_imu_base from T_base_lidar and T_lidar_imu
  // T_base_imu = T_base_lidar * T_lidar_imu -> works with any IMU orientation
  const Config config_sensors(GlobalConfig::get_config_path("config_sensors"));
  const auto T_base_lidar_vec = config_sensors.param<std::vector<double>>(
    "sensors", "T_base_lidar", {0, 0, 0, 0, 0, 0, 1});
  Eigen::Isometry3d T_base_lidar = Eigen::Isometry3d::Identity();
  T_base_lidar.translation() = Eigen::Vector3d(T_base_lidar_vec[0], T_base_lidar_vec[1], T_base_lidar_vec[2]);
  T_base_lidar.linear() = Eigen::Quaterniond(T_base_lidar_vec[6], T_base_lidar_vec[3], T_base_lidar_vec[4], T_base_lidar_vec[5]).normalized().toRotationMatrix();

  const auto T_lidar_imu_vec = config_sensors.param<std::vector<double>>(
    "sensors", "T_lidar_imu", {0, 0, 0, 0, 0, 0, 1});
  Eigen::Isometry3d T_lidar_imu = Eigen::Isometry3d::Identity();
  T_lidar_imu.translation() = Eigen::Vector3d(T_lidar_imu_vec[0], T_lidar_imu_vec[1], T_lidar_imu_vec[2]);
  T_lidar_imu.linear() = Eigen::Quaterniond(T_lidar_imu_vec[6], T_lidar_imu_vec[3], T_lidar_imu_vec[4], T_lidar_imu_vec[5]).normalized().toRotationMatrix();

  T_imu_base_ = (T_base_lidar * T_lidar_imu).inverse();

  last_globalmap_pub_time = ros::Time::now();
  trajectory.reset(new TrajectoryManager);

  set_callbacks();

  kill_switch = false;
  thread = std::thread([this] {
    while (!kill_switch) {
      const auto expected = std::chrono::milliseconds(10);
      const auto t1 = std::chrono::high_resolution_clock::now();
      spin_once();
      const auto t2 = std::chrono::high_resolution_clock::now();

      if (t2 - t1 < expected) {
        std::this_thread::sleep_for(expected - (t2 - t1));
      }
    }
  });
}

RvizViewer::~RvizViewer() {
  kill_switch = true;
  thread.join();
}

std::vector<GenericTopicSubscription::Ptr> RvizViewer::create_subscriptions() {
  return {};
}

void RvizViewer::setup_ros(ros::NodeHandle& nh) {
  nh_ = nh;

  nh_.param("auto_relocalize", auto_relocalize_, false);
  nh_.param("auto_relocalize_frames", auto_relocalize_frames_, 20);
  logger->info("Auto relocalize: enabled={}, frames={}", auto_relocalize_, auto_relocalize_frames_);

  tf_buffer = std::make_unique<tf2_ros::Buffer>();
  tf_listener = std::make_unique<tf2_ros::TransformListener>(*tf_buffer);
  tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>();

  points_pub = nh_.advertise<sensor_msgs::PointCloud2>("points", 10);
  aligned_points_pub = nh_.advertise<sensor_msgs::PointCloud2>("aligned_points", 10);

  points_corrected_pub = nh_.advertise<sensor_msgs::PointCloud2>("points_corrected", 10);
  aligned_points_corrected_pub = nh_.advertise<sensor_msgs::PointCloud2>("aligned_points_corrected", 10);

  // latched = true for map topics
  map_pub = nh_.advertise<sensor_msgs::PointCloud2>("map", 1, true);
  prior_map_pub = nh_.advertise<sensor_msgs::PointCloud2>("prior_map", 1, true);

  // Mini visualization clouds. mini_prior_map is a static map-frame z slab (latched,
  // republished on param change); mini_aligned is the IMU-frame z slab of the live scan.
  mini_prior_map_pub = nh_.advertise<sensor_msgs::PointCloud2>("mini_prior_map", 1, true);
  mini_aligned_points_corrected_pub = nh_.advertise<sensor_msgs::PointCloud2>("mini_aligned_points_corrected", 10);

  odom_pub = nh_.advertise<nav_msgs::Odometry>("odom", 10);
  pose_pub = nh_.advertise<geometry_msgs::PoseStamped>("pose", 10);

  odom_corrected_pub = nh_.advertise<nav_msgs::Odometry>("odom_corrected", 10);
  pose_corrected_pub = nh_.advertise<geometry_msgs::PoseStamped>("pose_corrected", 10);

  imu_rate_odom_pub = nh_.advertise<nav_msgs::Odometry>("imu_odom", 10);
  imu_rate_pose_pub = nh_.advertise<geometry_msgs::PoseStamped>("imu_pose", 10);

  // Subscribe to /initialpose (RViz "2D Pose Estimate" tool)
  initialpose_sub = nh_.subscribe<geometry_msgs::PoseWithCovarianceStamped>(
    "/initialpose", 10,
    [this](const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg) {
      const auto& p = msg->pose.pose.position;
      const auto& q = msg->pose.pose.orientation;

      Eigen::Isometry3d T_map_imu = Eigen::Isometry3d::Identity();
      T_map_imu.translation() = Eigen::Vector3d(p.x, p.y, 0.0);
      T_map_imu.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();

      logger->info("Received initial pose from RViz: t=[{:.3f}, {:.3f}, {:.3f}]", p.x, p.y, p.z);
      OdometryEstimationCallbacks::on_set_initial_pose(T_map_imu);
    });

  // Subscribe to /move_base_simple/goal (RViz "2D Nav Goal" tool): seed KISS-Matcher
  // relocalization at the clicked pose (local map crop center + trigger).
  nav_goal_sub = nh_.subscribe<geometry_msgs::PoseStamped>(
    "/move_base_simple/goal", 10,
    [this](const geometry_msgs::PoseStamped::ConstPtr& msg) {
      const auto& p = msg->pose.position;
      const auto& q = msg->pose.orientation;

      Eigen::Isometry3d T_map_imu = Eigen::Isometry3d::Identity();
      T_map_imu.translation() = Eigen::Vector3d(p.x, p.y, 0.0);
      T_map_imu.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();

      logger->info("Received 2D Nav Goal from RViz: t=[{:.3f}, {:.3f}, {:.3f}]", p.x, p.y, p.z);
      OdometryEstimationCallbacks::on_global_relocalize_seed(T_map_imu);
    });

  // Global relocalization service (KISS-Matcher)
  relocalize_srv = nh_.advertiseService("global_relocalize", &RvizViewer::relocalize_callback, this);

  // Dynamic reconfigure server (rqt_reconfigure under ~/mini_map_viz): robot-relative z
  // slab for the mini_prior_map / mini_aligned_points_corrected visualization clouds.
  mini_map_cfg_server_ =
    std::make_unique<dynamic_reconfigure::Server<tdfloc_ros::MiniMapVizConfig>>(ros::NodeHandle(nh_, "mini_map_viz"));
  mini_map_cfg_server_->setCallback(
    [this](tdfloc_ros::MiniMapVizConfig& config, uint32_t level) { mini_map_reconfigure_callback(config, level); });
}

bool RvizViewer::relocalize_callback(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res) {
  // Skip if already in progress
  bool expected = false;
  if (!relocalize_in_progress_.compare_exchange_strong(expected, true)) {
    res.success = false;
    res.message = "Relocalization already in progress";
    return true;
  }

  logger->info("Global relocalization service called");
  OdometryEstimationCallbacks::on_global_relocalize();

  res.success = true;
  res.message = "Global relocalization triggered";
  relocalize_in_progress_ = false;
  return true;
}

void RvizViewer::set_callbacks() {
  using std::placeholders::_1;

  // Listen for relocalize success to stop retry loop
  OdometryEstimationCallbacks::on_global_relocalize_success.add([this]() {
    relocalize_done_ = true;
  });

  OdometryEstimationCallbacks::on_new_frame.add([this](const EstimationFrame::ConstPtr& new_frame) {
    // Auto relocalize after N frames, retry until success
    if (auto_relocalize_ && !relocalize_done_) {
      ++frame_count_;
      if (frame_count_ == auto_relocalize_frames_) {
        logger->info("Auto relocalize: frame {} reached, starting retry loop...", frame_count_);
        std::thread([this]() {
          const int max_retries = 30;
          for (int attempt = 1; attempt <= max_retries; ++attempt) {
            logger->info("Auto relocalize attempt {}/{}", attempt, max_retries);
            std_srvs::Trigger::Request req;
            std_srvs::Trigger::Response res;
            relocalize_callback(req, res);
            // Wait and check if TDF-Loc reports success via trajectory correction
            std::this_thread::sleep_for(std::chrono::seconds(2));
            if (relocalize_done_) {
              logger->info("Auto relocalize succeeded on attempt {}", attempt);
              return;
            }
          }
          logger->warn("Auto relocalize: max retries ({}) exhausted", max_retries);
          relocalize_done_ = true;  // give up
        }).detach();
      }
    }
    odometry_new_frame(new_frame, false);
  });
  OdometryEstimationCallbacks::on_update_new_frame.add([this](const EstimationFrame::ConstPtr& new_frame) { odometry_new_frame(new_frame, true); });
  GlobalMappingCallbacks::on_update_submaps.add(std::bind(&RvizViewer::globalmap_on_update_submaps, this, _1));

  // Prior map visualization (for TDF-Loc localization mode)
  OdometryEstimationCallbacks::on_prior_map_loaded.add([this](const std::vector<Eigen::Vector4d>& points) {
    auto points_ptr = std::make_shared<std::vector<Eigen::Vector4d>>(points);
    logger->info("Prior map received ({} points)", points_ptr->size());

    // Cache the full prior map so the mini slab can be re-cropped when params change.
    {
      std::lock_guard<std::mutex> lock(prior_map_mutex_);
      prior_map_points_ = points;
    }
    publish_mini_prior_map();

    invoke([this, points_ptr] {
      gtsam_points::PointCloud frame;
      frame.num_points = points_ptr->size();
      frame.points = points_ptr->data();

      auto msg = frame_to_pointcloud2(map_frame_id, 0.0, frame);
      prior_map_pub.publish(*msg);
      logger->info("Published prior map ({} points) on prior_map", points_ptr->size());
    });
  });
}

void RvizViewer::odometry_new_frame(const EstimationFrame::ConstPtr& new_frame, bool corrected) {
  const Eigen::Isometry3d T_odom_imu = new_frame->T_world_imu;
  const Eigen::Quaterniond quat_odom_imu(T_odom_imu.linear());
  const Eigen::Vector3d v_odom_imu = new_frame->v_world_imu;

  const Eigen::Isometry3d T_lidar_imu = new_frame->T_lidar_imu;
  const Eigen::Quaterniond quat_lidar_imu(T_lidar_imu.linear());

  Eigen::Isometry3d T_world_odom;
  Eigen::Quaterniond quat_world_odom;

  Eigen::Isometry3d T_world_imu;
  Eigen::Quaterniond quat_world_imu;

  {
    std::lock_guard<std::mutex> lock(trajectory_mutex);
    trajectory->add_odom(new_frame->stamp, new_frame->T_world_imu, 1);
    T_world_odom = trajectory->get_T_world_odom();
    quat_world_odom = Eigen::Quaterniond(T_world_odom.linear());

    T_world_imu = trajectory->odom2world(T_odom_imu);
    quat_world_imu = Eigen::Quaterniond(T_world_imu.linear());
  }

  // Publish transforms
  const auto stamp = from_sec(new_frame->stamp);
  const auto tf_stamp = from_sec(new_frame->stamp + tf_time_offset);

  const bool publish_tf = !corrected;
  if (publish_tf) {
    geometry_msgs::TransformStamped trans;
    trans.header.stamp = tf_stamp;
    trans.header.frame_id = odom_frame_id;
    trans.child_frame_id = base_frame_id;

    if (base_frame_id == imu_frame_id) {
      trans.transform.translation.x = T_odom_imu.translation().x();
      trans.transform.translation.y = T_odom_imu.translation().y();
      trans.transform.translation.z = T_odom_imu.translation().z();
      trans.transform.rotation.x = quat_odom_imu.x();
      trans.transform.rotation.y = quat_odom_imu.y();
      trans.transform.rotation.z = quat_odom_imu.z();
      trans.transform.rotation.w = quat_odom_imu.w();
      tf_broadcaster->sendTransform(trans);
    } else {
      const Eigen::Isometry3d T_odom_base = T_odom_imu * T_imu_base_;
      const Eigen::Quaterniond quat_odom_base(T_odom_base.linear());

      trans.transform.translation.x = T_odom_base.translation().x();
      trans.transform.translation.y = T_odom_base.translation().y();
      trans.transform.translation.z = T_odom_base.translation().z();
      trans.transform.rotation.x = quat_odom_base.x();
      trans.transform.rotation.y = quat_odom_base.y();
      trans.transform.rotation.z = quat_odom_base.z();
      trans.transform.rotation.w = quat_odom_base.w();
      tf_broadcaster->sendTransform(trans);
    }

    // World -> Odom
    trans.header.frame_id = map_frame_id;
    trans.child_frame_id = odom_frame_id;
    trans.transform.translation.x = T_world_odom.translation().x();
    trans.transform.translation.y = T_world_odom.translation().y();
    trans.transform.translation.z = T_world_odom.translation().z();
    trans.transform.rotation.x = quat_world_odom.x();
    trans.transform.rotation.y = quat_world_odom.y();
    trans.transform.rotation.z = quat_world_odom.z();
    trans.transform.rotation.w = quat_world_odom.w();
    tf_broadcaster->sendTransform(trans);

    // IMU -> LiDAR
    if (publish_imu2lidar) {
      trans.header.frame_id = imu_frame_id;
      trans.child_frame_id = lidar_frame_id;
      trans.transform.translation.x = T_lidar_imu.translation().x();
      trans.transform.translation.y = T_lidar_imu.translation().y();
      trans.transform.translation.z = T_lidar_imu.translation().z();
      trans.transform.rotation.x = quat_lidar_imu.x();
      trans.transform.rotation.y = quat_lidar_imu.y();
      trans.transform.rotation.z = quat_lidar_imu.z();
      trans.transform.rotation.w = quat_lidar_imu.w();
      tf_broadcaster->sendTransform(trans);
    }
  }

  auto& odom_pub_ref = !corrected ? this->odom_pub : this->odom_corrected_pub;
  if (odom_pub_ref.getNumSubscribers() > 0) {
    nav_msgs::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_id;
    odom.child_frame_id = imu_frame_id;
    odom.pose.pose.position.x = T_odom_imu.translation().x();
    odom.pose.pose.position.y = T_odom_imu.translation().y();
    odom.pose.pose.position.z = T_odom_imu.translation().z();
    odom.pose.pose.orientation.x = quat_odom_imu.x();
    odom.pose.pose.orientation.y = quat_odom_imu.y();
    odom.pose.pose.orientation.z = quat_odom_imu.z();
    odom.pose.pose.orientation.w = quat_odom_imu.w();

    odom.twist.twist.linear.x = v_odom_imu.x();
    odom.twist.twist.linear.y = v_odom_imu.y();
    odom.twist.twist.linear.z = v_odom_imu.z();

    odom_pub_ref.publish(odom);

    logger->debug("published odom (stamp={})", new_frame->stamp);
  }

  auto& pose_pub_ref = !corrected ? this->pose_pub : this->pose_corrected_pub;
  if (pose_pub_ref.getNumSubscribers() > 0) {
    geometry_msgs::PoseStamped pose;
    pose.header.stamp = stamp;
    pose.header.frame_id = map_frame_id;
    pose.pose.position.x = T_world_imu.translation().x();
    pose.pose.position.y = T_world_imu.translation().y();
    pose.pose.position.z = T_world_imu.translation().z();
    pose.pose.orientation.x = quat_world_imu.x();
    pose.pose.orientation.y = quat_world_imu.y();
    pose.pose.orientation.z = quat_world_imu.z();
    pose.pose.orientation.w = quat_world_imu.w();
    pose_pub_ref.publish(pose);

    logger->debug("published pose (stamp={})", new_frame->stamp);
  }

  auto& points_pub_ref = !corrected ? this->points_pub : this->points_corrected_pub;
  if (points_pub_ref.getNumSubscribers() > 0) {
    std::string frame_id;
    switch (new_frame->frame_id) {
      case FrameID::LIDAR:
        frame_id = lidar_frame_id;
        break;
      case FrameID::IMU:
        frame_id = imu_frame_id;
        break;
      case FrameID::WORLD:
        frame_id = map_frame_id;
        break;
    }

    auto points = frame_to_pointcloud2(frame_id, new_frame->stamp, *new_frame->frame);
    points_pub_ref.publish(*points);

    logger->debug("published points (stamp={} num_points={})", new_frame->stamp, new_frame->frame->size());
  }

  auto& aligned_points_pub_ref = !corrected ? this->aligned_points_pub : this->aligned_points_corrected_pub;
  if (aligned_points_pub_ref.getNumSubscribers() > 0) {
    std::vector<Eigen::Vector4d> transformed(new_frame->frame->size());
    for (int i = 0; i < new_frame->frame->size(); i++) {
      transformed[i] = new_frame->T_world_sensor() * new_frame->frame->points[i];
    }

    gtsam_points::PointCloud frame;
    frame.num_points = new_frame->frame->size();
    frame.points = transformed.data();
    frame.times = new_frame->frame->times;
    frame.intensities = new_frame->frame->intensities;

    auto points = frame_to_pointcloud2(map_frame_id, new_frame->stamp, frame);
    aligned_points_pub_ref.publish(*points);

    logger->debug("published aligned_points (stamp={} num_points={})", new_frame->stamp, frame.size());
  }

  // Mini aligned scan (corrected pass only): transform each point into the map frame and
  // keep those whose map-frame absolute height is within [scan_z_min, scan_z_max].
  if (corrected && mini_scan_enable_.load() && mini_aligned_points_corrected_pub.getNumSubscribers() > 0) {
    const double lo = mini_scan_z_min_.load();
    const double hi = mini_scan_z_max_.load();

    std::vector<Eigen::Vector4d> slab;
    slab.reserve(new_frame->frame->size());
    for (int i = 0; i < new_frame->frame->size(); i++) {
      const Eigen::Vector4d wp = new_frame->T_world_sensor() * new_frame->frame->points[i];  // map frame
      if (wp.z() >= lo && wp.z() <= hi) slab.push_back(wp);
    }
    publish_points(mini_aligned_points_corrected_pub, slab, new_frame->stamp);
  }
}

void RvizViewer::publish_mini_prior_map() {
  if (!mini_prior_enable_.load()) return;

  const double lo = mini_prior_z_min_.load();
  const double hi = mini_prior_z_max_.load();

  std::vector<Eigen::Vector4d> slab;
  {
    std::lock_guard<std::mutex> lock(prior_map_mutex_);
    if (prior_map_points_.empty()) return;
    slab.reserve(prior_map_points_.size() / 4 + 1);
    for (const auto& p : prior_map_points_) {
      if (p.z() >= lo && p.z() <= hi) slab.push_back(p);  // map-frame absolute z
    }
  }

  publish_points(mini_prior_map_pub, slab, 0.0);
  logger->info("Published mini_prior_map ({} points, map-frame z in [{:.2f}, {:.2f}])", slab.size(), lo, hi);
}

void RvizViewer::publish_points(ros::Publisher& pub, const std::vector<Eigen::Vector4d>& points, double stamp) {
  gtsam_points::PointCloud frame;
  frame.num_points = points.size();
  frame.points = const_cast<Eigen::Vector4d*>(points.data());
  auto msg = frame_to_pointcloud2(map_frame_id, stamp, frame);
  pub.publish(*msg);
}

void RvizViewer::mini_map_reconfigure_callback(tdfloc_ros::MiniMapVizConfig& config, uint32_t /*level*/) {
  mini_prior_enable_ = config.prior_enable;
  mini_prior_z_min_ = config.prior_z_min;
  mini_prior_z_max_ = config.prior_z_max;
  mini_scan_enable_ = config.scan_enable;
  mini_scan_z_min_ = config.scan_z_min;
  mini_scan_z_max_ = config.scan_z_max;
  logger->info("Mini viz updated: prior(map-z)[{:.2f},{:.2f}] en={}, scan(map-z)[{:.2f},{:.2f}] en={}",
               config.prior_z_min, config.prior_z_max, config.prior_enable,
               config.scan_z_min, config.scan_z_max, config.scan_enable);
  // Re-crop and republish the (static) map-frame prior slab with the new band.
  publish_mini_prior_map();
}

void RvizViewer::globalmap_on_update_submaps(const std::vector<SubMap::Ptr>& submaps) {
  const SubMap::ConstPtr latest_submap = submaps.back();

  const double stamp_endpoint_R = latest_submap->odom_frames.back()->stamp;
  const Eigen::Isometry3d T_world_endpoint_R = latest_submap->T_world_origin * latest_submap->T_origin_endpoint_R;
  {
    std::lock_guard<std::mutex> lock(trajectory_mutex);
    trajectory->update_anchor(stamp_endpoint_R, T_world_endpoint_R);
  }

  std::vector<Eigen::Isometry3d, Eigen::aligned_allocator<Eigen::Isometry3d>> submap_poses(submaps.size());
  for (size_t i = 0; i < submaps.size(); i++) {
    submap_poses[i] = submaps[i]->T_world_origin;
  }

  invoke([this, latest_submap, submap_poses] {
    this->submaps.push_back(latest_submap->frame);

    if (map_pub.getNumSubscribers() == 0) {
      return;
    }

    // Publish global map every 10 seconds
    const ros::Time now = ros::Time::now();
    if ((now - last_globalmap_pub_time).toSec() < 10.0) {
      return;
    }
    last_globalmap_pub_time = now;

    logger->warn("Publishing global map is computationally demanding and not recommended");

    int total_num_points = 0;
    for (const auto& submap : this->submaps) {
      total_num_points += submap->size();
    }

    gtsam_points::PointCloudCPU::Ptr merged(new gtsam_points::PointCloudCPU);
    merged->num_points = total_num_points;
    merged->points_storage.resize(total_num_points);
    merged->points = merged->points_storage.data();

    int begin = 0;
    for (size_t i = 0; i < this->submaps.size(); i++) {
      const auto& submap = this->submaps[i];
      std::transform(submap->points, submap->points + submap->size(), merged->points + begin, [&](const Eigen::Vector4d& p) { return submap_poses[i] * p; });
      begin += submap->size();
    }

    auto points_msg = frame_to_pointcloud2(map_frame_id, now.toSec(), *merged);
    map_pub.publish(*points_msg);
  });
}

void RvizViewer::invoke(const std::function<void()>& task) {
  std::lock_guard<std::mutex> lock(invoke_queue_mutex);
  invoke_queue.push_back(task);
}

void RvizViewer::spin_once() {
  std::vector<std::function<void()>> invoke_queue;

  {
    std::lock_guard<std::mutex> lock(invoke_queue_mutex);
    invoke_queue.swap(this->invoke_queue);
  }

  for (const auto& task : invoke_queue) {
    task();
  }
}

}  // namespace tdfloc

extern "C" tdfloc::ExtensionModule* create_extension_module() {
  return new tdfloc::RvizViewer();
}
