#include <tdfloc_ros/rviz_viewer.hpp>

#include <mutex>
#include <spdlog/spdlog.h>
#include <rclcpp/clock.hpp>

#define TDFLOC_ROS2
#include <gtsam_points/types/point_cloud_cpu.hpp>
#include <gtsam_points/ann/fast_occupancy_grid.hpp>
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

  last_globalmap_pub_time = rclcpp::Clock(rcl_clock_type_t::RCL_ROS_TIME).now();
  trajectory.reset(new TrajectoryManager);

  // precompute T_imu_base from config_sensors as a TF fallback
  // (used when /tf doesn't have base_link↔imu — common on minimal robots).
  // T_base_imu = T_base_lidar * T_lidar_imu  →  T_imu_base = inverse.
  try {
    const Config config_sensors(GlobalConfig::get_config_path("config_sensors"));
    const auto T_base_lidar_vec = config_sensors.param<std::vector<double>>(
      "sensors", "T_base_lidar", {0, 0, 0, 0, 0, 0, 1});
    const auto T_lidar_imu_vec = config_sensors.param<std::vector<double>>(
      "sensors", "T_lidar_imu", {0, 0, 0, 0, 0, 0, 1});
    if (T_base_lidar_vec.size() == 7 && T_lidar_imu_vec.size() == 7) {
      Eigen::Isometry3d T_base_lidar = Eigen::Isometry3d::Identity();
      T_base_lidar.translation() = Eigen::Vector3d(T_base_lidar_vec[0], T_base_lidar_vec[1], T_base_lidar_vec[2]);
      T_base_lidar.linear() = Eigen::Quaterniond(T_base_lidar_vec[6], T_base_lidar_vec[3], T_base_lidar_vec[4], T_base_lidar_vec[5]).normalized().toRotationMatrix();
      Eigen::Isometry3d T_lidar_imu = Eigen::Isometry3d::Identity();
      T_lidar_imu.translation() = Eigen::Vector3d(T_lidar_imu_vec[0], T_lidar_imu_vec[1], T_lidar_imu_vec[2]);
      T_lidar_imu.linear() = Eigen::Quaterniond(T_lidar_imu_vec[6], T_lidar_imu_vec[3], T_lidar_imu_vec[4], T_lidar_imu_vec[5]).normalized().toRotationMatrix();
      T_imu_base_fallback_ = (T_base_lidar * T_lidar_imu).inverse();
      has_T_imu_base_fallback_ = true;
    }
  } catch (...) {
    // Fallback unavailable — TF lookup is the only option.
  }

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

std::vector<GenericTopicSubscription::Ptr> RvizViewer::create_subscriptions(rclcpp::Node& node) {
  // auto-relocalize parameters (data-driven retry loop after N frames)
  if (!node.has_parameter("auto_relocalize")) {
    node.declare_parameter<bool>("auto_relocalize", false);
  }
  if (!node.has_parameter("auto_relocalize_frames")) {
    node.declare_parameter<int>("auto_relocalize_frames", 20);
  }
  node.get_parameter<bool>("auto_relocalize", auto_relocalize_);
  node.get_parameter<int>("auto_relocalize_frames", auto_relocalize_frames_);
  logger->info("Auto relocalize: enabled={}, frames={}", auto_relocalize_, auto_relocalize_frames_);

  tf_buffer = std::make_unique<tf2_ros::Buffer>(node.get_clock());
  tf_listener = std::make_unique<tf2_ros::TransformListener>(*tf_buffer);
  tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(node);

  points_pub = node.create_publisher<sensor_msgs::msg::PointCloud2>("~/points", 10);
  aligned_points_pub = node.create_publisher<sensor_msgs::msg::PointCloud2>("~/aligned_points", 10);

  points_corrected_pub = node.create_publisher<sensor_msgs::msg::PointCloud2>("~/points_corrected", 10);
  aligned_points_corrected_pub = node.create_publisher<sensor_msgs::msg::PointCloud2>("~/aligned_points_corrected", 10);

  rmw_qos_profile_t map_qos_profile = {
    RMW_QOS_POLICY_HISTORY_KEEP_LAST,
    1,
    RMW_QOS_POLICY_RELIABILITY_RELIABLE,
    RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL,
    RMW_QOS_DEADLINE_DEFAULT,
    RMW_QOS_LIFESPAN_DEFAULT,
    RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT,
    RMW_QOS_LIVELINESS_LEASE_DURATION_DEFAULT,
    false};
  rclcpp::QoS map_qos(rclcpp::QoSInitialization(map_qos_profile.history, map_qos_profile.depth), map_qos_profile);
  map_pub = node.create_publisher<sensor_msgs::msg::PointCloud2>("~/map", map_qos);
  prior_map_pub = node.create_publisher<sensor_msgs::msg::PointCloud2>("~/prior_map", map_qos);
  occupancy_grid_pub = node.create_publisher<nav_msgs::msg::OccupancyGrid>("~/occupancy_grid", map_qos);
  odom_pub = node.create_publisher<nav_msgs::msg::Odometry>("~/odom", 10);
  pose_pub = node.create_publisher<geometry_msgs::msg::PoseStamped>("~/pose", 10);

  odom_corrected_pub = node.create_publisher<nav_msgs::msg::Odometry>("~/odom_corrected", 10);
  pose_corrected_pub = node.create_publisher<geometry_msgs::msg::PoseStamped>("~/pose_corrected", 10);

  imu_rate_odom_pub = node.create_publisher<nav_msgs::msg::Odometry>("~/imu_odom", 10);
  imu_rate_pose_pub = node.create_publisher<geometry_msgs::msg::PoseStamped>("~/imu_pose", 10);

  // Subscribe to /initialpose (RViz "2D Pose Estimate" tool)
  initialpose_sub = node.create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "/initialpose", 10,
    [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
      const auto& p = msg->pose.pose.position;
      const auto& q = msg->pose.pose.orientation;

      Eigen::Isometry3d T_map_imu = Eigen::Isometry3d::Identity();
      T_map_imu.translation() = Eigen::Vector3d(p.x, p.y, p.z);
      T_map_imu.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();

      logger->info("Received initial pose from RViz: t=[{:.3f}, {:.3f}, {:.3f}]", p.x, p.y, p.z);
      OdometryEstimationCallbacks::on_set_initial_pose(T_map_imu);
    });

  // Global relocalization service (KISS-Matcher) — with a concurrency guard
  relocalize_srv = node.create_service<std_srvs::srv::Trigger>(
    "~/global_relocalize",
    [this](const std_srvs::srv::Trigger::Request::SharedPtr,
           std_srvs::srv::Trigger::Response::SharedPtr response) {
      bool expected = false;
      if (!relocalize_in_progress_.compare_exchange_strong(expected, true)) {
        response->success = false;
        response->message = "Relocalization already in progress";
        return;
      }
      logger->info("Global relocalization service called");
      OdometryEstimationCallbacks::on_global_relocalize();
      response->success = true;
      response->message = "Global relocalization triggered";
      relocalize_in_progress_ = false;
    });

  return {};
}

void RvizViewer::set_callbacks() {
  using std::placeholders::_1;

  // stop the auto-relocalize retry loop on first success
  OdometryEstimationCallbacks::on_global_relocalize_success.add([this]() {
    relocalize_done_ = true;
  });

  OdometryEstimationCallbacks::on_new_frame.add([this](const EstimationFrame::ConstPtr& new_frame) {
    // auto-relocalize after N frames, retry until on_global_relocalize_success fires
    if (auto_relocalize_ && !relocalize_done_) {
      ++frame_count_;
      if (frame_count_ == auto_relocalize_frames_) {
        logger->info("Auto relocalize: frame {} reached, starting retry loop...", frame_count_);
        std::thread([this]() {
          const int max_retries = 30;
          for (int attempt = 1; attempt <= max_retries; ++attempt) {
            logger->info("Auto relocalize attempt {}/{}", attempt, max_retries);
            // Trigger via the same callback used by the service handler so the
            // localization backend (CPU/GPU) sees a normal relocalize request.
            bool expected = false;
            if (relocalize_in_progress_.compare_exchange_strong(expected, true)) {
              OdometryEstimationCallbacks::on_global_relocalize();
              relocalize_in_progress_ = false;
            }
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

  // IMU-rate forward-predicted pose (for localization mode)
  OdometryEstimationCallbacks::on_imu_rate_pose.add(
    [this](double stamp, const Eigen::Isometry3d& T_world_imu, const Eigen::Vector3d& v_world_imu, const Eigen::Vector3d& angular_vel_body) {
      if (!imu_rate_odom_pub && !imu_rate_pose_pub) {
        return;
      }

      const auto ros_stamp = from_sec(stamp);
      const Eigen::Quaterniond quat(T_world_imu.linear());

      if (imu_rate_odom_pub && imu_rate_odom_pub->get_subscription_count()) {
        // twist is in child_frame (body frame) per REP-105
        const Eigen::Vector3d v_body = T_world_imu.linear().transpose() * v_world_imu;

        nav_msgs::msg::Odometry odom;
        odom.header.stamp = ros_stamp;
        odom.header.frame_id = map_frame_id;
        odom.child_frame_id = imu_frame_id;
        odom.pose.pose.position.x = T_world_imu.translation().x();
        odom.pose.pose.position.y = T_world_imu.translation().y();
        odom.pose.pose.position.z = T_world_imu.translation().z();
        odom.pose.pose.orientation.x = quat.x();
        odom.pose.pose.orientation.y = quat.y();
        odom.pose.pose.orientation.z = quat.z();
        odom.pose.pose.orientation.w = quat.w();
        odom.twist.twist.linear.x = v_body.x();
        odom.twist.twist.linear.y = v_body.y();
        odom.twist.twist.linear.z = v_body.z();
        odom.twist.twist.angular.x = angular_vel_body.x();
        odom.twist.twist.angular.y = angular_vel_body.y();
        odom.twist.twist.angular.z = angular_vel_body.z();
        imu_rate_odom_pub->publish(odom);
      }

      if (imu_rate_pose_pub && imu_rate_pose_pub->get_subscription_count()) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.stamp = ros_stamp;
        pose.header.frame_id = map_frame_id;
        pose.pose.position.x = T_world_imu.translation().x();
        pose.pose.position.y = T_world_imu.translation().y();
        pose.pose.position.z = T_world_imu.translation().z();
        pose.pose.orientation.x = quat.x();
        pose.pose.orientation.y = quat.y();
        pose.pose.orientation.z = quat.z();
        pose.pose.orientation.w = quat.w();
        imu_rate_pose_pub->publish(pose);
      }
    });

  // Prior map visualization (for GLIL localization mode)
  OdometryEstimationCallbacks::on_prior_map_loaded.add([this](const std::vector<Eigen::Vector4d>& points) {
    auto points_ptr = std::make_shared<std::vector<Eigen::Vector4d>>(points);
    logger->info("Prior map received ({} points), publishing to ~/prior_map and ~/occupancy_grid", points_ptr->size());

    invoke([this, points_ptr] {
      // Publish point cloud
      if (prior_map_pub) {
        gtsam_points::PointCloud frame;
        frame.num_points = points_ptr->size();
        frame.points = points_ptr->data();

        auto msg = frame_to_pointcloud2(map_frame_id, 0.0, frame);
        prior_map_pub->publish(*msg);
        logger->info("Published prior map ({} points) on ~/prior_map", points_ptr->size());
      }

      // Generate and publish fast occupancy grid using gtsam_points
      if (occupancy_grid_pub && !points_ptr->empty()) {
        const double resolution = 0.2;  // 20cm resolution for fast processing
        logger->info("Creating FastOccupancyGrid with resolution={:.2f}m", resolution);

        // Create FastOccupancyGrid and insert points
        gtsam_points::FastOccupancyGrid fast_grid(resolution);

        gtsam_points::PointCloud frame;
        frame.num_points = points_ptr->size();
        frame.points = points_ptr->data();

        fast_grid.insert(frame, Eigen::Isometry3d::Identity());

        logger->info("FastOccupancyGrid created with {} occupied cells", fast_grid.num_occupied_cells());

        // Find bounds for 2D projection
        double min_x = std::numeric_limits<double>::max();
        double max_x = std::numeric_limits<double>::lowest();
        double min_y = std::numeric_limits<double>::max();
        double max_y = std::numeric_limits<double>::lowest();

        for (const auto& pt : *points_ptr) {
          min_x = std::min(min_x, pt.x());
          max_x = std::max(max_x, pt.x());
          min_y = std::min(min_y, pt.y());
          max_y = std::max(max_y, pt.y());
        }

        const int width = static_cast<int>(std::ceil((max_x - min_x) / resolution)) + 1;
        const int height = static_cast<int>(std::ceil((max_y - min_y) / resolution)) + 1;

        // Project 3D occupancy grid to 2D (check any occupied cell in z-column)
        std::vector<int8_t> grid_2d(width * height, 0);  // 0 = free

        for (int y_idx = 0; y_idx < height; y_idx++) {
          for (int x_idx = 0; x_idx < width; x_idx++) {
            double x = min_x + x_idx * resolution;
            double y = min_y + y_idx * resolution;

            // Check multiple z-levels (from floor to ceiling)
            bool occupied = false;
            for (double z = -10.0; z <= 10.0; z += resolution) {
              Eigen::Vector4d test_point(x, y, z, 1.0);
              gtsam_points::PointCloud test_frame;
              test_frame.num_points = 1;
              test_frame.points = &test_point;

              if (fast_grid.calc_overlap(test_frame, Eigen::Isometry3d::Identity()) > 0) {
                occupied = true;
                break;
              }
            }

            if (occupied) {
              grid_2d[y_idx * width + x_idx] = 100;  // Occupied
            }
          }
        }

        // Create and publish occupancy grid message
        nav_msgs::msg::OccupancyGrid occupancy_msg;
        occupancy_msg.header.stamp = rclcpp::Clock(rcl_clock_type_t::RCL_ROS_TIME).now();
        occupancy_msg.header.frame_id = map_frame_id;
        occupancy_msg.info.resolution = resolution;
        occupancy_msg.info.width = width;
        occupancy_msg.info.height = height;
        occupancy_msg.info.origin.position.x = min_x;
        occupancy_msg.info.origin.position.y = min_y;
        occupancy_msg.info.origin.position.z = 0.0;
        occupancy_msg.info.origin.orientation.w = 1.0;
        occupancy_msg.data = grid_2d;

        occupancy_grid_pub->publish(occupancy_msg);
        logger->info("Published fast occupancy grid ({}x{} cells, {:.2f}m resolution)", width, height, resolution);
      }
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
    // Transform the odometry frame to the global optimization-based world frame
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
    // Odom -> Base
    geometry_msgs::msg::TransformStamped trans;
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
      Eigen::Isometry3d T_imu_base;
      bool have_imu_base = false;
      try {
        const auto trans_imu_base = tf_buffer->lookupTransform(imu_frame_id, base_frame_id, from_sec(new_frame->stamp));
        const auto& t = trans_imu_base.transform.translation;
        const auto& r = trans_imu_base.transform.rotation;
        T_imu_base = Eigen::Isometry3d::Identity();
        T_imu_base.translation() << t.x, t.y, t.z;
        T_imu_base.linear() = Eigen::Quaterniond(r.w, r.x, r.y, r.z).toRotationMatrix();
        have_imu_base = true;
      } catch (const tf2::TransformException& e) {
        // fall back to config_sensors-derived extrinsic when TF tree
        // doesn't carry imu↔base_link.
        if (has_T_imu_base_fallback_) {
          T_imu_base = T_imu_base_fallback_;
          have_imu_base = true;
        } else {
          logger->warn("Failed to lookup transform from {} to {} (stamp={}.{}): {}",
                       imu_frame_id, base_frame_id, stamp.sec, stamp.nanosec, e.what());
        }
      }

      if (have_imu_base) {
        const Eigen::Isometry3d T_odom_base = T_odom_imu * T_imu_base;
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

  auto& odom_pub = !corrected ? this->odom_pub : this->odom_corrected_pub;
  if (odom_pub->get_subscription_count()) {
    // Publish sensor pose (without loop closure)
    nav_msgs::msg::Odometry odom;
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

    odom_pub->publish(odom);

    logger->debug("published odom (stamp={})", new_frame->stamp);
  }

  auto& pose_pub = !corrected ? this->pose_pub : this->pose_corrected_pub;
  if (pose_pub->get_subscription_count()) {
    // Publish sensor pose (with loop closure)
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = stamp;
    pose.header.frame_id = map_frame_id;
    pose.pose.position.x = T_world_imu.translation().x();
    pose.pose.position.y = T_world_imu.translation().y();
    pose.pose.position.z = T_world_imu.translation().z();
    pose.pose.orientation.x = quat_world_imu.x();
    pose.pose.orientation.y = quat_world_imu.y();
    pose.pose.orientation.z = quat_world_imu.z();
    pose.pose.orientation.w = quat_world_imu.w();
    pose_pub->publish(pose);

    logger->debug("published pose (stamp={})", new_frame->stamp);
  }

  auto& points_pub = !corrected ? this->points_pub : this->points_corrected_pub;
  if (points_pub->get_subscription_count()) {
    // Publish points in their own coordinate frame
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
    points_pub->publish(*points);

    logger->debug("published points (stamp={} num_points={})", new_frame->stamp, new_frame->frame->size());
  }

  auto& aligned_points_pub = !corrected ? this->aligned_points_pub : this->aligned_points_corrected_pub;
  if (aligned_points_pub->get_subscription_count()) {
    // Publish points aligned to the world frame to avoid some visualization issues in Rviz2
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
    aligned_points_pub->publish(*points);

    logger->debug("published aligned_points (stamp={} num_points={})", new_frame->stamp, frame.size());
  }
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
  for (int i = 0; i < submaps.size(); i++) {
    submap_poses[i] = submaps[i]->T_world_origin;
  }

  // Invoke a submap concatenation task in the RvizViewer thread
  invoke([this, latest_submap, submap_poses] {
    this->submaps.push_back(latest_submap->frame);

    if (!map_pub->get_subscription_count()) {
      return;
    }

    // Publish global map every 10 seconds
    const rclcpp::Time now = rclcpp::Clock(rcl_clock_type_t::RCL_ROS_TIME).now();
    if (now - last_globalmap_pub_time < std::chrono::seconds(10)) {
      return;
    }
    last_globalmap_pub_time = now;

    logger->warn("Publishing global map is computationally demanding and not recommended");

    int total_num_points = 0;
    for (const auto& submap : this->submaps) {
      total_num_points += submap->size();
    }

    // Concatenate all the submap points
    gtsam_points::PointCloudCPU::Ptr merged(new gtsam_points::PointCloudCPU);
    merged->num_points = total_num_points;
    merged->points_storage.resize(total_num_points);
    merged->points = merged->points_storage.data();

    int begin = 0;
    for (int i = 0; i < this->submaps.size(); i++) {
      const auto& submap = this->submaps[i];
      std::transform(submap->points, submap->points + submap->size(), merged->points + begin, [&](const Eigen::Vector4d& p) { return submap_poses[i] * p; });
      begin += submap->size();
    }

    auto points_msg = frame_to_pointcloud2(map_frame_id, now.seconds(), *merged);
    map_pub->publish(*points_msg);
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