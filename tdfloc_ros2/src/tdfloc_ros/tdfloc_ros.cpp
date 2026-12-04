#include <tdfloc_ros/tdfloc_ros.hpp>

#define TDFLOC_ROS2

#include <deque>
#include <thread>
#include <iostream>
#include <fstream>
#include <functional>
#include <filesystem>
#include <boost/format.hpp>
#include <spdlog/spdlog.h>
#include <spdlog/sinks/basic_file_sink.h>
#include <spdlog/sinks/stdout_color_sinks.h>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>

#include <gtsam_points/types/point_cloud_cpu.hpp>
#include <gtsam_points/optimizers/linearization_hook.hpp>
#include <gtsam_points/cuda/nonlinear_factor_set_gpu_create.hpp>

#include <tdfloc/util/debug.hpp>
#include <tdfloc/util/config.hpp>
#include <tdfloc/util/logging.hpp>
#include <tdfloc/util/time_keeper.hpp>
#include <tdfloc/util/ros_cloud_converter.hpp>
#include <tdfloc/util/extension_module.hpp>
#include <tdfloc/util/extension_module_ros2.hpp>
#include <tdfloc/preprocess/cloud_preprocessor.hpp>
#include <tdfloc/odometry/async_odometry_estimation.hpp>
#include <tdfloc/odometry/callbacks.hpp>
#include <tdfloc/odometry/estimation_frame.hpp>
#include <tdfloc/mapping/async_sub_mapping.hpp>
#include <tdfloc/mapping/async_global_mapping.hpp>
#include <tdfloc_ros/imu_prediction.hpp>
#include <tdfloc_ros/ros_compatibility.hpp>
#include <tdfloc_ros/ros_qos.hpp>

namespace tdfloc {

TDFLocROS::TDFLocROS(const rclcpp::NodeOptions& options) : Node("tdfloc_ros", options) {
  // Setup logger
  auto logger = spdlog::stdout_color_mt("tdfloc");
  logger->sinks().push_back(get_ringbuffer_sink());
  spdlog::set_default_logger(logger);

  bool debug = false;
  this->declare_parameter<bool>("debug", false);
  this->get_parameter<bool>("debug", debug);

  if (debug) {
    spdlog::info("enable debug printing");
    auto file_sink = std::make_shared<spdlog::sinks::basic_file_sink_mt>("/tmp/tdfloc_log.log", true);
    logger->sinks().push_back(file_sink);
    logger->set_level(spdlog::level::trace);

    print_system_info(logger);
  }

  dump_on_unload = false;
  this->declare_parameter<bool>("dump_on_unload", false);
  this->get_parameter<bool>("dump_on_unload", dump_on_unload);

  this->declare_parameter<std::string>("dump_path", std::string(""));
  this->get_parameter<std::string>("dump_path", dump_path);

  if (dump_on_unload) {
    spdlog::info("dump_on_unload={} dump_path={}", dump_on_unload, dump_path);
  }

  // on-demand save service. Trigger with:
  //   ros2 service call /tdfloc_ros/save std_srvs/srv/Trigger
  // Saves to whatever dump_path currently holds (read fresh each call).
  save_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "~/save",
    std::bind(&TDFLocROS::saveCb, this, std::placeholders::_1, std::placeholders::_2));
  spdlog::info("save service ready at {}/save", this->get_fully_qualified_name());

  // YAML config file (all parameters). Relative paths resolve against the tdfloc/config directory.
  std::string config_file;
  this->declare_parameter<std::string>("config", "kd0520.yaml");
  this->get_parameter<std::string>("config", config_file);
  if (config_file.empty() || config_file[0] != '/') {
    config_file = ament_index_cpp::get_package_share_directory("tdfloc") + "/config/" + config_file;
  }
  logger->info("config: {}", config_file);
  if (!std::ifstream(config_file)) {
    logger->critical("config file {} not found", config_file);
    abort();
  }
  tdfloc::GlobalConfig::instance(config_file);

  // launch-time map_path override (for switching prior maps without editing the configs).
  // Takes precedence over localization/map_path of the config; empty = no override.
  std::string map_path_override;
  this->declare_parameter<std::string>("map_path", std::string(""));
  this->get_parameter<std::string>("map_path", map_path_override);
  if (!map_path_override.empty()) {
    logger->info("Overriding localization map_path from ROS param: {}", map_path_override);
    tdfloc::GlobalConfig::instance()->override_param<std::string>("localization_override", "map_path", map_path_override);
  }

  tdfloc::Config config_ros(tdfloc::GlobalConfig::get_config_path("config_ros"));

  keep_raw_points = config_ros.param<bool>("tdfloc_ros", "keep_raw_points", false);
  imu_time_offset = config_ros.param<double>("tdfloc_ros", "imu_time_offset", 0.0);
  points_time_offset = config_ros.param<double>("tdfloc_ros", "points_time_offset", 0.0);
  acc_scale = config_ros.param<double>("tdfloc_ros", "acc_scale", 1.0);

  // Adaptive KF parameters for IMU acceleration filtering
  acc_kf_tau = config_ros.param<double>("tdfloc_ros", "acc_kf_tau", 0.5);
  acc_kf_Q = config_ros.param<double>("tdfloc_ros", "acc_kf_Q", 5.0);
  acc_kf_R_base = config_ros.param<double>("tdfloc_ros", "acc_kf_R_base", 2.0);
  acc_kf_innov_scale = config_ros.param<double>("tdfloc_ros", "acc_kf_innov_scale", 0.5);
  gravity_estimate = Eigen::Vector3d::Zero();
  acc_kf_state = Eigen::Vector3d::Zero();
  acc_kf_cov = Eigen::Matrix3d::Identity() * 100.0;
  last_imu_stamp = 0.0;

  tdfloc::Config config_sensors(tdfloc::GlobalConfig::get_config_path("config_sensors"));
  intensity_field = config_sensors.param<std::string>("sensors", "intensity_field", "intensity");
  ring_field = config_sensors.param<std::string>("sensors", "ring_field", "");

  // Setup GPU-based linearization
#ifdef BUILD_GTSAM_POINTS_GPU
  gtsam_points::LinearizationHook::register_hook([]() { return gtsam_points::create_nonlinear_factor_set_gpu(); });
#endif

  // Preprocessing
  time_keeper.reset(new tdfloc::TimeKeeper);
  preprocessor.reset(new tdfloc::CloudPreprocessor);

  // Odometry estimation
  tdfloc::Config config_odometry(tdfloc::GlobalConfig::get_config_path("config_odometry"));
  // gpu:=true (tdfloc_gpu.launch.py) selects the CUDA localization module with the same parameters.
  const bool use_gpu = this->declare_parameter<bool>("gpu", false);
  const std::string odometry_estimation_so_name =
    use_gpu ? std::string("liblocalization_estimation_gpu.so")
            : config_odometry.param<std::string>("odometry_estimation", "so_name", "liblocalization_estimation_cpu.so");
  spdlog::info("load {}", odometry_estimation_so_name);

  std::shared_ptr<tdfloc::OdometryEstimationBase> odom = OdometryEstimationBase::load_module(odometry_estimation_so_name);
  if (!odom) {
    spdlog::critical("failed to load odometry estimation module");
    abort();
  }
  odometry_estimation.reset(new tdfloc::AsyncOdometryEstimation(odom, odom->requires_imu()));

  // Sub mapping
  if (config_ros.param<bool>("tdfloc_ros", "enable_local_mapping", true)) {
    const std::string sub_mapping_so_name =
      tdfloc::Config(tdfloc::GlobalConfig::get_config_path("config_sub_mapping")).param<std::string>("sub_mapping", "so_name", "libsub_mapping.so");
    if (!sub_mapping_so_name.empty()) {
      spdlog::info("load {}", sub_mapping_so_name);
      auto sub = SubMappingBase::load_module(sub_mapping_so_name);
      if (sub) {
        sub_mapping.reset(new AsyncSubMapping(sub));
      }
    }
  }

  // Global mapping
  if (config_ros.param<bool>("tdfloc_ros", "enable_global_mapping", true)) {
    const std::string global_mapping_so_name =
      tdfloc::Config(tdfloc::GlobalConfig::get_config_path("config_global_mapping")).param<std::string>("global_mapping", "so_name", "libglobal_mapping.so");
    if (!global_mapping_so_name.empty()) {
      spdlog::info("load {}", global_mapping_so_name);
      auto global = GlobalMappingBase::load_module(global_mapping_so_name);
      if (global) {
        global_mapping.reset(new AsyncGlobalMapping(global));
      }
    }
  }

  // Extension modules
  const auto extensions = config_ros.param<std::vector<std::string>>("tdfloc_ros", "extension_modules");
  if (extensions && !extensions->empty()) {
    for (const auto& extension : *extensions) {
      if (extension.find("viewer") == std::string::npos && extension.find("monitor") == std::string::npos) {
        spdlog::warn("Extension modules are enabled!!");
        spdlog::warn("You must carefully check and follow the licenses of ext modules");
        break;
      }
    }

    for (const auto& extension : *extensions) {
      spdlog::info("load {}", extension);
      auto ext_module = ExtensionModule::load_module(extension);
      if (ext_module == nullptr) {
        spdlog::error("failed to load {}", extension);
        continue;
      } else {
        extension_modules.push_back(ext_module);

        auto ext_module_ros = std::dynamic_pointer_cast<ExtensionModuleROS2>(ext_module);
        if (ext_module_ros) {
          const auto subs = ext_module_ros->create_subscriptions(*this);
          extension_subs.insert(extension_subs.end(), subs.begin(), subs.end());
        }
      }
    }
  }

  // ROS-related
  using std::placeholders::_1;
  const std::string imu_topic = config_ros.param<std::string>("tdfloc_ros", "imu_topic", "");
  const std::string points_topic = config_ros.param<std::string>("tdfloc_ros", "points_topic", "");
  const std::string image_topic = config_ros.param<std::string>("tdfloc_ros", "image_topic", "");
  const std::string initial_pose_topic = config_ros.param<std::string>("tdfloc_ros", "initial_pose_topic", "/initialpose");
  const std::string global_map_topic = config_ros.param<std::string>("tdfloc_ros", "global_map_topic", "/map");

  // Subscribers
  rclcpp::SensorDataQoS default_imu_qos;
  default_imu_qos.get_rmw_qos_profile().depth = 5000;  // 500Hz IMU needs deeper queue
  auto qos = get_qos_settings(config_ros, "tdfloc_ros", "imu_qos", default_imu_qos);
  imu_sub = this->create_subscription<sensor_msgs::msg::Imu>(imu_topic, qos, std::bind(&TDFLocROS::imu_callback, this, _1));

  qos = get_qos_settings(config_ros, "tdfloc_ros", "points_qos");
  points_sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(points_topic, qos, std::bind(&TDFLocROS::points_callback, this, _1));
#ifdef BUILD_WITH_CV_BRIDGE
  qos = get_qos_settings(config_ros, "tdfloc_ros", "image_qos");
  image_sub = image_transport::create_subscription(this, image_topic, std::bind(&TDFLocROS::image_callback, this, _1), "raw", qos.get_rmw_qos_profile());
#endif

  auto initial_pose_qos = get_qos_settings(config_ros, "tdfloc_ros", "initial_pose_qos", rclcpp::SystemDefaultsQoS());
  initial_pose_sub = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    initial_pose_topic, initial_pose_qos, std::bind(&TDFLocROS::initial_pose_callback, this, _1));

  auto global_map_qos = get_qos_settings(config_ros, "tdfloc_ros", "global_map_qos", rclcpp::QoS(1).transient_local());
  global_map_sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    global_map_topic, global_map_qos, std::bind(&TDFLocROS::global_map_callback, this, _1));

  // KISS-Matcher slider bridge — RelocalizePanel publishes a packed
  // Float64MultiArray [voxel_size, min_inliers, use_quatro, enable] on
  // /kiss_matcher/refresh whenever a slider/checkbox changes. Forward to
  // OdometryEstimationCallbacks::on_kiss_matcher_param_update so localization
  // backends (CPU/GPU) pick up new params at runtime.
  rclcpp::QoS kiss_qos(1);
  kiss_qos.transient_local();   // match the panel's latched-equivalent
  kiss_matcher_refresh_sub = this->create_subscription<std_msgs::msg::Float64MultiArray>(
    "/kiss_matcher/refresh", kiss_qos,
    [](const std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
      if (msg->data.size() < 4) {
        spdlog::warn("/kiss_matcher/refresh: expected 4 fields, got {}", msg->data.size());
        return;
      }
      tdfloc::KissMatcherParams p;
      p.voxel_size = msg->data[0];
      p.min_inliers = static_cast<int>(msg->data[1]);
      p.use_quatro = msg->data[2] > 0.5;
      p.enable = msg->data[3] > 0.5;
      OdometryEstimationCallbacks::on_kiss_matcher_param_update(p);
    });

  // Incremental voxel map — legacy point-accumulate at current pose
  // (disabled by default; enabled via launch arg use_legacy_pcd_accumulate)
  this->declare_parameter<double>("pcd_voxel_size", 0.05);
  this->get_parameter<double>("pcd_voxel_size", pcd_voxel_size_);
  this->declare_parameter<bool>("use_legacy_pcd_accumulate", false);
  this->get_parameter<bool>("use_legacy_pcd_accumulate", use_legacy_pcd_accumulate_);
  inv_voxel_size_ = 1.0 / pcd_voxel_size_;
  pcd_save_interval_ = 10;
  scan_count_ = 0;

  OdometryEstimationCallbacks::on_update_new_frame.add([this](const EstimationFrame::ConstPtr& frame) {
    if (!use_legacy_pcd_accumulate_) return;
    if (dump_path.empty() || !frame->frame || frame->frame->size() == 0) return;
    const Eigen::Isometry3d T = frame->T_world_sensor();
    {
      std::lock_guard<std::mutex> lock(accumulated_points_mutex);
      for (int i = 0; i < frame->frame->size(); i++) {
        Eigen::Vector4d wp = T * frame->frame->points[i];
        VoxelKey key{(int)std::floor(wp.x() * inv_voxel_size_),
                     (int)std::floor(wp.y() * inv_voxel_size_),
                     (int)std::floor(wp.z() * inv_voxel_size_)};
        if (voxel_set_.insert(key).second) {
          accumulated_points.emplace_back(wp.x(), wp.y(), wp.z());
        }
      }
    }
    if (++scan_count_ % pcd_save_interval_ == 0) {
      save(dump_path);
    }
  });

  for (const auto& sub : this->extension_subscriptions()) {
    spdlog::debug("subscribe to {}", sub->topic);
    sub->create_subscriber(*this);
  }

  // Built-in IMU prediction: fixed-rate base_odom/imu_odom publisher. Driven directly from
  // imu_callback (ROS thread) and emitted on a steady wall-clock grid. Not an ext plugin.
  imu_prediction = std::make_unique<tdfloc::ImuPrediction>(this);

  // Start timer
  timer = this->create_wall_timer(std::chrono::milliseconds(1), [this]() { timer_callback(); });

  spdlog::debug("initialized");
}

TDFLocROS::~TDFLocROS() {
  spdlog::debug("quit");
  extension_modules.clear();
  // dump_on_unload handling moved to tdfloc_rosnode.cpp so PCD is saved
  // immediately after rclcpp::spin() exits, before sub_mapping->join() (which can hang).
}

const std::vector<std::shared_ptr<GenericTopicSubscription>>& TDFLocROS::extension_subscriptions() {
  return extension_subs;
}

void TDFLocROS::imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg) {
  spdlog::trace("IMU: {}.{}", msg->header.stamp.sec, msg->header.stamp.nanosec);

  const double imu_stamp = msg->header.stamp.sec + msg->header.stamp.nanosec / 1e9 + imu_time_offset;
  const Eigen::Vector3d linear_acc = acc_scale * Eigen::Vector3d(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
  const Eigen::Vector3d angular_vel(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);

  // === Adaptive KF for IMU acceleration ===
  // Innovation-based adaptive R: large innovation → trust prediction over measurement.
  // Handles saturation, spikes, any IMU anomaly without explicit thresholds.
  const double acc_norm = linear_acc.norm();

  // Gravity tracking (LPF on low-motion samples)
  if (acc_norm > 0.5 * 9.80665 && acc_norm < 1.3 * 9.80665) {
    if (gravity_estimate.isZero()) {
      gravity_estimate = linear_acc;
    } else {
      gravity_estimate = 0.99 * gravity_estimate + 0.01 * linear_acc;
    }
  }

  const double dt = (last_imu_stamp > 0.0) ? (imu_stamp - last_imu_stamp) : 0.005;
  last_imu_stamp = imu_stamp;

  if (acc_kf_state.isZero()) {
    acc_kf_state = linear_acc;
    acc_kf_cov = Eigen::Matrix3d::Identity() * 1.0;
  }

  Eigen::Vector3d acc_to_use = linear_acc;
  if (!gravity_estimate.isZero() && acc_kf_tau > 0.0) {
    // Predict: decay toward gravity
    const double decay = std::exp(-dt / acc_kf_tau);
    const Eigen::Vector3d x_pred = gravity_estimate + decay * (acc_kf_state - gravity_estimate);
    const Eigen::Matrix3d P_pred = decay * decay * acc_kf_cov + Eigen::Matrix3d::Identity() * acc_kf_Q * dt;

    // Update with adaptive R
    const Eigen::Vector3d innovation = linear_acc - x_pred;
    const double innov_ratio = innovation.norm() / (acc_kf_innov_scale * 9.80665);
    const double R_adaptive = acc_kf_R_base + acc_kf_R_base * innov_ratio * innov_ratio;

    const Eigen::Matrix3d R = Eigen::Matrix3d::Identity() * R_adaptive;
    const Eigen::Matrix3d S = P_pred + R;
    const Eigen::Matrix3d K = P_pred * S.inverse();

    acc_kf_state = x_pred + K * innovation;
    acc_kf_cov = (Eigen::Matrix3d::Identity() - K) * P_pred;
    acc_to_use = acc_kf_state;
  }

  if (!time_keeper->validate_imu_stamp(imu_stamp)) {
    return;
  }

  odometry_estimation->insert_imu(imu_stamp, acc_to_use, angular_vel);
  if (sub_mapping) {
    sub_mapping->insert_imu(imu_stamp, acc_to_use, angular_vel);
  }

  // Drive the built-in IMU prediction directly on the ROS thread (kept fresh even while the
  // odometry worker is busy with VGICP). Publishing is decoupled onto a wall-clock grid.
  if (imu_prediction) {
    imu_prediction->predict_imu(imu_stamp, acc_to_use, angular_vel);
  }
  if (global_mapping) {
    global_mapping->insert_imu(imu_stamp, acc_to_use, angular_vel);
  }
}

#ifdef BUILD_WITH_CV_BRIDGE
void TDFLocROS::image_callback(const sensor_msgs::msg::Image::ConstSharedPtr msg) {
  spdlog::trace("image: {}.{}", msg->header.stamp.sec, msg->header.stamp.nanosec);

  auto cv_image = cv_bridge::toCvCopy(msg, "bgr8");

  const double stamp = msg->header.stamp.sec + msg->header.stamp.nanosec / 1e9;
  odometry_estimation->insert_image(stamp, cv_image->image);
  if (sub_mapping) {
    sub_mapping->insert_image(stamp, cv_image->image);
  }
  if (global_mapping) {
    global_mapping->insert_image(stamp, cv_image->image);
  }
}
#endif

size_t TDFLocROS::points_callback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
  spdlog::trace("points: {}.{}", msg->header.stamp.sec, msg->header.stamp.nanosec);

  auto raw_points = tdfloc::extract_raw_points(*msg, intensity_field, ring_field);
  if (raw_points == nullptr) {
    spdlog::warn("failed to extract points from message");
    return 0;
  }

  raw_points->stamp += points_time_offset;
  time_keeper->process(raw_points);
  auto preprocessed = preprocessor->preprocess(raw_points);

  if (keep_raw_points) {
    preprocessed->raw_points = raw_points;
  }

  odometry_estimation->insert_frame(preprocessed);

  const size_t workload = odometry_estimation->workload();
  spdlog::debug("workload={}", workload);

  return workload;
}

void TDFLocROS::initial_pose_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {
  // RViz "2D Pose Estimate" → trigger localization re-init via callback.
  // The localization estimator (GLIL-CPU/GPU) registers a listener on
  // OdometryEstimationCallbacks::on_set_initial_pose at construction time.
  const auto& p = msg->pose.pose.position;
  const auto& q = msg->pose.pose.orientation;
  Eigen::Isometry3d T_map_imu = Eigen::Isometry3d::Identity();
  T_map_imu.translation() = Eigen::Vector3d(p.x, p.y, p.z);
  T_map_imu.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
  spdlog::info("Initial pose received from RViz: t=[{:.3f}, {:.3f}, {:.3f}], frame_id={}",
               p.x, p.y, p.z, msg->header.frame_id);
  OdometryEstimationCallbacks::on_set_initial_pose(T_map_imu);
}

void TDFLocROS::global_map_callback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
  spdlog::info("Global map received: points={}", msg->width * msg->height);

  auto raw_points = tdfloc::extract_raw_points(*msg, intensity_field, ring_field);
  if (!raw_points) {
    spdlog::warn("Failed to extract global map points");
    return;
  }
}

bool TDFLocROS::needs_wait() {
  for (const auto& ext_module : extension_modules) {
    if (ext_module->needs_wait()) {
      return true;
    }
  }

  return false;
}

void TDFLocROS::timer_callback() {
  for (const auto& ext_module : extension_modules) {
    if (!ext_module->ok()) {
      rclcpp::shutdown();
    }
  }

  std::vector<tdfloc::EstimationFrame::ConstPtr> estimation_frames;
  std::vector<tdfloc::EstimationFrame::ConstPtr> marginalized_frames;
  odometry_estimation->get_results(estimation_frames, marginalized_frames);

  if (sub_mapping) {
    for (const auto& frame : marginalized_frames) {
      sub_mapping->insert_frame(frame);
    }

    auto submaps = sub_mapping->get_results();
    if (global_mapping) {
      for (const auto& submap : submaps) {
        global_mapping->insert_submap(submap);
      }
    }
  }
}

void TDFLocROS::wait(bool auto_quit) {
  spdlog::info("waiting for odometry estimation");
  odometry_estimation->join();

  if (sub_mapping) {
    std::vector<tdfloc::EstimationFrame::ConstPtr> estimation_results;
    std::vector<tdfloc::EstimationFrame::ConstPtr> marginalized_frames;
    odometry_estimation->get_results(estimation_results, marginalized_frames);
    for (const auto& marginalized_frame : marginalized_frames) {
      sub_mapping->insert_frame(marginalized_frame);
    }

    spdlog::info("waiting for local mapping");
    sub_mapping->join();

    const auto submaps = sub_mapping->get_results();
    if (global_mapping) {
      for (const auto& submap : submaps) {
        global_mapping->insert_submap(submap);
      }
      spdlog::info("waiting for global mapping");
      global_mapping->join();
    }
  }

  if (!auto_quit) {
    bool terminate = false;
    while (!terminate && rclcpp::ok()) {
      for (const auto& ext_module : extension_modules) {
        terminate |= (!ext_module->ok());
      }
    }
  }
}

void TDFLocROS::save(const std::string& path) {
  // accept either a file path ("…/map.pcd") or a directory.
  //   - file path → use as-is, create parent dirs
  //   - directory → write "<basename>.pcd" inside
  std::filesystem::path p(path);
  std::filesystem::path dir;
  std::string pcd_path;
  if (p.extension() == ".pcd") {
    dir = p.parent_path();
    pcd_path = p.string();
  } else {
    dir = p;
    const std::string base = p.filename().string().empty() ? std::string("map") : p.filename().string();
    pcd_path = (dir / (base + ".pcd")).string();
  }
  if (!dir.empty()) {
    std::filesystem::create_directories(dir);
  }

  if (use_legacy_pcd_accumulate_) {
    std::lock_guard<std::mutex> lock(accumulated_points_mutex);
    if (accumulated_points.empty()) {
      spdlog::warn("No accumulated points to save (legacy)");
      return;
    }
    pcl::PointCloud<pcl::PointXYZ> cloud;
    cloud.resize(accumulated_points.size());
    for (size_t i = 0; i < accumulated_points.size(); i++) {
      cloud[i].x = accumulated_points[i].x();
      cloud[i].y = accumulated_points[i].y();
      cloud[i].z = accumulated_points[i].z();
    }
    pcl::io::savePCDFileBinary(pcd_path, cloud);
    spdlog::info("Saved legacy PCD: {} ({} pts, voxel={:.3f}m)", pcd_path, cloud.size(), pcd_voxel_size_);
    return;
  }

  if (!global_mapping) {
    spdlog::warn("global_mapping disabled — cannot export global PCD; enable_global_mapping or use_legacy_pcd_accumulate=true");
    return;
  }

  const auto cloud = global_mapping->export_points();
  if (cloud.empty()) {
    spdlog::warn("global_mapping->export_points returned empty cloud, skipping PCD save");
    return;
  }

  std::ofstream ofs(pcd_path, std::ios::binary);
  if (!ofs) {
    spdlog::error("failed to open {} for writing", pcd_path);
    return;
  }
  ofs << "# .PCD v0.7 - Point Cloud Data file format\n";
  ofs << "VERSION 0.7\n";
  ofs << "FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n";
  ofs << "WIDTH " << cloud.size() << "\n";
  ofs << "HEIGHT 1\n";
  ofs << "VIEWPOINT 0 0 0 1 0 0 0\n";
  ofs << "POINTS " << cloud.size() << "\n";
  ofs << "DATA binary\n";

  for (size_t i = 0; i < cloud.size(); i++) {
    const float xyz[3] = {
      static_cast<float>(cloud[i].x()),
      static_cast<float>(cloud[i].y()),
      static_cast<float>(cloud[i].z())
    };
    ofs.write(reinterpret_cast<const char*>(xyz), sizeof(xyz));
  }
  spdlog::info("Saved global-mapping PCD: {} ({} pts)", pcd_path, cloud.size());
}

// service wrapper — "ros2 service call /tdfloc_ros/save std_srvs/srv/Trigger"
void TDFLocROS::saveCb(const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
                     std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
  // Read freshest dump_path (may have been updated via parameter)
  std::string cur_path;
  this->get_parameter<std::string>("dump_path", cur_path);
  if (cur_path.empty()) cur_path = dump_path;
  if (cur_path.empty()) {
    res->success = false;
    res->message = "dump_path is empty; set it via ros2 param set first.";
    spdlog::warn("save service: {}", res->message);
    return;
  }
  spdlog::info("save service: saving to {}", cur_path);
  try {
    save(cur_path);
    res->success = true;
    res->message = "saved to " + cur_path;
  } catch (const std::exception& e) {
    res->success = false;
    res->message = std::string("save threw: ") + e.what();
    spdlog::error("save service failed: {}", res->message);
  }
}

}  // namespace tdfloc

RCLCPP_COMPONENTS_REGISTER_NODE(tdfloc::TDFLocROS);
