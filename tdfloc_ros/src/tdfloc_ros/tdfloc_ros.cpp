#include <tdfloc_ros/tdfloc_ros.hpp>

#include <deque>
#include <fstream>
#include <thread>
#include <iostream>
#include <functional>
#include <filesystem>
#include <boost/format.hpp>
#include <spdlog/spdlog.h>
#include <spdlog/sinks/basic_file_sink.h>
#include <spdlog/sinks/stdout_color_sinks.h>

#include <ros/ros.h>
#include <ros/package.h>

#include <sensor_msgs/Imu.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Empty.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>

#ifdef BUILD_WITH_CV_BRIDGE
#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#endif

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
#include <tdfloc/util/extension_module_ros.hpp>
#include <tdfloc_ext/imu_prediction_module.hpp>
#include <tdfloc_ros/rviz_viewer.hpp>
#include <tdfloc/preprocess/cloud_preprocessor.hpp>
#include <tdfloc/odometry/async_odometry_estimation.hpp>
#include <tdfloc/mapping/async_sub_mapping.hpp>
#include <tdfloc/mapping/async_global_mapping.hpp>
#include <tdfloc/odometry/callbacks.hpp>

namespace tdfloc {

TDFLocROS::TDFLocROS(ros::NodeHandle& nh, ros::NodeHandle& pnh) : nh_(nh), pnh_(pnh) {
  // Setup logger
  auto logger = spdlog::stdout_color_mt("tdfloc");
  logger->sinks().push_back(get_ringbuffer_sink());
  spdlog::set_default_logger(logger);

  bool debug = false;
  pnh_.param<bool>("debug", debug, false);

  if (debug) {
    spdlog::info("enable debug printing");
    auto file_sink = std::make_shared<spdlog::sinks::basic_file_sink_mt>("/tmp/tdfloc_log.log", true);
    logger->sinks().push_back(file_sink);
    logger->set_level(spdlog::level::trace);

    print_system_info(logger);
  }

  dump_on_unload = false;
  pnh_.param<bool>("dump_on_unload", dump_on_unload, false);
  pnh_.param<std::string>("dump_path", dump_path, std::string("/tmp/dump"));

  if (dump_on_unload) {
    spdlog::info("dump_on_unload={} dump_path={}", dump_on_unload, dump_path);
  }

  // on-demand save service. Trigger with:
  //        rosservice call /tdfloc_ros/save
  //      Saves to whatever dump_path currently holds (read fresh each call
  //      so `rosparam set /tdfloc_ros/dump_path …` can override). Does NOT
  //      drain the pipeline — just snapshots the current global map.
  save_srv_ = pnh_.advertiseService("save", &TDFLocROS::saveCb, this);
  spdlog::info("save service ready at {}/save", pnh_.getNamespace());

  // YAML config file (all parameters). Relative paths resolve against the tdfloc/config directory.
  std::string config_file;
  pnh_.param<std::string>("config", config_file, std::string("kd0520.yaml"));
  if (config_file.empty() || config_file[0] != '/') {
    config_file = ros::package::getPath("tdfloc") + "/config/" + config_file;
  }
  logger->info("config: {}", config_file);
  if (!std::ifstream(config_file)) {
    logger->critical("config file {} not found", config_file);
    abort();
  }
  tdfloc::GlobalConfig::instance(config_file);

  // Override map_path from ROS param if provided
  std::string map_path_override;
  pnh_.param<std::string>("map_path", map_path_override, std::string(""));
  if (!map_path_override.empty()) {
    logger->info("Overriding localization map_path from ROS param: {}", map_path_override);
    tdfloc::GlobalConfig::instance()->override_param<std::string>("localization_override", "map_path", map_path_override);
  }

  tdfloc::Config config_ros(tdfloc::GlobalConfig::get_config_path("config_ros"));

  keep_raw_points = config_ros.param<bool>("tdfloc_ros", "keep_raw_points", false);
  imu_time_offset = config_ros.param<double>("tdfloc_ros", "imu_time_offset", 0.0);
  points_time_offset = config_ros.param<double>("tdfloc_ros", "points_time_offset", 0.0);
  acc_scale = config_ros.param<double>("tdfloc_ros", "acc_scale", 1.0);

  // Adaptive KF parameters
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
  // gpu:=true (tdfloc_gpu.launch) selects the CUDA localization module with the same parameters.
  bool use_gpu = false;
  pnh_.param<bool>("gpu", use_gpu, false);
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

        // Keep a handle to the IMU prediction module so the IMU callback can drive its forward
        // prediction directly on the ROS thread, decoupled from the odometry worker.
        if (auto imu_pred = std::dynamic_pointer_cast<tdfloc::IMUPredictionModule>(ext_module)) {
          imu_pred_module_ = imu_pred;
        }

        auto ext_module_ros = std::dynamic_pointer_cast<ExtensionModuleROS>(ext_module);
        if (ext_module_ros) {
          const auto subs = ext_module_ros->create_subscriptions();
          for (auto& sub : subs) {
            sub->create_subscriber(nh_);
          }
          extension_subs.insert(extension_subs.end(), subs.begin(), subs.end());

          auto rviz_viewer = std::dynamic_pointer_cast<RvizViewer>(ext_module);
          if (rviz_viewer) {
            rviz_viewer->setup_ros(pnh_);
          }
        }
      }
    }
  }

  // ROS subscribers
  const std::string imu_topic = config_ros.param<std::string>("tdfloc_ros", "imu_topic", "");
  const std::string points_topic = config_ros.param<std::string>("tdfloc_ros", "points_topic", "");
  const std::string image_topic = config_ros.param<std::string>("tdfloc_ros", "image_topic", "");

  const std::string initial_pose_topic = config_ros.param<std::string>("tdfloc_ros", "initial_pose_topic", "/initialpose");
  const std::string global_map_topic = config_ros.param<std::string>("tdfloc_ros", "global_map_topic", "/map");

  imu_sub = nh_.subscribe(imu_topic, 5000, &TDFLocROS::imu_callback, this);
  points_sub = nh_.subscribe<sensor_msgs::PointCloud2>(points_topic, 100,
    [this](const sensor_msgs::PointCloud2::ConstPtr& msg) { this->points_callback(msg); });
#ifdef BUILD_WITH_CV_BRIDGE
  image_transport::ImageTransport it(nh_);
  image_sub = it.subscribe(image_topic, 10, &TDFLocROS::image_callback, this);
#endif

  initial_pose_sub = nh_.subscribe(initial_pose_topic, 10, &TDFLocROS::initial_pose_callback, this);
  global_map_sub = nh_.subscribe(global_map_topic, 1, &TDFLocROS::global_map_callback, this);

  boost::function<void(const std_msgs::Empty::ConstPtr&)> kiss_refresh_cb =
    [](const std_msgs::Empty::ConstPtr&) {
      ros::NodeHandle nh;
      tdfloc::KissMatcherParams p;
      nh.getParam("/kiss_matcher/voxel_size", p.voxel_size);
      nh.getParam("/kiss_matcher/min_inliers", p.min_inliers);
      nh.getParam("/kiss_matcher/use_quatro", p.use_quatro);
      nh.getParam("/kiss_matcher/enable", p.enable);
      nh.getParam("/kiss_matcher/robin_noise_bound_gain", p.robin_noise_bound_gain);
      nh.getParam("/kiss_matcher/solver_noise_bound_gain", p.solver_noise_bound_gain);
      nh.getParam("/kiss_matcher/num_accum_frames", p.num_accum_frames);
      nh.getParam("/kiss_matcher/use_ratio_test", p.use_ratio_test);
      nh.getParam("/kiss_matcher/scan_z_filter_enable", p.scan_z_filter_enable);
      nh.getParam("/kiss_matcher/scan_z_min", p.scan_z_min);
      nh.getParam("/kiss_matcher/scan_z_max", p.scan_z_max);
      nh.getParam("/kiss_matcher/map_z_filter_enable", p.map_z_filter_enable);
      nh.getParam("/kiss_matcher/map_z_min", p.map_z_min);
      nh.getParam("/kiss_matcher/map_z_max", p.map_z_max);
      nh.getParam("/kiss_matcher/map_crop_enable", p.map_crop_enable);
      nh.getParam("/kiss_matcher/map_crop_radius", p.map_crop_radius);
      OdometryEstimationCallbacks::on_kiss_matcher_param_update(p);
    };
  kiss_matcher_refresh_sub = nh_.subscribe<std_msgs::Empty>("/kiss_matcher/refresh", 1, kiss_refresh_cb);

  // Dynamic reconfigure server (shows up in rqt_reconfigure under ~/kiss_matcher).
  // The callback fires once on startup with the cfg defaults (kept in sync with
  // config_localization.yaml) and on every rqt edit thereafter.
  kiss_matcher_cfg_server_ =
    std::make_unique<dynamic_reconfigure::Server<tdfloc_ros::KissMatcherConfig>>(ros::NodeHandle("~kiss_matcher"));
  kiss_matcher_cfg_server_->setCallback(
    [this](tdfloc_ros::KissMatcherConfig& config, uint32_t level) { kiss_matcher_reconfigure_callback(config, level); });

  // Incremental voxel map — legacy point-accumulate at current pose (disabled by default)
  pnh_.param<std::string>("dump_path", dump_path, std::string(""));
  pnh_.param<double>("pcd_voxel_size", pcd_voxel_size_, 0.05);
  pnh_.param<bool>("use_legacy_pcd_accumulate", use_legacy_pcd_accumulate_, false);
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

  // Start timer
  timer = nh_.createTimer(ros::Duration(0.001), &TDFLocROS::timer_callback, this);

  spdlog::debug("initialized");
}

TDFLocROS::~TDFLocROS() {
  spdlog::debug("quit");
  extension_modules.clear();
  // dump_on_unload handling moved to main (tdfloc_rosnode.cpp) so PCD is saved
  // immediately after ros::spin() exits, before sub_mapping->join() (which can hang).
}

const std::vector<std::shared_ptr<GenericTopicSubscription>>& TDFLocROS::extension_subscriptions() {
  return extension_subs;
}

void TDFLocROS::kiss_matcher_reconfigure_callback(tdfloc_ros::KissMatcherConfig& config, uint32_t /*level*/) {
  // Forward rqt_reconfigure edits to the odometry estimation module, which rebuilds
  // the KISS-Matcher when any of these values change.
  tdfloc::KissMatcherParams p;
  p.voxel_size = config.voxel_size;
  p.min_inliers = config.min_inliers;
  p.use_quatro = config.use_quatro;
  p.enable = config.enable;
  p.robin_noise_bound_gain = config.robin_noise_bound_gain;
  p.solver_noise_bound_gain = config.solver_noise_bound_gain;
  p.num_accum_frames = config.num_accum_frames;
  p.use_ratio_test = config.use_ratio_test;
  p.scan_z_filter_enable = config.scan_z_filter_enable;
  p.scan_z_min = config.scan_z_min;
  p.scan_z_max = config.scan_z_max;
  p.map_z_filter_enable = config.map_z_filter_enable;
  p.map_z_min = config.map_z_min;
  p.map_z_max = config.map_z_max;
  p.map_crop_enable = config.map_crop_enable;
  p.map_crop_radius = config.map_crop_radius;
  OdometryEstimationCallbacks::on_kiss_matcher_param_update(p);
}

void TDFLocROS::imu_callback(const sensor_msgs::Imu::ConstPtr& msg) {
  const double imu_stamp = msg->header.stamp.toSec() + imu_time_offset;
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

  // IMU-rate forward prediction on the ROS callback thread (NOT the odometry worker thread),
  // so base_odom stays fresh at IMU rate even while the worker is busy with VGICP. Uses the
  // adaptive-KF gravity-compensated acc (acc_to_use), same as the estimator.
  if (imu_pred_module_) {
    imu_pred_module_->predict_imu(imu_stamp, acc_to_use, angular_vel);
  }

  odometry_estimation->insert_imu(imu_stamp, acc_to_use, angular_vel);
  if (sub_mapping) {
    sub_mapping->insert_imu(imu_stamp, acc_to_use, angular_vel);
  }
  if (global_mapping) {
    global_mapping->insert_imu(imu_stamp, acc_to_use, angular_vel);
  }
}

#ifdef BUILD_WITH_CV_BRIDGE
void TDFLocROS::image_callback(const sensor_msgs::Image::ConstPtr& msg) {
  auto cv_image = cv_bridge::toCvCopy(msg, "bgr8");

  const double stamp = msg->header.stamp.toSec();
  odometry_estimation->insert_image(stamp, cv_image->image);
  if (sub_mapping) {
    sub_mapping->insert_image(stamp, cv_image->image);
  }
  if (global_mapping) {
    global_mapping->insert_image(stamp, cv_image->image);
  }
}
#endif

size_t TDFLocROS::points_callback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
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

void TDFLocROS::initial_pose_callback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg) {
  spdlog::info("Initial pose received: frame_id={}", msg->header.frame_id);
}

void TDFLocROS::global_map_callback(const sensor_msgs::PointCloud2::ConstPtr& msg) {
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

void TDFLocROS::timer_callback(const ros::TimerEvent& event) {
  for (const auto& ext_module : extension_modules) {
    if (!ext_module->ok()) {
      ros::shutdown();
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
    while (!terminate && ros::ok()) {
      for (const auto& ext_module : extension_modules) {
        terminate |= (!ext_module->ok());
      }
    }
  }
}

void TDFLocROS::save(const std::string& path) {
  // accept either a file path ("…/map.pcd") or a directory.
  //      - file path → use as-is, create parent dirs
  //      - directory → write "<basename>.pcd" inside
  //      Previous code treated everything as a directory, producing
  //      "<dir>/foo.pcd/foo.pcd.pcd" when callers passed an actual .pcd path.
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

// service wrapper — allows "rosservice call /tdfloc_ros/save" at any time
bool TDFLocROS::saveCb(std_srvs::Trigger::Request& /*req*/,
                     std_srvs::Trigger::Response& res)
{
  std::string cur_path;
  pnh_.param<std::string>("dump_path", cur_path, dump_path);
  if (cur_path.empty()) {
    res.success = false;
    res.message = "dump_path is empty; set it via rosparam first.";
    spdlog::warn("save service: {}", res.message);
    return true;
  }
  spdlog::info("save service: saving to {}", cur_path);
  try {
    save(cur_path);
    res.success = true;
    res.message = "saved to " + cur_path;
  } catch (const std::exception& e) {
    res.success = false;
    res.message = std::string("save threw: ") + e.what();
    spdlog::error("save service failed: {}", res.message);
  }
  return true;
}

}  // namespace tdfloc
