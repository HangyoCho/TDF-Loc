#include <tdfloc/odometry/localization_estimation_cpu.hpp>

#include <cmath>
#include <algorithm>
#include <spdlog/spdlog.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <gtsam/inference/Symbol.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/ISAM2Params.h>
#include <gtsam/navigation/ImuBias.h>

#include <gtsam_points/types/point_cloud_cpu.hpp>
#include <gtsam_points/types/gaussian_voxelmap_cpu.hpp>
#include <gtsam_points/types/gaussian_voxelmap.hpp>
#include <gtsam_points/factors/integrated_vgicp_factor.hpp>
#include <tdfloc/odometry/integrated_gnc_vgicp_factor.hpp>
#include <gtsam_points/factors/integrated_gicp_factor.hpp>
#include <gtsam_points/ann/ivox.hpp>
#include <gtsam_points/ann/kdtree2.hpp>
#include <gtsam_points/optimizers/incremental_fixed_lag_smoother_with_fallback.hpp>

#include <tdfloc/util/config.hpp>
#include <tdfloc/common/cloud_covariance_estimation.hpp>
#include <tdfloc/odometry/callbacks.hpp>

#ifdef TDFLOC_USE_KISS_MATCHER
#include <kiss_matcher/KISSMatcher.hpp>
#include <kiss_matcher/points/downsampling.hpp>
#endif

namespace tdfloc {

using Callbacks = OdometryEstimationCallbacks;

using gtsam::symbol_shorthand::B;
using gtsam::symbol_shorthand::V;
using gtsam::symbol_shorthand::X;

// ============================================================
// LocalizationEstimationCPUParams
// ============================================================

LocalizationEstimationCPUParams::LocalizationEstimationCPUParams() : OdometryEstimationCPUParams() {
  Config config(GlobalConfig::get_config_path("config_localization"));

  // Map loading params — check for launch-time override first, then fall back to config file
  auto map_path_override = GlobalConfig::instance()->param<std::string>("localization_override", "map_path");
  map_path = map_path_override ? *map_path_override : config.param<std::string>("localization", "map_path", "");
  reloc_map_path = config.param<std::string>("localization", "reloc_map_path", "");
  map_voxel_resolution = config.param<double>("localization", "map_voxel_resolution", 0.5);
  map_voxelmap_levels = config.param<int>("localization", "map_voxelmap_levels", 2);
  map_voxelmap_scaling_factor = config.param<double>("localization", "map_voxelmap_scaling_factor", 2.0);
  // Reloc-map voxelmap params (Nav Goal GICP). Default to the localization-map values.
  reloc_map_voxel_resolution = config.param<double>("localization", "reloc_map_voxel_resolution", map_voxel_resolution);
  reloc_map_voxelmap_levels = config.param<int>("localization", "reloc_map_voxelmap_levels", map_voxelmap_levels);
  reloc_map_voxelmap_scaling_factor = config.param<double>("localization", "reloc_map_voxelmap_scaling_factor", map_voxelmap_scaling_factor);

  // Initial pose params
  init_by_params = config.param<bool>("localization", "init_by_params", false);
  init_T_world_imu_loc = Eigen::Isometry3d::Identity();

  if (init_by_params) {
    std::string init_pose_str = config.param<std::string>("localization", "init_T_world_imu", "");
    if (!init_pose_str.empty()) {
      std::stringstream ss(init_pose_str);
      std::string token;
      std::vector<double> values;
      while (std::getline(ss, token, ',')) {
        values.push_back(std::stod(token));
      }
      if (values.size() == 7) {
        init_T_world_imu_loc.translation() = Eigen::Vector3d(values[0], values[1], values[2]);
        init_T_world_imu_loc.linear() = Eigen::Quaterniond(values[6], values[3], values[4], values[5]).toRotationMatrix();
      }
    }
  }

  // Scan-to-map registration params
  enable_scan_to_map = config.param<bool>("localization", "enable_scan_to_map", true);
  scan_to_map = config.param<std::string>("localization", "scan_to_map", "tdf");
  scan_to_map_weight = config.param<double>("localization", "scan_to_map_weight", 1.0);

  // Point-to-TDF scan-to-map (same keys / defaults as LocalizationEstimationGPU)
  tdf_resolution = config.param<double>("localization", "tdf_resolution", 0.2);
  tdf_truncation = config.param<double>("localization", "tdf_truncation", 1.0);
  tdf_sigma = config.param<double>("localization", "tdf_sigma", 0.1);
  tdf_robust_kernel = config.param<std::string>("localization", "tdf_robust_kernel", "cauchy");
  tdf_huber_delta = config.param<double>("localization", "tdf_huber_delta", 1.345);
  tdf_dcs_phi0 = config.param<double>("localization", "tdf_dcs_phi0", 1.0);
  tdf_num_threads = config.param<int>("localization", "tdf_num_threads", 4);

  // GNC robust scan-to-map weighting
  enable_gnc = config.param<bool>("localization", "enable_gnc", false);
  gnc_noise_bound = config.param<double>("localization", "gnc_noise_bound", 1.0);
  gnc_mu_init = config.param<double>("localization", "gnc_mu_init", 100.0);
  gnc_mu_decay = config.param<double>("localization", "gnc_mu_decay", 0.7);

  // Scan-to-scan / keyframe params (from "odometry_estimation")
  {
    Config odom_config(GlobalConfig::get_config_path("config_odometry"));
    full_connection_window_size = odom_config.param<int>("odometry_estimation", "full_connection_window_size", 2);
    max_num_keyframes = odom_config.param<int>("odometry_estimation", "max_num_keyframes", 10);
    keyframe_update_strategy = odom_config.param<std::string>("odometry_estimation", "keyframe_update_strategy", "OVERLAP");
    keyframe_min_overlap = odom_config.param<double>("odometry_estimation", "keyframe_min_overlap", 0.1);
    keyframe_max_overlap = odom_config.param<double>("odometry_estimation", "keyframe_max_overlap", 0.9);
    keyframe_delta_trans = odom_config.param<double>("odometry_estimation", "keyframe_delta_trans", 1.0);
    keyframe_delta_rot = odom_config.param<double>("odometry_estimation", "keyframe_delta_rot", 0.25);
    occupancy_grid_resolution = odom_config.param<double>("odometry_estimation", "occupancy_grid_resolution", 0.5);
  }

  // IMU-rate odometry output (REMOVED - use tdfloc_ext imu_prediction module instead)
  // enable_imu_rate_odom = config.param<bool>("localization", "enable_imu_rate_odom", false);

#ifdef TDFLOC_USE_KISS_MATCHER
  enable_kiss_matcher = config.param<bool>("localization", "enable_kiss_matcher", false);
  kiss_matcher_voxel_size = config.param<double>("localization", "kiss_matcher_voxel_size", 0.5);
  kiss_matcher_use_quatro = config.param<bool>("localization", "kiss_matcher_use_quatro", false);
  kiss_matcher_min_inliers = config.param<int>("localization", "kiss_matcher_min_inliers", 10);
  kiss_matcher_robin_noise_bound_gain = config.param<double>("localization", "kiss_matcher_robin_noise_bound_gain", 1.0);
  kiss_matcher_solver_noise_bound_gain = config.param<double>("localization", "kiss_matcher_solver_noise_bound_gain", 0.75);
  kiss_matcher_num_accum_frames = config.param<int>("localization", "kiss_matcher_num_accum_frames", 20);
  kiss_matcher_use_ratio_test = config.param<bool>("localization", "kiss_matcher_use_ratio_test", true);
  kiss_matcher_scan_z_filter_enable = config.param<bool>("localization", "kiss_matcher_scan_z_filter_enable", false);
  kiss_matcher_scan_z_min = config.param<double>("localization", "kiss_matcher_scan_z_min", -1e3);
  kiss_matcher_scan_z_max = config.param<double>("localization", "kiss_matcher_scan_z_max", 1e3);
  kiss_matcher_map_z_filter_enable = config.param<bool>("localization", "kiss_matcher_map_z_filter_enable", false);
  kiss_matcher_map_z_min = config.param<double>("localization", "kiss_matcher_map_z_min", -1e3);
  kiss_matcher_map_z_max = config.param<double>("localization", "kiss_matcher_map_z_max", 1e3);
  kiss_matcher_map_crop_enable = config.param<bool>("localization", "kiss_matcher_map_crop_enable", false);
  kiss_matcher_map_crop_radius = config.param<double>("localization", "kiss_matcher_map_crop_radius", 15.0);
#endif
}

LocalizationEstimationCPUParams::~LocalizationEstimationCPUParams() {}

// ============================================================
// LocalizationEstimationCPU
// ============================================================

LocalizationEstimationCPU::LocalizationEstimationCPU(const LocalizationEstimationCPUParams& params)
: OdometryEstimationCPU(params),
  map_voxel_resolution_(params.map_voxel_resolution),
  map_voxelmap_levels_(params.map_voxelmap_levels),
  map_voxelmap_scaling_factor_(params.map_voxelmap_scaling_factor),
  reloc_map_voxel_resolution_(params.reloc_map_voxel_resolution),
  reloc_map_voxelmap_levels_(params.reloc_map_voxelmap_levels),
  reloc_map_voxelmap_scaling_factor_(params.reloc_map_voxelmap_scaling_factor),
  enable_scan_to_map_(params.enable_scan_to_map),
  use_vgicp_scan_to_map_(false),
  use_tdf_scan_to_map_(false),
  scan_to_map_weight_(params.scan_to_map_weight),
  enable_gnc_(params.enable_gnc),
  gnc_noise_bound_(params.gnc_noise_bound),
  gnc_mu_init_(params.gnc_mu_init),
  gnc_mu_decay_(params.gnc_mu_decay),
  full_connection_window_size_(params.full_connection_window_size),
  max_num_keyframes_(params.max_num_keyframes),
  keyframe_update_strategy_(params.keyframe_update_strategy),
  keyframe_min_overlap_(params.keyframe_min_overlap),
  keyframe_max_overlap_(params.keyframe_max_overlap),
  keyframe_delta_trans_(params.keyframe_delta_trans),
  keyframe_delta_rot_(params.keyframe_delta_rot),
  localized_(false),
  init_T_map_imu_(Eigen::Isometry3d::Identity()),
  gravity_aligned_rotation_(Eigen::Matrix3d::Identity()),
  needs_relocalize_(false),
  pending_relocalize_pose_(Eigen::Isometry3d::Identity()),
  relocalize_is_3d_(false),
  prior_map_published_(false),
  needs_smoother_reset_(false) {

  spdlog::info("[TDF-Loc][CPU] Initializing LocalizationEstimationCPU");
  spdlog::info("[TDF-Loc][CPU] Map voxel resolution: {}", map_voxel_resolution_);
  spdlog::info("[TDF-Loc][CPU] Map voxelmap levels: {}", map_voxelmap_levels_);
  spdlog::info("[TDF-Loc][CPU] Enable scan-to-map: {}", enable_scan_to_map_);

  // Scan-to-map factor selection + point-to-TDF params (must be set before load_prior_map() below).
  if (!parse_scan_to_map_mode(params.scan_to_map, &use_vgicp_scan_to_map_, &use_tdf_scan_to_map_)) {
    spdlog::error("[TDF-Loc][TDF] invalid scan_to_map \"{}\" (expected \"tdf\", \"vgicp\" or \"tdf+vgicp\")", params.scan_to_map);
    abort();
  }
  tdf_map_params_.resolution = params.tdf_resolution;
  tdf_map_params_.truncation = params.tdf_truncation;
  tdf_factor_params_.sigma = params.tdf_sigma;
  tdf_factor_params_.huber_delta = params.tdf_huber_delta;
  tdf_factor_params_.dcs_phi0 = params.tdf_dcs_phi0;
  tdf_factor_params_.num_threads = params.tdf_num_threads;
  if (!parse_tdf_robust_kernel(params.tdf_robust_kernel, &tdf_factor_params_.robust)) {
    spdlog::error("[TDF-Loc][TDF] invalid tdf_robust_kernel \"{}\" (expected \"none\", \"huber\", \"cauchy\" or \"dcs\")", params.tdf_robust_kernel);
    abort();
  }
  spdlog::info("[TDF-Loc][CPU] Scan-to-map factor: {}", params.scan_to_map);
  if (enable_scan_to_map_ && use_tdf_scan_to_map_) {
    spdlog::info(
      "[TDF-Loc][TDF] point-to-TDF scan-to-map (CPU): res={:.3f}m mu_t={:.2f}m sigma={:.3f}m kernel={} threads={}",
      params.tdf_resolution,
      params.tdf_truncation,
      params.tdf_sigma,
      params.tdf_robust_kernel,
      params.tdf_num_threads);
  }

#ifdef TDFLOC_USE_KISS_MATCHER
  enable_kiss_matcher_ = params.enable_kiss_matcher;
  kiss_matcher_min_inliers_ = params.kiss_matcher_min_inliers;
  kiss_matcher_voxel_size_runtime_ = params.kiss_matcher_voxel_size;
  kiss_matcher_use_quatro_runtime_ = params.kiss_matcher_use_quatro;
  kiss_matcher_robin_noise_bound_gain_ = params.kiss_matcher_robin_noise_bound_gain;
  kiss_matcher_solver_noise_bound_gain_ = params.kiss_matcher_solver_noise_bound_gain;
  kiss_matcher_num_accum_frames_ = params.kiss_matcher_num_accum_frames;
  kiss_matcher_use_ratio_test_ = params.kiss_matcher_use_ratio_test;
  kiss_matcher_scan_z_filter_enable_ = params.kiss_matcher_scan_z_filter_enable;
  kiss_matcher_scan_z_min_ = params.kiss_matcher_scan_z_min;
  kiss_matcher_scan_z_max_ = params.kiss_matcher_scan_z_max;
  kiss_matcher_map_z_filter_enable_ = params.kiss_matcher_map_z_filter_enable;
  kiss_matcher_map_z_min_ = params.kiss_matcher_map_z_min;
  kiss_matcher_map_z_max_ = params.kiss_matcher_map_z_max;
  kiss_matcher_map_crop_enable_ = params.kiss_matcher_map_crop_enable;
  kiss_matcher_map_crop_radius_ = params.kiss_matcher_map_crop_radius;
  needs_global_relocalize_ = false;
#endif

  // Auto load map if path is specified
  if (!params.map_path.empty()) {
    load_prior_map(params.map_path);
  }

  // Relocalization map: Nav Goal scan-to-map GICP voxelmaps (+ KISS-Matcher target if enabled).
  // Falls back to the localization map when reloc_map_path is unset.
  {
    const std::string reloc_path = params.reloc_map_path.empty() ? params.map_path : params.reloc_map_path;
    if (!reloc_path.empty()) {
      load_reloc_map(reloc_path);
    }
  }

  // Set initial pose if specified
  if (params.init_by_params) {
    set_initial_pose(params.init_T_world_imu_loc);
  }

  // Register callback for RViz initial pose (2D Pose Estimate tool)
  Callbacks::on_set_initial_pose.add([this](const Eigen::Isometry3d& T_map_imu) {
    std::lock_guard<std::mutex> lock(relocalize_mutex_);
    pending_relocalize_pose_ = T_map_imu;
    relocalize_is_3d_ = false;  // RViz 2D: x, y, yaw only
    needs_relocalize_ = true;
    spdlog::info("[TDF-Loc][CPU] Relocalization requested (2D): t=[{:.3f}, {:.3f}, {:.3f}]",
                 T_map_imu.translation().x(), T_map_imu.translation().y(), T_map_imu.translation().z());
  });

  // Register callback for RViz "2D Nav Goal": move pose to the clicked location and
  // refine it with a scan-to-map VGICP registration (independent of KISS-Matcher).
  Callbacks::on_global_relocalize_seed.add([this](const Eigen::Isometry3d& T_map_imu) {
    {
      std::lock_guard<std::mutex> lock(relocalize_mutex_);
      nav_goal_pose_ = T_map_imu;
    }
    needs_nav_goal_register_ = true;
    spdlog::info("[TDF-Loc][CPU] Nav Goal received: t=[{:.3f}, {:.3f}, {:.3f}] -> scan-to-map registration queued",
                 T_map_imu.translation().x(), T_map_imu.translation().y(), T_map_imu.translation().z());
  });

#ifdef TDFLOC_USE_KISS_MATCHER
  if (enable_kiss_matcher_) {
    kiss_matcher::KISSMatcherConfig km_config(
      static_cast<float>(params.kiss_matcher_voxel_size),
      true,   // use_voxel_sampling
      params.kiss_matcher_use_quatro,
      1.0f,   // thr_linearity (KISS-Matcher default)
      5000,   // num_max_corr (KISS-Matcher default)
      3.0f,   // normal_r_gain (KISS-Matcher default)
      5.0f,   // fpfh_r_gain (KISS-Matcher default)
      static_cast<float>(params.kiss_matcher_robin_noise_bound_gain),
      static_cast<float>(params.kiss_matcher_solver_noise_bound_gain));
    km_config.use_ratio_test_ = params.kiss_matcher_use_ratio_test;
    kiss_matcher_ = std::make_unique<kiss_matcher::KISSMatcher>(km_config);
    spdlog::info("[TDF-Loc][CPU] KISS-Matcher initialized (voxel_size={}, use_quatro={}, min_inliers={}, robin_gain={}, solver_gain={}, ratio_test={})",
                 params.kiss_matcher_voxel_size, params.kiss_matcher_use_quatro, params.kiss_matcher_min_inliers,
                 params.kiss_matcher_robin_noise_bound_gain, params.kiss_matcher_solver_noise_bound_gain, params.kiss_matcher_use_ratio_test);

    Callbacks::on_global_relocalize.add([this]() {
      needs_global_relocalize_ = true;
      spdlog::info("[TDF-Loc][CPU] Global relocalization requested via KISS-Matcher");
    });

    Callbacks::on_kiss_matcher_param_update.add(
      [this](const KissMatcherParams& p) {
        enable_kiss_matcher_ = p.enable;
        kiss_matcher_min_inliers_ = p.min_inliers;
        kiss_matcher_num_accum_frames_ = p.num_accum_frames;
        // z-filter params (no matcher rebuild needed; applied per-call).
        kiss_matcher_scan_z_filter_enable_ = p.scan_z_filter_enable;
        kiss_matcher_scan_z_min_ = p.scan_z_min;
        kiss_matcher_scan_z_max_ = p.scan_z_max;
        kiss_matcher_map_z_filter_enable_ = p.map_z_filter_enable;
        kiss_matcher_map_z_min_ = p.map_z_min;
        kiss_matcher_map_z_max_ = p.map_z_max;
        kiss_matcher_map_crop_enable_ = p.map_crop_enable;
        kiss_matcher_map_crop_radius_ = p.map_crop_radius;

        double robin_noise_bound_gain = p.robin_noise_bound_gain;
        double solver_noise_bound_gain = p.solver_noise_bound_gain;
        // KISS-Matcher requires robin_gain >= solver_gain (otherwise the ctor throws). Clamp defensively.
        if (solver_noise_bound_gain > robin_noise_bound_gain) {
          spdlog::warn("[TDF-Loc][CPU] solver_noise_bound_gain ({}) > robin_noise_bound_gain ({}); clamping solver to robin",
                       solver_noise_bound_gain, robin_noise_bound_gain);
          solver_noise_bound_gain = robin_noise_bound_gain;
        }
        const bool needs_rebuild = std::abs(p.voxel_size - kiss_matcher_voxel_size_runtime_.load()) > 1e-6 ||
                                   p.use_quatro != kiss_matcher_use_quatro_runtime_.load() ||
                                   std::abs(robin_noise_bound_gain - kiss_matcher_robin_noise_bound_gain_.load()) > 1e-6 ||
                                   std::abs(solver_noise_bound_gain - kiss_matcher_solver_noise_bound_gain_.load()) > 1e-6 ||
                                   p.use_ratio_test != kiss_matcher_use_ratio_test_.load();
        kiss_matcher_voxel_size_runtime_ = p.voxel_size;
        kiss_matcher_use_quatro_runtime_ = p.use_quatro;
        kiss_matcher_robin_noise_bound_gain_ = robin_noise_bound_gain;
        kiss_matcher_solver_noise_bound_gain_ = solver_noise_bound_gain;
        kiss_matcher_use_ratio_test_ = p.use_ratio_test;
        if (needs_rebuild) {
          std::lock_guard<std::mutex> lock(kiss_matcher_mutex_);
          kiss_matcher::KISSMatcherConfig km_config(
            static_cast<float>(p.voxel_size),
            true,   // use_voxel_sampling
            p.use_quatro,
            1.0f,   // thr_linearity (KISS-Matcher default)
            5000,   // num_max_corr (KISS-Matcher default)
            3.0f,   // normal_r_gain (KISS-Matcher default)
            5.0f,   // fpfh_r_gain (KISS-Matcher default)
            static_cast<float>(robin_noise_bound_gain),
            static_cast<float>(solver_noise_bound_gain));
          km_config.use_ratio_test_ = p.use_ratio_test;
          kiss_matcher_ = std::make_unique<kiss_matcher::KISSMatcher>(km_config);
          spdlog::info("[TDF-Loc][CPU] KISS-Matcher rebuilt (voxel_size={}, use_quatro={}, min_inliers={}, enable={}, robin_gain={}, solver_gain={}, ratio_test={})",
                       p.voxel_size, p.use_quatro, p.min_inliers, p.enable, robin_noise_bound_gain, solver_noise_bound_gain, p.use_ratio_test);
        } else {
          spdlog::info("[TDF-Loc][CPU] KISS-Matcher params updated (min_inliers={}, enable={}, scan_z_filter={} [{:.2f},{:.2f}], map_z_filter={} [{:.2f},{:.2f}])",
                       p.min_inliers, p.enable,
                       p.scan_z_filter_enable, p.scan_z_min, p.scan_z_max,
                       p.map_z_filter_enable, p.map_z_min, p.map_z_max);
        }
      });
  }
#endif
}

LocalizationEstimationCPU::~LocalizationEstimationCPU() {}

std::shared_ptr<gtsam::NonlinearFactor> LocalizationEstimationCPU::make_scan_to_map_factor(
  const gtsam::Key key,
  const std::shared_ptr<const gtsam_points::GaussianVoxelMap>& map_voxelmap,
  const std::shared_ptr<const gtsam_points::PointCloud>& source) const {
  //
  if (enable_gnc_) {
    auto f = gtsam::make_shared<tdfloc::IntegratedGNCVGICPFactor>(
      gtsam::Pose3::Identity(), key, map_voxelmap, source);
    f->set_gnc_noise_bound(gnc_noise_bound_);
    f->set_gnc_mu_init(gnc_mu_init_);
    f->set_gnc_mu_decay(gnc_mu_decay_);
    f->set_num_threads(params->num_threads);
    return f;
  }

  auto f = gtsam::make_shared<gtsam_points::IntegratedVGICPFactor>(
    gtsam::Pose3::Identity(), key, map_voxelmap, source);
  f->set_num_threads(params->num_threads);
  return f;
}

void LocalizationEstimationCPU::add_scan_to_map_factors(gtsam::NonlinearFactorGraph& graph, int index) const {
  if (!enable_scan_to_map_ || !has_map()) {
    return;
  }

  if (use_vgicp_scan_to_map_) {
    // Apply scan_to_map_weight by creating weighted factors
    int num_s2m_factors = std::max(1, static_cast<int>(std::round(scan_to_map_weight_)));
    for (const auto& map_voxelmap : prior_map_voxelmaps_) {
      for (int w = 0; w < num_s2m_factors; w++) {
        graph.add(make_scan_to_map_factor(X(index), map_voxelmap, frames[index]->frame));
      }
    }
  }

  // Point-to-TDF only once localized (init_by_params, 2D pose, or KISS-Matcher). Unlike VGICP, whose
  // correspondences mostly vanish at a wrong pose, the TDF has a value and gradient for every point
  // within the truncation band, so before localization it would drag the odometry toward wrong map
  // surfaces and smear the accumulated scan that KISS-Matcher relocalizes with.
  if (use_tdf_scan_to_map_ && tdf_map_ && localized_) {
    const auto& source = frames[index]->frame;
    if (source && source->points != nullptr && source->size() > 0) {
      graph.add(gtsam::make_shared<IntegratedPointToTDFFactor>(X(index), source, tdf_map_, tdf_factor_params_));
    }
  }
}

void LocalizationEstimationCPU::set_initial_pose(const Eigen::Isometry3d& T_map_imu) {
  init_T_map_imu_ = T_map_imu;
  localized_ = true;
  spdlog::info("[TDF-Loc][CPU] Initial pose set: t=[{:.3f}, {:.3f}, {:.3f}]",
               T_map_imu.translation().x(),
               T_map_imu.translation().y(),
               T_map_imu.translation().z());
}

bool LocalizationEstimationCPU::load_prior_map(const std::string& map_path) {
  spdlog::info("[TDF-Loc][CPU] Loading prior map from: {}", map_path);

  pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cloud(new pcl::PointCloud<pcl::PointXYZ>);

  std::string ext = map_path.substr(map_path.find_last_of(".") + 1);
  if (ext == "pcd" || ext == "PCD") {
    if (pcl::io::loadPCDFile(map_path, *pcl_cloud) < 0) {
      spdlog::error("[TDF-Loc][CPU] Failed to load PCD file: {}", map_path);
      return false;
    }
  } else if (ext == "ply" || ext == "PLY") {
    if (pcl::io::loadPLYFile(map_path, *pcl_cloud) < 0) {
      spdlog::error("[TDF-Loc][CPU] Failed to load PLY file: {}", map_path);
      return false;
    }
  } else {
    spdlog::error("[TDF-Loc][CPU] Unsupported map format: {}", ext);
    return false;
  }

  if (pcl_cloud->empty()) {
    spdlog::error("[TDF-Loc][CPU] Loaded map is empty");
    return false;
  }

  spdlog::info("[TDF-Loc][CPU] Map loaded: {} points", pcl_cloud->size());

  // Convert to gtsam_points format
  std::vector<Eigen::Vector4d> points(pcl_cloud->size());
  for (size_t i = 0; i < pcl_cloud->size(); i++) {
    points[i] << pcl_cloud->points[i].x, pcl_cloud->points[i].y, pcl_cloud->points[i].z, 1.0;
  }
  prior_map_points_cpu_ = points;
  auto cpu_cloud = std::make_shared<gtsam_points::PointCloudCPU>(points);

  // Point-to-TDF scan-to-map: build the grid truncated distance field once from the prior cloud.
  if (enable_scan_to_map_ && use_tdf_scan_to_map_) {
    tdf_map_ = std::make_shared<TDFPriorMap>(points, tdf_map_params_);
  }

  // Estimate covariances using KNN
  spdlog::info("[TDF-Loc][CPU] Building KdTree for covariance estimation...");
  const int k_neighbors = 20;
  gtsam_points::KdTree2<gtsam_points::PointCloud> kdtree(cpu_cloud);

  spdlog::info("[TDF-Loc][CPU] Finding {} nearest neighbors for {} points...", k_neighbors, cpu_cloud->size());
  std::vector<int> neighbors(cpu_cloud->size() * k_neighbors);

#pragma omp parallel for schedule(guided, 64)
  for (int i = 0; i < static_cast<int>(cpu_cloud->size()); i++) {
    std::vector<size_t> k_indices(k_neighbors);
    std::vector<double> k_sq_dists(k_neighbors);
    kdtree.knn_search(cpu_cloud->points[i].data(), k_neighbors, k_indices.data(), k_sq_dists.data());
    for (int j = 0; j < k_neighbors; j++) {
      neighbors[i * k_neighbors + j] = static_cast<int>(k_indices[j]);
    }
  }

  spdlog::info("[TDF-Loc][CPU] Estimating point covariances...");
  tdfloc::CloudCovarianceEstimation cov_estimation;
  std::vector<Eigen::Vector4d> normals;
  std::vector<Eigen::Matrix4d> covs;
  cov_estimation.estimate(cpu_cloud->points_storage, neighbors, normals, covs);
  cpu_cloud->add_covs(covs);
  cpu_cloud->add_normals(normals);
  spdlog::info("[TDF-Loc][CPU] Covariances estimated: {} covs, {} normals", covs.size(), normals.size());

  // Store CPU cloud
  prior_map_points_ = cpu_cloud;

  // Create multi-resolution voxelmaps (CPU)
  spdlog::info("[TDF-Loc][CPU] Creating CPU voxelmaps (levels={}, base_res={})...",
               map_voxelmap_levels_, map_voxel_resolution_);
  prior_map_voxelmaps_.clear();
  for (int i = 0; i < map_voxelmap_levels_; i++) {
    double resolution = map_voxel_resolution_ * std::pow(map_voxelmap_scaling_factor_, i);
    auto voxelmap = std::make_shared<gtsam_points::GaussianVoxelMapCPU>(resolution);
    voxelmap->insert(*prior_map_points_);
    prior_map_voxelmaps_.push_back(voxelmap);
    spdlog::info("[TDF-Loc][CPU]   Level {}: resolution={:.3f}m", i, resolution);
  }

  // NOTE: the KISS-Matcher target (prior_map_points_3f_) is built from a separate
  // relocalization map in load_reloc_map(), not from this localization map.

  spdlog::info("[TDF-Loc][CPU] Prior map loaded and voxelized successfully");
  return true;
}

bool LocalizationEstimationCPU::load_reloc_map(const std::string& map_path) {
  spdlog::info("[TDF-Loc][CPU] Loading relocalization map from: {}", map_path);

  pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cloud(new pcl::PointCloud<pcl::PointXYZ>);
  std::string ext = map_path.substr(map_path.find_last_of(".") + 1);
  if (ext == "pcd" || ext == "PCD") {
    if (pcl::io::loadPCDFile(map_path, *pcl_cloud) < 0) {
      spdlog::error("[TDF-Loc][CPU] Failed to load reloc PCD file: {}", map_path);
      return false;
    }
  } else if (ext == "ply" || ext == "PLY") {
    if (pcl::io::loadPLYFile(map_path, *pcl_cloud) < 0) {
      spdlog::error("[TDF-Loc][CPU] Failed to load reloc PLY file: {}", map_path);
      return false;
    }
  } else {
    spdlog::error("[TDF-Loc][CPU] Unsupported reloc map format: {}", ext);
    return false;
  }

  if (pcl_cloud->empty()) {
    spdlog::error("[TDF-Loc][CPU] Loaded reloc map is empty");
    return false;
  }
  spdlog::info("[TDF-Loc][CPU] Reloc map loaded: {} points", pcl_cloud->size());

  // --- Nav Goal scan-to-map GICP target: multi-resolution voxelmaps (own params) ---
  std::vector<Eigen::Vector4d> points(pcl_cloud->size());
  for (size_t i = 0; i < pcl_cloud->size(); i++) {
    points[i] << pcl_cloud->points[i].x, pcl_cloud->points[i].y, pcl_cloud->points[i].z, 1.0;
  }
  auto cpu_cloud = std::make_shared<gtsam_points::PointCloudCPU>(points);

  const int k_neighbors = 20;
  gtsam_points::KdTree2<gtsam_points::PointCloud> kdtree(cpu_cloud);
  std::vector<int> neighbors(cpu_cloud->size() * k_neighbors);
#pragma omp parallel for schedule(guided, 64)
  for (int i = 0; i < static_cast<int>(cpu_cloud->size()); i++) {
    std::vector<size_t> k_indices(k_neighbors);
    std::vector<double> k_sq_dists(k_neighbors);
    kdtree.knn_search(cpu_cloud->points[i].data(), k_neighbors, k_indices.data(), k_sq_dists.data());
    for (int j = 0; j < k_neighbors; j++) {
      neighbors[i * k_neighbors + j] = static_cast<int>(k_indices[j]);
    }
  }
  tdfloc::CloudCovarianceEstimation cov_estimation;
  std::vector<Eigen::Vector4d> normals;
  std::vector<Eigen::Matrix4d> covs;
  cov_estimation.estimate(cpu_cloud->points_storage, neighbors, normals, covs);
  cpu_cloud->add_covs(covs);
  cpu_cloud->add_normals(normals);

  reloc_map_voxelmaps_.clear();
  for (int i = 0; i < reloc_map_voxelmap_levels_; i++) {
    double resolution = reloc_map_voxel_resolution_ * std::pow(reloc_map_voxelmap_scaling_factor_, i);
    auto voxelmap = std::make_shared<gtsam_points::GaussianVoxelMapCPU>(resolution);
    voxelmap->insert(*cpu_cloud);
    reloc_map_voxelmaps_.push_back(voxelmap);
    spdlog::info("[TDF-Loc][CPU] Reloc voxelmap level {}: resolution={:.3f}m", i, resolution);
  }

#ifdef TDFLOC_USE_KISS_MATCHER
  // --- KISS-Matcher target: points prebuilt (voxelized once) at the KISS voxel size ---
  std::vector<Eigen::Vector3f> raw(pcl_cloud->size());
  for (size_t i = 0; i < pcl_cloud->size(); i++) {
    raw[i] = Eigen::Vector3f(pcl_cloud->points[i].x, pcl_cloud->points[i].y, pcl_cloud->points[i].z);
  }
  const double vs = kiss_matcher_voxel_size_runtime_.load();
  prior_map_points_3f_ = kiss_matcher::VoxelgridSampling(raw, vs);
  map_filter_cache_valid_ = false;  // rebuild the z-filter / crop cache from the new map
  spdlog::info("[TDF-Loc][CPU] KISS-Matcher target prepared: {} -> {} points (voxel={:.2f}m)",
               raw.size(), prior_map_points_3f_.size(), vs);
#endif

  spdlog::info("[TDF-Loc][CPU] Relocalization map loaded successfully");
  return true;
}

// Build per-frame multi-resolution voxelmaps for binary scan-to-scan factors
void LocalizationEstimationCPU::create_frame(EstimationFrame::Ptr& new_frame) {
  OdometryEstimationCPU::create_frame(new_frame);  // covariances / preprocessing

  const auto params = static_cast<const LocalizationEstimationCPUParams*>(this->params.get());
  for (int i = 0; i < params->vgicp_voxelmap_levels; i++) {
    if (!new_frame->frame->size()) {
      break;
    }
    const double resolution = params->vgicp_resolution * std::pow(params->vgicp_voxelmap_scaling_factor, i);
    auto voxelmap = std::make_shared<gtsam_points::GaussianVoxelMapCPU>(resolution);
    voxelmap->insert(*new_frame->frame);
    new_frame->voxelmaps.push_back(voxelmap);
  }
}

void LocalizationEstimationCPU::update_frames(const int current, const gtsam::NonlinearFactorGraph& new_factors) {
  OdometryEstimationCPU::update_frames(current, new_factors);

  // Keyframes DISABLED for prior-map localization: the loaded prior map is the global
  // reference (no global optimization), so online keyframes are redundant with scan-to-map
  // and only add cost. keyframes_ stays empty -> keyframe loop in create_factors is a no-op.
  // Factor graph per frame: binary scan-to-scan (window) + unary scan-to-map (prior map) + IMU.
}

// Overlap-based keyframe management (CPU overlap())
void LocalizationEstimationCPU::update_keyframes_overlap(int current) {
  const auto params = static_cast<const LocalizationEstimationCPUParams*>(this->params.get());

  if (!frames[current] || !frames[current]->frame->size()) {
    return;
  }
  if (keyframes_.empty()) {
    keyframes_.push_back(frames[current]);
    return;
  }

  std::vector<gtsam_points::GaussianVoxelMap::ConstPtr> keyframe_voxelmaps(keyframes_.size());
  std::vector<Eigen::Isometry3d> delta_from_keyframes(keyframes_.size());
  for (size_t i = 0; i < keyframes_.size(); i++) {
    keyframe_voxelmaps[i] = keyframes_[i]->voxelmaps.back();
    delta_from_keyframes[i] = keyframes_[i]->T_world_imu.inverse() * frames[current]->T_world_imu;
  }

  const double overlap = gtsam_points::overlap(keyframe_voxelmaps, frames[current]->frame, delta_from_keyframes);
  if (overlap > keyframe_max_overlap_) {
    return;
  }

  const auto& new_keyframe = frames[current];
  keyframes_.push_back(new_keyframe);
  if (keyframes_.size() <= static_cast<size_t>(max_num_keyframes_)) {
    return;
  }

  std::vector<EstimationFrame::ConstPtr> marginalized_keyframes;
  for (size_t i = 0; i < keyframes_.size(); i++) {
    const Eigen::Isometry3d delta = keyframes_[i]->T_world_imu.inverse() * new_keyframe->T_world_imu;
    const double ov = gtsam_points::overlap(keyframes_[i]->voxelmaps.back(), new_keyframe->frame, delta);
    if (ov < keyframe_min_overlap_) {
      marginalized_keyframes.push_back(keyframes_[i]);
      keyframes_.erase(keyframes_.begin() + i);
      i--;
    }
  }
  if (keyframes_.size() <= static_cast<size_t>(max_num_keyframes_)) {
    Callbacks::on_marginalized_keyframes(marginalized_keyframes);
    return;
  }

  std::vector<double> scores(keyframes_.size() - 1, 0.0);
  for (size_t i = 0; i < keyframes_.size() - 1; i++) {
    const auto& keyframe = keyframes_[i];
    const double overlap_latest =
      gtsam_points::overlap(keyframe->voxelmaps.back(), new_keyframe->frame, keyframe->T_world_imu.inverse() * new_keyframe->T_world_imu);

    std::vector<gtsam_points::GaussianVoxelMap::ConstPtr> other_keyframes;
    std::vector<Eigen::Isometry3d> delta_from_others;
    for (size_t j = 0; j < keyframes_.size() - 1; j++) {
      if (i == j) {
        continue;
      }
      other_keyframes.push_back(keyframes_[j]->voxelmaps.back());
      delta_from_others.push_back(keyframes_[j]->T_world_imu.inverse() * keyframe->T_world_imu);
    }
    const double overlap_others = other_keyframes.empty() ? 0.0 : gtsam_points::overlap(other_keyframes, keyframe->frame, delta_from_others);
    scores[i] = overlap_latest * (1.0 - overlap_others);
  }

  double min_score = scores[0];
  int frame_to_eliminate = 0;
  for (size_t i = 1; i < scores.size(); i++) {
    if (scores[i] < min_score) {
      min_score = scores[i];
      frame_to_eliminate = static_cast<int>(i);
    }
  }
  marginalized_keyframes.push_back(keyframes_[frame_to_eliminate]);
  keyframes_.erase(keyframes_.begin() + frame_to_eliminate);
  Callbacks::on_marginalized_keyframes(marginalized_keyframes);
}

// Displacement-based keyframe management
void LocalizationEstimationCPU::update_keyframes_displacement(int current) {
  const auto params = static_cast<const LocalizationEstimationCPUParams*>(this->params.get());

  if (keyframes_.empty()) {
    keyframes_.push_back(frames[current]);
    return;
  }

  const Eigen::Isometry3d delta_from_last = keyframes_.back()->T_world_imu.inverse() * frames[current]->T_world_imu;
  const double delta_trans = delta_from_last.translation().norm();
  const double delta_rot = Eigen::AngleAxisd(delta_from_last.linear()).angle();
  if (delta_trans < keyframe_delta_trans_ && delta_rot < keyframe_delta_rot_) {
    return;
  }

  const auto& new_keyframe = frames[current];
  keyframes_.push_back(new_keyframe);
  if (keyframes_.size() <= static_cast<size_t>(max_num_keyframes_)) {
    return;
  }

  for (size_t i = 0; i < keyframes_.size() - 1; i++) {
    const Eigen::Isometry3d delta = keyframes_[i]->T_world_imu.inverse() * new_keyframe->T_world_imu;
    const double ov = gtsam_points::overlap(keyframes_[i]->voxelmaps.back(), new_keyframe->frame, delta);
    if (ov < 0.01) {
      std::vector<EstimationFrame::ConstPtr> marginalized;
      marginalized.push_back(keyframes_[i]);
      keyframes_.erase(keyframes_.begin() + i);
      Callbacks::on_marginalized_keyframes(marginalized);
      return;
    }
  }

  const int leave_window = 2;
  const double eps = 1e-3;
  std::vector<double> scores(keyframes_.size() - 1, 0.0);
  for (size_t i = leave_window; i < keyframes_.size() - 1; i++) {
    double sum_inv_dist = 0.0;
    for (size_t j = 0; j < keyframes_.size() - 1; j++) {
      if (i == j) {
        continue;
      }
      const double dist = (keyframes_[i]->T_world_imu.translation() - keyframes_[j]->T_world_imu.translation()).norm();
      sum_inv_dist += 1.0 / (dist + eps);
    }
    const double d0 = (keyframes_[i]->T_world_imu.translation() - new_keyframe->T_world_imu.translation()).norm();
    scores[i] = std::sqrt(d0) * sum_inv_dist;
  }

  const auto max_score_loc = std::max_element(scores.begin(), scores.end());
  const int max_score_index = static_cast<int>(std::distance(scores.begin(), max_score_loc));
  std::vector<EstimationFrame::ConstPtr> marginalized;
  marginalized.push_back(keyframes_[max_score_index]);
  keyframes_.erase(keyframes_.begin() + max_score_index);
  Callbacks::on_marginalized_keyframes(marginalized);
}

gtsam::NonlinearFactorGraph LocalizationEstimationCPU::create_factors(
  const int current,
  const std::shared_ptr<gtsam::ImuFactor>& imu_factor,
  gtsam::Values& new_values) {

  const auto params = static_cast<const LocalizationEstimationCPUParams*>(this->params.get());

  // ============================================================
  // KISS-Matcher global relocalization
  // ============================================================
#ifdef TDFLOC_USE_KISS_MATCHER
  // Ensure we have enough frames in the sliding window before attempting global relocalization
  const int min_frames_for_relocalization = 5;
  if (enable_kiss_matcher_ && needs_global_relocalize_.load() && current >= min_frames_for_relocalization && has_map()) {
    needs_global_relocalize_ = false;

    // Accumulate recent N frames in current IMU frame for richer geometry
    // Calculate the valid range within the sliding window
    const int window_first_index = static_cast<int>(frames.size() - frames.inner_size());  // First valid global index
    const int window_last_index = static_cast<int>(frames.size() - 1);  // Last valid global index

    // Limit number of frames to accumulate (configurable, capped by sliding-window size)
    const int num_accum_frames = std::min({kiss_matcher_num_accum_frames_.load(), static_cast<int>(frames.inner_size())});

    // Ensure start_frame is within the sliding window bounds
    const int start_frame = std::max(window_first_index, current - num_accum_frames + 1);
    const Eigen::Isometry3d T_world_imu_current = frames[current]->T_world_imu;
    const Eigen::Isometry3d T_current_world = T_world_imu_current.inverse();

    size_t total_pts = 0;
    for (int i = start_frame; i <= current; i++) {
      if (i < 0 || i >= static_cast<int>(frames.size()) || !frames[i] || !frames[i]->frame) continue;
      total_pts += frames[i]->frame->size();
    }

    spdlog::info("[TDF-Loc][CPU] Running KISS-Matcher: {} frames, {} points...",
                 num_accum_frames, total_pts);

    std::vector<Eigen::Vector3f> scan_local;
    scan_local.reserve(total_pts);

    // Source-scan z crop (current IMU frame). Drops points outside [z_min, z_max].
    const bool scan_z_filter = kiss_matcher_scan_z_filter_enable_.load();
    const double scan_z_min = kiss_matcher_scan_z_min_.load();
    const double scan_z_max = kiss_matcher_scan_z_max_.load();

    for (int i = start_frame; i <= current; i++) {
      if (i < 0 || i >= static_cast<int>(frames.size()) || !frames[i] || !frames[i]->frame) continue;

      const Eigen::Isometry3d T_current_i = T_current_world * frames[i]->T_world_imu;
      const auto& frame = frames[i]->frame;
      const size_t n = frame->size();
      for (size_t j = 0; j < n; j++) {
        const Eigen::Vector4d p_local = T_current_i.matrix() * frame->points[j];
        if (scan_z_filter && (p_local.z() < scan_z_min || p_local.z() > scan_z_max)) continue;
        scan_local.emplace_back(p_local.head<3>().cast<float>());
      }
    }

    std::lock_guard<std::mutex> kiss_lock(kiss_matcher_mutex_);

    // Prior-map target preparation: optional z crop (map frame) and optional XY crop
    // around the last manual 2D pose. The filtered copy is cached and only rebuilt when
    // the crop changes, so repeated reloc attempts don't re-filter the full
    // (potentially multi-million point) map every time.
    const std::vector<Eigen::Vector3f>* target = &prior_map_points_3f_;
    const bool z_on = kiss_matcher_map_z_filter_enable_.load();
    const bool crop_on = kiss_matcher_map_crop_enable_.load() && kiss_matcher_prior_valid_.load();
    if (z_on || crop_on) {
      const double zmin = kiss_matcher_map_z_min_.load();
      const double zmax = kiss_matcher_map_z_max_.load();
      const double cx = kiss_matcher_prior_cx_.load();
      const double cy = kiss_matcher_prior_cy_.load();
      const double radius = kiss_matcher_map_crop_radius_.load();
      const bool stale = !map_filter_cache_valid_ ||
                         map_filter_cache_z_on_ != z_on || map_filter_cache_crop_on_ != crop_on ||
                         map_filter_cache_zmin_ != zmin || map_filter_cache_zmax_ != zmax ||
                         map_filter_cache_cx_ != cx || map_filter_cache_cy_ != cy || map_filter_cache_radius_ != radius;
      if (stale) {
        const double r2 = radius * radius;
        prior_map_points_filtered_.clear();
        prior_map_points_filtered_.reserve(prior_map_points_3f_.size());
        for (const auto& pt : prior_map_points_3f_) {
          if (z_on && (pt.z() < zmin || pt.z() > zmax)) continue;
          if (crop_on) {
            const double dx = pt.x() - cx, dy = pt.y() - cy;
            if (dx * dx + dy * dy > r2) continue;
          }
          prior_map_points_filtered_.push_back(pt);
        }
        map_filter_cache_valid_ = true;
        map_filter_cache_z_on_ = z_on;
        map_filter_cache_crop_on_ = crop_on;
        map_filter_cache_zmin_ = zmin;
        map_filter_cache_zmax_ = zmax;
        map_filter_cache_cx_ = cx;
        map_filter_cache_cy_ = cy;
        map_filter_cache_radius_ = radius;
        spdlog::info("[TDF-Loc][CPU] Map target prepared: z_filter={} [{:.2f},{:.2f}], crop={} (c=[{:.1f},{:.1f}] r={:.1f}) -> {} / {} points",
                     z_on, zmin, zmax, crop_on, cx, cy, radius, prior_map_points_filtered_.size(), prior_map_points_3f_.size());
      }
      target = &prior_map_points_filtered_;
    }

    // Guard against degenerate inputs: an over-aggressive z-filter can shrink the
    // source scan or target map below what FPFH/ROBIN can handle, which crashes
    // KISS-Matcher internally (SIGSEGV). Skip with a warning instead.
    constexpr size_t kMinPointsForMatching = 100;
    if (scan_local.size() < kMinPointsForMatching || target->size() < kMinPointsForMatching) {
      spdlog::warn("[TDF-Loc][CPU] KISS-Matcher skipped: too few points after z-filter (src={}, tgt={}, min={}); relax the z crop",
                   scan_local.size(), target->size(), kMinPointsForMatching);
    } else {
      auto result = kiss_matcher_->estimate(scan_local, *target);
      const size_t num_inliers = kiss_matcher_->getNumFinalInliers();

      // Per-stage diagnostics: tells us WHERE the pipeline collapses in feature-poor
      // scenes (e.g. wide halls). If initial/pruned are already ~0, the bottleneck is
      // FPFH descriptiveness (raise voxel_size); if they are large but final is ~0,
      // the bottleneck is the solver noise bound.
      spdlog::info("[TDF-Loc][CPU] KISS-Matcher stages: initial_corr={}, pruned_corr={}, rot_inliers={}, trans_inliers={} (src_pts={}, tgt_pts={})",
                   kiss_matcher_->getInitialCorrespondences().size(),
                   kiss_matcher_->getFinalCorrespondences().size(),
                   kiss_matcher_->getNumRotationInliers(),
                   num_inliers,
                   scan_local.size(), target->size());

      if (result.valid && static_cast<int>(num_inliers) >= kiss_matcher_min_inliers_) {
        Eigen::Isometry3d T_map_imu = Eigen::Isometry3d::Identity();
        T_map_imu.linear() = result.rotation;
        T_map_imu.translation() = result.translation;

        const Eigen::Vector3d rpy = T_map_imu.linear().eulerAngles(0, 1, 2);
        spdlog::info("[TDF-Loc][CPU] KISS-Matcher succeeded: inliers={}, t=[{:.3f}, {:.3f}, {:.3f}], rpy=[{:.1f}, {:.1f}, {:.1f}] deg",
                     num_inliers, T_map_imu.translation().x(),
                     T_map_imu.translation().y(), T_map_imu.translation().z(),
                     rpy.x() * 180.0 / M_PI, rpy.y() * 180.0 / M_PI, rpy.z() * 180.0 / M_PI);

        std::lock_guard<std::mutex> lock(relocalize_mutex_);
        pending_relocalize_pose_ = T_map_imu;
        relocalize_is_3d_ = true;
        needs_relocalize_ = true;

        Callbacks::on_global_relocalize_success();
      } else {
        spdlog::warn("[TDF-Loc][CPU] KISS-Matcher failed: valid={}, inliers={} (min={})",
                     result.valid, num_inliers, kiss_matcher_min_inliers_);
      }
    }
  }
#endif

  // RViz "2D Nav Goal": refine the clicked pose with a scan-to-map VGICP registration
  // against the relocalization map, then feed the result into the relocalization path
  // below (which reinitializes the smoother / graph).
  if (needs_nav_goal_register_.load() && reloc_map_voxelmaps_.empty()) {
    // Map isn't there -> nothing to register against; clear the flag so we don't spin.
    needs_nav_goal_register_ = false;
    spdlog::warn("[TDF-Loc][CPU] Nav Goal registration skipped: reloc map not loaded "
                 "(reloc_map_voxelmaps_ empty). Check reloc_map_path / map_path.");
  } else if (needs_nav_goal_register_.load() && current > 0 && frames[current] && frames[current]->frame) {
    needs_nav_goal_register_ = false;

    Eigen::Isometry3d T_init;
    {
      std::lock_guard<std::mutex> lock(relocalize_mutex_);
      T_init = nav_goal_pose_;
    }
    // Seed gravity-aligned roll/pitch (Nav Goal only gives yaw), like the 2D snap.
    const double seed_yaw = std::atan2(T_init.linear()(1, 0), T_init.linear()(0, 0));
    Eigen::Isometry3d T_seed = Eigen::Isometry3d::Identity();
    T_seed.translation() = T_init.translation();
    T_seed.linear() = Eigen::AngleAxisd(seed_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() * gravity_aligned_rotation_;

    // Hard registration: outer ICP-style passes, each a full VGICP optimization over all
    // reloc voxelmap levels. Re-creating the optimizer each pass resets LM damping so it
    // doesn't stall on hard geometry (e.g. ceiling pipes), and keeps re-associating
    // correspondences until the pose stops moving.
    const gtsam::Key reg_key = X(0);
    const gtsam::Pose3 seed_pose(T_seed.matrix());
    gtsam::Pose3 cur = seed_pose;
    const double e0 = [&]() {  // initial cost at the seed (for logging)
      gtsam::NonlinearFactorGraph g0;
      for (const auto& vmap : reloc_map_voxelmaps_)
        g0.add(gtsam::make_shared<gtsam_points::IntegratedVGICPFactor>(
          gtsam::Pose3::Identity(), reg_key, vmap, frames[current]->frame));
      gtsam::Values v0; v0.insert(reg_key, cur);
      return g0.error(v0);
    }();

    const int max_outer = 8;
    double e1 = e0;
    int total_iters = 0;
    int outer_used = 0;
    for (int outer = 0; outer < max_outer; outer++) {
      gtsam::NonlinearFactorGraph g;
      gtsam::Values v;
      v.insert(reg_key, cur);
      // Faint tether to the user's click so it can't run away, but weak enough that VGICP wins.
      g.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(
        reg_key, seed_pose, gtsam::noiseModel::Isotropic::Precision(6, 1e-4));
      for (const auto& vmap : reloc_map_voxelmaps_) {
        g.add(gtsam::make_shared<gtsam_points::IntegratedVGICPFactor>(
          gtsam::Pose3::Identity(), reg_key, vmap, frames[current]->frame));
      }
      gtsam::LevenbergMarquardtParams lm;
      lm.setMaxIterations(100);
      lm.setRelativeErrorTol(1e-10);
      lm.setAbsoluteErrorTol(1e-10);
      lm.setlambdaUpperBound(1e10);
      gtsam::LevenbergMarquardtOptimizer opt(g, v, lm);
      const gtsam::Values r = opt.optimize();
      const gtsam::Pose3 next = r.at<gtsam::Pose3>(reg_key);
      e1 = g.error(r);
      total_iters += static_cast<int>(opt.iterations());
      outer_used = outer + 1;

      const double step_t = (next.translation() - cur.translation()).norm();
      const double step_r = Eigen::AngleAxisd(cur.rotation().matrix().transpose() * next.rotation().matrix()).angle();
      cur = next;
      if (step_t < 1e-3 && step_r < 1e-3) break;  // converged: pose no longer moving
    }
    const Eigen::Isometry3d T_refined(cur.matrix());

    const double moved = (T_refined.translation() - T_seed.translation()).norm();
    const Eigen::Matrix3d dR = T_seed.linear().transpose() * T_refined.linear();
    const double rot_deg = Eigen::AngleAxisd(dR).angle() * 180.0 / M_PI;
    spdlog::info(
      "[TDF-Loc][CPU] Nav Goal GICP @frame {}: outer={}, iters={}, err {:.1f}->{:.1f}, moved {:.2f} m / {:.1f} deg, "
      "src={} pts, vmaps={}, t=[{:.2f}, {:.2f}, {:.2f}] -> [{:.2f}, {:.2f}, {:.2f}]",
      current, outer_used, total_iters, e0, e1, moved, rot_deg, frames[current]->frame->size(), reloc_map_voxelmaps_.size(),
      T_seed.translation().x(), T_seed.translation().y(), T_seed.translation().z(),
      T_refined.translation().x(), T_refined.translation().y(), T_refined.translation().z());

    std::lock_guard<std::mutex> lock(relocalize_mutex_);
    pending_relocalize_pose_ = T_refined;
    relocalize_is_3d_ = true;
    needs_relocalize_ = true;
  }

  bool is_relocalization = false;
  if (needs_relocalize_.load()) {
    Eigen::Isometry3d reloc_pose;
    bool is_3d;
    {
      std::lock_guard<std::mutex> lock(relocalize_mutex_);
      reloc_pose = pending_relocalize_pose_;
      is_3d = relocalize_is_3d_;
      needs_relocalize_ = false;
    }

    Eigen::Isometry3d new_pose = Eigen::Isometry3d::Identity();

    if (is_3d) {
      new_pose = reloc_pose;
      spdlog::info("[TDF-Loc][CPU] Relocalization (3D) at frame {}: t=[{:.3f}, {:.3f}, {:.3f}]",
                   current, new_pose.translation().x(), new_pose.translation().y(), new_pose.translation().z());
    } else {
      // 2D relocalize: use initial gravity-aligned roll/pitch + new yaw
      // gravity_aligned_rotation_ is set once at frame 0 from initial state estimation
      double yaw = std::atan2(reloc_pose.linear()(1, 0), reloc_pose.linear()(0, 0));
      new_pose.translation().x() = reloc_pose.translation().x();
      new_pose.translation().y() = reloc_pose.translation().y();
      new_pose.translation().z() = reloc_pose.translation().z();
      new_pose.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() * gravity_aligned_rotation_;
      spdlog::info("[TDF-Loc][CPU] Relocalization (2D) at frame {}: t=[{:.3f}, {:.3f}, {:.3f}], yaw={:.3f}",
                   current, new_pose.translation().x(), new_pose.translation().y(), new_pose.translation().z(), yaw);
    }

    init_T_map_imu_ = new_pose;
    localized_ = true;

    if (current > 0) {
      if (params->registration_type == "GICP") {
        target_ivox.reset(new gtsam_points::iVox(params->ivox_resolution));
        target_ivox->voxel_insertion_setting().set_min_dist_in_cell(params->ivox_min_dist);
        target_ivox->set_lru_horizon(params->lru_thresh);
        target_ivox->set_neighbor_voxel_mode(1);
      } else if (params->registration_type == "VGICP") {
        for (int i = 0; i < static_cast<int>(target_voxelmaps.size()); i++) {
          double resolution = params->vgicp_resolution * std::pow(params->vgicp_voxelmap_scaling_factor, i);
          target_voxelmaps[i] = std::make_shared<gtsam_points::GaussianVoxelMapCPU>(resolution);
          target_voxelmaps[i]->set_lru_horizon(params->lru_thresh);
        }
      }

      gtsam::ISAM2Params isam2_params;
      if (this->params->use_isam2_dogleg) {
        gtsam::ISAM2DoglegParams dogleg_params;
        dogleg_params.setWildfireThreshold(1e-6);
        isam2_params.setOptimizationParams(dogleg_params);
      } else {
        gtsam::ISAM2GaussNewtonParams gn_params;
        gn_params.setWildfireThreshold(1e-6);
        isam2_params.setOptimizationParams(gn_params);
      }
      isam2_params.findUnusedFactorSlots = true;
      isam2_params.relinearizeSkip = this->params->isam2_relinearize_skip;
      isam2_params.setRelinearizeThreshold(this->params->isam2_relinearize_thresh);
      smoother.reset(new FixedLagSmootherExt(this->params->smoother_lag, isam2_params));

      gtsam::NonlinearFactorGraph init_factors;
      gtsam::Values init_values;
      std::map<std::uint64_t, double> init_stamps;

      double stamp = frames[current]->stamp;
      gtsam::Pose3 reloc_pose_gtsam(new_pose.matrix());

      gtsam::SharedNoiseModel pose_prior_noise;
      if (is_3d) {
        pose_prior_noise = gtsam::noiseModel::Diagonal::Precisions(
          (Eigen::VectorXd(6) << 1e2, 1e2, 1e2, 1e3, 1e3, 1e3).finished());
      } else {
        pose_prior_noise = gtsam::noiseModel::Isotropic::Precision(6, 1e6);
      }
      init_factors.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(
        X(current), reloc_pose_gtsam, pose_prior_noise);
      // Reset velocity to zero and bias to zero on relocalization
      // (diverged v/bias would cause immediate re-divergence)
      const gtsam::Vector3 reset_vel = gtsam::Vector3::Zero();
      const gtsam::imuBias::ConstantBias reset_bias;
      init_factors.emplace_shared<gtsam::PriorFactor<gtsam::Vector3>>(
        V(current), reset_vel,
        gtsam::noiseModel::Isotropic::Precision(3, 1e2));
      init_factors.emplace_shared<gtsam::PriorFactor<gtsam::imuBias::ConstantBias>>(
        B(current), reset_bias,
        gtsam::noiseModel::Isotropic::Precision(6, 1e2));

      init_values.insert(X(current), reloc_pose_gtsam);
      init_values.insert(V(current), reset_vel);
      init_values.insert(B(current), reset_bias);

      init_stamps[X(current)] = stamp;
      init_stamps[V(current)] = stamp;
      init_stamps[B(current)] = stamp;

      add_scan_to_map_factors(init_factors, current);

      smoother->update(init_factors, init_values, init_stamps);
      const int num_extra_iterations = is_3d ? 5 : 1;
      for (int iter = 0; iter < num_extra_iterations; iter++) {
        smoother->update();
      }

      Eigen::Isometry3d optimized_pose = Eigen::Isometry3d(
        smoother->calculateEstimate<gtsam::Pose3>(X(current)).matrix());

      frames[current]->T_world_imu = optimized_pose;
      last_T_target_imu = optimized_pose;
      update_target(current, optimized_pose);
      marginalized_cursor = current;
      needs_smoother_reset_ = true;

      // Reset keyframes and reseed at the relocalized pose
      keyframes_.clear();
      keyframes_.push_back(frames[current]);

      return gtsam::NonlinearFactorGraph();
    }
  }

  if (current == 0) {
    // Store gravity-aligned rotation from initial state estimation
    // Used for 2D relocalize to preserve correct roll/pitch
    gravity_aligned_rotation_ = frames[0]->T_world_imu.linear();

    if (localized_ && has_map()) {
      frames[0]->T_world_imu = init_T_map_imu_;
      if (new_values.exists(X(0))) {
        new_values.update(X(0), gtsam::Pose3(init_T_map_imu_.matrix()));
      } else {
        new_values.insert(X(0), gtsam::Pose3(init_T_map_imu_.matrix()));
      }
    }

    last_T_target_imu = frames[0]->T_world_imu;
    update_target(0, last_T_target_imu);

    if (!prior_map_published_ && !prior_map_points_cpu_.empty()) {
      Callbacks::on_prior_map_loaded(prior_map_points_cpu_);
      prior_map_published_ = true;
    }

    return gtsam::NonlinearFactorGraph();
  }

  gtsam::NonlinearFactorGraph factors;

  // ============================================================
  // Scan-to-scan: live VGICP matching-cost factors directly in the smoother
  //
  // No local-LM, no frozen BetweenFactor/PriorFactor.
  // ============================================================
  const auto create_binary = [&](gtsam::Key tk, gtsam::Key sk, const EstimationFrame::ConstPtr& target, const EstimationFrame::ConstPtr& source) {
    for (const auto& voxelmap : target->voxelmaps) {
      auto f = gtsam::make_shared<gtsam_points::IntegratedVGICPFactor>(tk, sk, voxelmap, source->frame);
      f->set_num_threads(params->num_threads);
      factors.add(f);
    }
  };
  const auto create_unary = [&](const gtsam::Pose3& fixed_target_pose, gtsam::Key sk, const EstimationFrame::ConstPtr& target, const EstimationFrame::ConstPtr& source) {
    for (const auto& voxelmap : target->voxelmaps) {
      auto f = gtsam::make_shared<gtsam_points::IntegratedVGICPFactor>(fixed_target_pose, sk, voxelmap, source->frame);
      f->set_num_threads(params->num_threads);
      factors.add(f);
    }
  };

  // Binary factors between consecutive frames in the full-connection window
  for (int target = current - full_connection_window_size_; target < current; target++) {
    if (target < 0) {
      continue;
    }
    create_binary(X(target), X(current), frames[target], frames[current]);
  }

  // Factors to keyframes (unary with fixed pose if marginalized out of the window, else binary)
  for (const auto& keyframe : keyframes_) {
    if (keyframe->id >= current - full_connection_window_size_) {
      continue;  // already connected above
    }
    const double span = frames[current]->stamp - keyframe->stamp;
    if (span > params->smoother_lag - 0.1 || !frames[keyframe->id]) {
      const gtsam::Pose3 key_T_world_imu(keyframe->T_world_imu.matrix());
      create_unary(key_T_world_imu, X(current), keyframe, frames[current]);
    } else {
      create_binary(X(keyframe->id), X(current), frames[keyframe->id], frames[current]);
    }
  }

  // ============================================================
  // Scan-to-map: live unary factors to the prior map (target fixed at identity):
  // VGICP and/or point-to-TDF, selected by scan_to_map.
  // ============================================================
  add_scan_to_map_factors(factors, current);

#if 0  // [corr-diag] disabled (adds 2 correspondence searches/frame). Re-enable to compare
       // scan-to-map vs scan-to-scan inlier counts.
  // DIAG: is this real prior-map localization, or effectively odometry? Compare how many scan
  // points correspond to the PRIOR MAP (s2m) vs to the PREVIOUS SCAN (s2s) at the current
  // estimate. If s2m inliers are comparable to s2s -> the map is constraining (localization);
  // if s2m << s2s (or ~0) -> the map barely helps and it's drifting odometry.
  if (enable_scan_to_map_ && has_map() && current >= 1 && frames[current - 1] &&
      !prior_map_voxelmaps_.empty() && !frames[current - 1]->voxelmaps.empty()) {
    gtsam::Values vdiag;
    vdiag.insert(X(current - 1), gtsam::Pose3(frames[current - 1]->T_world_imu.matrix()));
    vdiag.insert(X(current), gtsam::Pose3(frames[current]->T_world_imu.matrix()));
    auto fm = gtsam::make_shared<gtsam_points::IntegratedVGICPFactor>(
      gtsam::Pose3::Identity(), X(current), prior_map_voxelmaps_.front(), frames[current]->frame);
    fm->set_num_threads(params->num_threads);
    fm->error(vdiag);
    auto fs = gtsam::make_shared<gtsam_points::IntegratedVGICPFactor>(
      X(current - 1), X(current), frames[current - 1]->voxelmaps.front(), frames[current]->frame);
    fs->set_num_threads(params->num_threads);
    fs->error(vdiag);
    spdlog::info(
      "[corr-diag] f={} scan_pts={} | s2m inliers={} frac={:.2f} | s2s inliers={} frac={:.2f}",
      current, static_cast<int>(frames[current]->frame->size()),
      fm->num_inliers(), fm->inlier_fraction(), fs->num_inliers(), fs->inlier_fraction());
  }
#endif

  return factors;
}

void LocalizationEstimationCPU::update_smoother(
  const gtsam::NonlinearFactorGraph& new_factors,
  const gtsam::Values& new_values,
  const std::map<std::uint64_t, double>& new_stamp,
  int update_count) {
  if (needs_smoother_reset_) {
    needs_smoother_reset_ = false;
    return;
  }
  OdometryEstimationIMU::update_smoother(new_factors, new_values, new_stamp, update_count);
}
}  // namespace tdfloc
