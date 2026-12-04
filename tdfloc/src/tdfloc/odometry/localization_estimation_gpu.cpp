#include <tdfloc/odometry/localization_estimation_gpu.hpp>

#include <cmath>
#include <sstream>
#include <algorithm>
#include <spdlog/spdlog.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <gtsam/inference/Symbol.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/ISAM2Params.h>
#include <gtsam/navigation/ImuBias.h>

#include <gtsam_points/types/point_cloud_cpu.hpp>
#include <gtsam_points/types/point_cloud_gpu.hpp>
#include <gtsam_points/factors/integrated_vgicp_factor_gpu.hpp>
#include <gtsam_points/cuda/cuda_stream.hpp>
#include <gtsam_points/cuda/stream_temp_buffer_roundrobin.hpp>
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
// LocalizationEstimationGPUParams
// ============================================================

LocalizationEstimationGPUParams::LocalizationEstimationGPUParams() : OdometryEstimationGPUParams() {
  Config config(GlobalConfig::get_config_path("config_localization"));

  auto map_path_override = GlobalConfig::instance()->param<std::string>("localization_override", "map_path");
  map_path = map_path_override ? *map_path_override : config.param<std::string>("localization", "map_path", "");
  reloc_map_path = config.param<std::string>("localization", "reloc_map_path", "");
  map_voxel_resolution = config.param<double>("localization", "map_voxel_resolution", 0.5);
  map_voxelmap_levels = config.param<int>("localization", "map_voxelmap_levels", 2);
  map_voxelmap_scaling_factor = config.param<double>("localization", "map_voxelmap_scaling_factor", 2.0);
  reloc_map_voxel_resolution = config.param<double>("localization", "reloc_map_voxel_resolution", map_voxel_resolution);
  reloc_map_voxelmap_levels = config.param<int>("localization", "reloc_map_voxelmap_levels", map_voxelmap_levels);
  reloc_map_voxelmap_scaling_factor = config.param<double>("localization", "reloc_map_voxelmap_scaling_factor", map_voxelmap_scaling_factor);

  init_by_params = config.param<bool>("localization", "init_by_params", false);
  init_T_world_imu_loc = Eigen::Isometry3d::Identity();
  if (init_by_params) {
    std::string init_pose_str = config.param<std::string>("localization", "init_T_world_imu", "");
    if (!init_pose_str.empty()) {
      std::stringstream ss(init_pose_str);
      std::string token;
      std::vector<double> values;
      while (std::getline(ss, token, ',')) values.push_back(std::stod(token));
      if (values.size() == 7) {
        init_T_world_imu_loc.translation() = Eigen::Vector3d(values[0], values[1], values[2]);
        init_T_world_imu_loc.linear() = Eigen::Quaterniond(values[6], values[3], values[4], values[5]).toRotationMatrix();
      }
    }
  }

  enable_scan_to_map = config.param<bool>("localization", "enable_scan_to_map", true);
  scan_to_map = config.param<std::string>("localization", "scan_to_map", "tdf");
  scan_to_map_weight = config.param<double>("localization", "scan_to_map_weight", 1.0);

  // Point-to-TDF scan-to-map (same keys / defaults as LocalizationEstimationCPU)
  tdf_resolution = config.param<double>("localization", "tdf_resolution", 0.2);
  tdf_truncation = config.param<double>("localization", "tdf_truncation", 1.0);
  tdf_sigma = config.param<double>("localization", "tdf_sigma", 0.1);
  tdf_robust_kernel = config.param<std::string>("localization", "tdf_robust_kernel", "cauchy");
  tdf_huber_delta = config.param<double>("localization", "tdf_huber_delta", 1.345);
  tdf_dcs_phi0 = config.param<double>("localization", "tdf_dcs_phi0", 1.0);
  tdf_num_threads = config.param<int>("localization", "tdf_num_threads", 4);

  // GNC robust scan-to-map weighting (adaptive c^2 by default, like the CPU path).
  enable_gnc = config.param<bool>("localization", "enable_gnc", false);
  gnc_noise_bound = config.param<double>("localization", "gnc_noise_bound", 1.0);
  gnc_mu_init = config.param<double>("localization", "gnc_mu_init", 100.0);
  gnc_mu_decay = config.param<double>("localization", "gnc_mu_decay", 0.7);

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

LocalizationEstimationGPUParams::~LocalizationEstimationGPUParams() {}

// ============================================================
// LocalizationEstimationGPU
// ============================================================

LocalizationEstimationGPU::LocalizationEstimationGPU(const LocalizationEstimationGPUParams& params)
: OdometryEstimationGPU(params),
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
  localized_(false),
  init_T_map_imu_(Eigen::Isometry3d::Identity()),
  gravity_aligned_rotation_(Eigen::Matrix3d::Identity()),
  needs_relocalize_(false),
  pending_relocalize_pose_(Eigen::Isometry3d::Identity()),
  relocalize_is_3d_(false),
  needs_smoother_reset_(false),
  prior_map_published_(false) {

  spdlog::info("[TDF-Loc] Initializing LocalizationEstimationGPU");
  spdlog::info("[TDF-Loc] Map voxel resolution: {}", map_voxel_resolution_);
  spdlog::info("[TDF-Loc] Map voxelmap levels: {}", map_voxelmap_levels_);
  spdlog::info("[TDF-Loc] Enable scan-to-map: {}", enable_scan_to_map_);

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
  spdlog::info("[TDF-Loc] Scan-to-map factor: {}", params.scan_to_map);
  if (enable_scan_to_map_ && use_tdf_scan_to_map_) {
    spdlog::info(
      "[TDF-Loc][TDF] point-to-TDF scan-to-map (GPU query): res={:.3f}m mu_t={:.2f}m sigma={:.3f}m kernel={}",
      params.tdf_resolution,
      params.tdf_truncation,
      params.tdf_sigma,
      params.tdf_robust_kernel);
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

  if (!params.map_path.empty()) {
    load_prior_map(params.map_path);
  }

  // Relocalization map (KISS-Matcher target). Falls back to the localization map.
  {
    const std::string reloc_path = params.reloc_map_path.empty() ? params.map_path : params.reloc_map_path;
    if (!reloc_path.empty()) {
      load_reloc_map(reloc_path);
    }
  }

  if (params.init_by_params) {
    set_initial_pose(params.init_T_world_imu_loc);
  }

  // RViz "2D Pose Estimate": x, y, yaw only (roll/pitch from initial gravity alignment).
  Callbacks::on_set_initial_pose.add([this](const Eigen::Isometry3d& T_map_imu) {
    std::lock_guard<std::mutex> lock(relocalize_mutex_);
    pending_relocalize_pose_ = T_map_imu;
    relocalize_is_3d_ = false;
    needs_relocalize_ = true;
    spdlog::info("[TDF-Loc] Relocalization requested (2D): t=[{:.3f}, {:.3f}, {:.3f}]",
                 T_map_imu.translation().x(), T_map_imu.translation().y(), T_map_imu.translation().z());
  });

  // RViz "2D Nav Goal": move to the clicked location and refine via GPU scan-to-map VGICP.
  Callbacks::on_global_relocalize_seed.add([this](const Eigen::Isometry3d& T_map_imu) {
    {
      std::lock_guard<std::mutex> lock(relocalize_mutex_);
      nav_goal_pose_ = T_map_imu;
    }
    needs_nav_goal_register_ = true;
    spdlog::info("[TDF-Loc] Nav Goal received: t=[{:.3f}, {:.3f}, {:.3f}] -> scan-to-map registration queued",
                 T_map_imu.translation().x(), T_map_imu.translation().y(), T_map_imu.translation().z());
  });

#ifdef TDFLOC_USE_KISS_MATCHER
  if (enable_kiss_matcher_) {
    kiss_matcher::KISSMatcherConfig km_config(
      static_cast<float>(params.kiss_matcher_voxel_size),
      true, params.kiss_matcher_use_quatro, 1.0f, 5000, 3.0f, 5.0f,
      static_cast<float>(params.kiss_matcher_robin_noise_bound_gain),
      static_cast<float>(params.kiss_matcher_solver_noise_bound_gain));
    km_config.use_ratio_test_ = params.kiss_matcher_use_ratio_test;
    kiss_matcher_ = std::make_unique<kiss_matcher::KISSMatcher>(km_config);
    spdlog::info("[TDF-Loc] KISS-Matcher initialized (voxel_size={}, use_quatro={}, min_inliers={}, robin_gain={}, solver_gain={}, ratio_test={})",
                 params.kiss_matcher_voxel_size, params.kiss_matcher_use_quatro, params.kiss_matcher_min_inliers,
                 params.kiss_matcher_robin_noise_bound_gain, params.kiss_matcher_solver_noise_bound_gain, params.kiss_matcher_use_ratio_test);

    Callbacks::on_global_relocalize.add([this]() {
      needs_global_relocalize_ = true;
      spdlog::info("[TDF-Loc] Global relocalization requested via KISS-Matcher");
    });

    Callbacks::on_kiss_matcher_param_update.add([this](const KissMatcherParams& p) {
      enable_kiss_matcher_ = p.enable;
      kiss_matcher_min_inliers_ = p.min_inliers;
      kiss_matcher_num_accum_frames_ = p.num_accum_frames;
      kiss_matcher_scan_z_filter_enable_ = p.scan_z_filter_enable;
      kiss_matcher_scan_z_min_ = p.scan_z_min;
      kiss_matcher_scan_z_max_ = p.scan_z_max;
      kiss_matcher_map_z_filter_enable_ = p.map_z_filter_enable;
      kiss_matcher_map_z_min_ = p.map_z_min;
      kiss_matcher_map_z_max_ = p.map_z_max;
      kiss_matcher_map_crop_enable_ = p.map_crop_enable;
      kiss_matcher_map_crop_radius_ = p.map_crop_radius;

      double robin_gain = p.robin_noise_bound_gain;
      double solver_gain = p.solver_noise_bound_gain;
      if (solver_gain > robin_gain) solver_gain = robin_gain;  // KISS-Matcher requires robin >= solver
      const bool needs_rebuild = std::abs(p.voxel_size - kiss_matcher_voxel_size_runtime_.load()) > 1e-6 ||
                                 p.use_quatro != kiss_matcher_use_quatro_runtime_.load() ||
                                 std::abs(robin_gain - kiss_matcher_robin_noise_bound_gain_.load()) > 1e-6 ||
                                 std::abs(solver_gain - kiss_matcher_solver_noise_bound_gain_.load()) > 1e-6 ||
                                 p.use_ratio_test != kiss_matcher_use_ratio_test_.load();
      kiss_matcher_voxel_size_runtime_ = p.voxel_size;
      kiss_matcher_use_quatro_runtime_ = p.use_quatro;
      kiss_matcher_robin_noise_bound_gain_ = robin_gain;
      kiss_matcher_solver_noise_bound_gain_ = solver_gain;
      kiss_matcher_use_ratio_test_ = p.use_ratio_test;
      if (needs_rebuild) {
        std::lock_guard<std::mutex> lock(kiss_matcher_mutex_);
        kiss_matcher::KISSMatcherConfig km_config(
          static_cast<float>(p.voxel_size), true, p.use_quatro, 1.0f, 5000, 3.0f, 5.0f,
          static_cast<float>(robin_gain), static_cast<float>(solver_gain));
        km_config.use_ratio_test_ = p.use_ratio_test;
        kiss_matcher_ = std::make_unique<kiss_matcher::KISSMatcher>(km_config);
        spdlog::info("[TDF-Loc] KISS-Matcher rebuilt (voxel_size={}, use_quatro={}, enable={})", p.voxel_size, p.use_quatro, p.enable);
      } else {
        spdlog::info("[TDF-Loc] KISS-Matcher params updated (min_inliers={}, enable={})", p.min_inliers, p.enable);
      }
    });
  }
#endif
}

LocalizationEstimationGPU::~LocalizationEstimationGPU() {}

void LocalizationEstimationGPU::set_initial_pose(const Eigen::Isometry3d& T_map_imu) {
  init_T_map_imu_ = T_map_imu;
  localized_ = true;
  spdlog::info("[TDF-Loc] Initial pose set: t=[{:.3f}, {:.3f}, {:.3f}]",
               T_map_imu.translation().x(), T_map_imu.translation().y(), T_map_imu.translation().z());
}

bool LocalizationEstimationGPU::load_prior_map(const std::string& map_path) {
  spdlog::info("[TDF-Loc] Loading prior map from: {}", map_path);

  pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cloud(new pcl::PointCloud<pcl::PointXYZ>);
  std::string ext = map_path.substr(map_path.find_last_of(".") + 1);
  if (ext == "pcd" || ext == "PCD") {
    if (pcl::io::loadPCDFile(map_path, *pcl_cloud) < 0) { spdlog::error("[TDF-Loc] Failed to load PCD file: {}", map_path); return false; }
  } else if (ext == "ply" || ext == "PLY") {
    if (pcl::io::loadPLYFile(map_path, *pcl_cloud) < 0) { spdlog::error("[TDF-Loc] Failed to load PLY file: {}", map_path); return false; }
  } else {
    spdlog::error("[TDF-Loc] Unsupported map format: {}", ext); return false;
  }
  if (pcl_cloud->empty()) { spdlog::error("[TDF-Loc] Loaded map is empty"); return false; }
  spdlog::info("[TDF-Loc] Map loaded: {} points", pcl_cloud->size());

  std::vector<Eigen::Vector4d> points(pcl_cloud->size());
  for (size_t i = 0; i < pcl_cloud->size(); i++) {
    points[i] << pcl_cloud->points[i].x, pcl_cloud->points[i].y, pcl_cloud->points[i].z, 1.0;
  }
  prior_map_points_cpu_ = points;
  auto cpu_cloud = std::make_shared<gtsam_points::PointCloudCPU>(points);

  // Point-to-TDF scan-to-map: build the grid truncated distance field once on the CPU and upload
  // it to the GPU (the CPU copy is not needed afterwards).
  if (enable_scan_to_map_ && use_tdf_scan_to_map_) {
    const TDFPriorMap tdf_map(points, tdf_map_params_);
    gpu_tdf_map_ = GpuTDF::from_cpu(tdf_map);
  }

  spdlog::info("[TDF-Loc] Building KdTree for covariance estimation...");
  const int k_neighbors = 20;
  gtsam_points::KdTree2<gtsam_points::PointCloud> kdtree(cpu_cloud);
  std::vector<int> neighbors(cpu_cloud->size() * k_neighbors);
#pragma omp parallel for schedule(guided, 64)
  for (int i = 0; i < static_cast<int>(cpu_cloud->size()); i++) {
    std::vector<size_t> k_indices(k_neighbors);
    std::vector<double> k_sq_dists(k_neighbors);
    kdtree.knn_search(cpu_cloud->points[i].data(), k_neighbors, k_indices.data(), k_sq_dists.data());
    for (int j = 0; j < k_neighbors; j++) neighbors[i * k_neighbors + j] = static_cast<int>(k_indices[j]);
  }
  spdlog::info("[TDF-Loc] Estimating point covariances...");
  tdfloc::CloudCovarianceEstimation cov_estimation;
  std::vector<Eigen::Vector4d> normals;
  std::vector<Eigen::Matrix4d> covs;
  cov_estimation.estimate(cpu_cloud->points_storage, neighbors, normals, covs);
  cpu_cloud->add_covs(covs);
  cpu_cloud->add_normals(normals);
  spdlog::info("[TDF-Loc] Covariances estimated: {} covs, {} normals", covs.size(), normals.size());

  spdlog::info("[TDF-Loc] Uploading map to GPU...");
  auto map_stream = std::make_shared<gtsam_points::CUDAStream>();
  prior_map_points_ = gtsam_points::PointCloudGPU::clone(*cpu_cloud, *map_stream);

  spdlog::info("[TDF-Loc] Creating voxelmaps (levels={}, base_res={})...", map_voxelmap_levels_, map_voxel_resolution_);
  prior_map_voxelmaps_.clear();
  for (int i = 0; i < map_voxelmap_levels_; i++) {
    double resolution = map_voxel_resolution_ * std::pow(map_voxelmap_scaling_factor_, i);
    auto voxelmap = std::make_shared<gtsam_points::GaussianVoxelMapGPU>(resolution, 8192 * 4, 10, 1e-3, *map_stream);
    voxelmap->insert(*prior_map_points_);
    prior_map_voxelmaps_.push_back(voxelmap);
    spdlog::info("[TDF-Loc]   Level {}: resolution={:.3f}m", i, resolution);
  }

  spdlog::info("[TDF-Loc] Prior map loaded and voxelized successfully");
  return true;
}

bool LocalizationEstimationGPU::load_reloc_map(const std::string& map_path) {
#ifdef TDFLOC_USE_KISS_MATCHER
  spdlog::info("[TDF-Loc] Loading relocalization map (KISS-Matcher target) from: {}", map_path);
  pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cloud(new pcl::PointCloud<pcl::PointXYZ>);
  std::string ext = map_path.substr(map_path.find_last_of(".") + 1);
  if (ext == "pcd" || ext == "PCD") {
    if (pcl::io::loadPCDFile(map_path, *pcl_cloud) < 0) { spdlog::error("[TDF-Loc] Failed to load reloc PCD: {}", map_path); return false; }
  } else if (ext == "ply" || ext == "PLY") {
    if (pcl::io::loadPLYFile(map_path, *pcl_cloud) < 0) { spdlog::error("[TDF-Loc] Failed to load reloc PLY: {}", map_path); return false; }
  } else {
    spdlog::error("[TDF-Loc] Unsupported reloc map format: {}", ext); return false;
  }
  if (pcl_cloud->empty()) { spdlog::error("[TDF-Loc] Loaded reloc map is empty"); return false; }

  std::vector<Eigen::Vector3f> raw(pcl_cloud->size());
  for (size_t i = 0; i < pcl_cloud->size(); i++) {
    raw[i] = Eigen::Vector3f(pcl_cloud->points[i].x, pcl_cloud->points[i].y, pcl_cloud->points[i].z);
  }
  const double vs = kiss_matcher_voxel_size_runtime_.load();
  prior_map_points_3f_ = kiss_matcher::VoxelgridSampling(raw, vs);
  map_filter_cache_valid_ = false;
  spdlog::info("[TDF-Loc] KISS-Matcher target prepared: {} -> {} points (voxel={:.2f}m)", raw.size(), prior_map_points_3f_.size(), vs);
  return true;
#else
  (void)map_path;
  return true;
#endif
}

std::shared_ptr<gtsam::NonlinearFactor> LocalizationEstimationGPU::make_scan_to_map_factor_gpu(
  const gtsam::Key key,
  const std::shared_ptr<gtsam_points::GaussianVoxelMapGPU>& map_voxelmap,
  const std::shared_ptr<const gtsam_points::PointCloud>& source) {
  auto stream_buffer = stream_buffer_roundrobin->get_stream_buffer();
  auto factor = gtsam::make_shared<gtsam_points::IntegratedVGICPFactorGPU>(
    gtsam::Pose3::Identity(), key, map_voxelmap, source, stream_buffer.first, stream_buffer.second);
  factor->set_enable_surface_validation(true);
  if (enable_gnc_) {
    // Per-correspondence GNC, adaptive c^2 (chi2(3) 0.95 quantile = 7.815), like the CPU path.
    factor->set_gnc(true, /*adaptive=*/true, gnc_noise_bound_, /*chi2_quantile=*/7.815, gnc_mu_init_, gnc_mu_decay_);
  }
  return factor;
}

void LocalizationEstimationGPU::add_scan_to_map_factors(gtsam::NonlinearFactorGraph& graph, int index) {
  if (!enable_scan_to_map_ || !has_map()) {
    return;
  }

  if (use_vgicp_scan_to_map_) {
    const int num_s2m = std::max(1, static_cast<int>(std::round(scan_to_map_weight_)));
    for (const auto& map_voxelmap : prior_map_voxelmaps_)
      for (int w = 0; w < num_s2m; w++)
        graph.add(make_scan_to_map_factor_gpu(X(index), map_voxelmap, frames[index]->frame));
  }

  // Point-to-TDF only once localized: before that it would pull the odometry toward wrong map
  // surfaces and break KISS-Matcher relocalization (see LocalizationEstimationCPU).
  if (use_tdf_scan_to_map_ && gpu_tdf_map_ && localized_) {
    const auto& source = frames[index]->frame;
    if (source && source->points != nullptr && source->size() > 0) {
      graph.add(gtsam::make_shared<IntegratedPointToTDFFactor>(X(index), source, gpu_tdf_map_, tdf_factor_params_));
    }
  }
}

gtsam::NonlinearFactorGraph LocalizationEstimationGPU::create_factors(
  const int current,
  const std::shared_ptr<gtsam::ImuFactor>& imu_factor,
  gtsam::Values& new_values) {

#ifdef TDFLOC_USE_KISS_MATCHER
  // ===== KISS-Matcher global relocalization (CPU FPFH/RANSAC on accumulated source scan) =====
  const int min_frames_for_relocalization = 5;
  if (enable_kiss_matcher_ && needs_global_relocalize_.load() && current >= min_frames_for_relocalization && has_map()) {
    needs_global_relocalize_ = false;

    const int window_first_index = static_cast<int>(frames.size() - frames.inner_size());
    const int num_accum_frames = std::min({kiss_matcher_num_accum_frames_.load(), static_cast<int>(frames.inner_size())});
    const int start_frame = std::max(window_first_index, current - num_accum_frames + 1);
    const Eigen::Isometry3d T_current_world = frames[current]->T_world_imu.inverse();

    size_t total_pts = 0;
    for (int i = start_frame; i <= current; i++) {
      if (i < 0 || i >= static_cast<int>(frames.size()) || !frames[i] || !frames[i]->frame) continue;
      total_pts += frames[i]->frame->size();
    }
    spdlog::info("[TDF-Loc] Running KISS-Matcher: {} frames, {} points...", num_accum_frames, total_pts);

    std::vector<Eigen::Vector3f> scan_local;
    scan_local.reserve(total_pts);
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
    const std::vector<Eigen::Vector3f>* target = &prior_map_points_3f_;
    const bool z_on = kiss_matcher_map_z_filter_enable_.load();
    const bool crop_on = kiss_matcher_map_crop_enable_.load() && kiss_matcher_prior_valid_.load();
    if (z_on || crop_on) {
      const double zmin = kiss_matcher_map_z_min_.load(), zmax = kiss_matcher_map_z_max_.load();
      const double cx = kiss_matcher_prior_cx_.load(), cy = kiss_matcher_prior_cy_.load();
      const double radius = kiss_matcher_map_crop_radius_.load();
      const bool stale = !map_filter_cache_valid_ || map_filter_cache_z_on_ != z_on || map_filter_cache_crop_on_ != crop_on ||
                         map_filter_cache_zmin_ != zmin || map_filter_cache_zmax_ != zmax ||
                         map_filter_cache_cx_ != cx || map_filter_cache_cy_ != cy || map_filter_cache_radius_ != radius;
      if (stale) {
        const double r2 = radius * radius;
        prior_map_points_filtered_.clear();
        prior_map_points_filtered_.reserve(prior_map_points_3f_.size());
        for (const auto& pt : prior_map_points_3f_) {
          if (z_on && (pt.z() < zmin || pt.z() > zmax)) continue;
          if (crop_on) { const double dx = pt.x() - cx, dy = pt.y() - cy; if (dx * dx + dy * dy > r2) continue; }
          prior_map_points_filtered_.push_back(pt);
        }
        map_filter_cache_valid_ = true; map_filter_cache_z_on_ = z_on; map_filter_cache_crop_on_ = crop_on;
        map_filter_cache_zmin_ = zmin; map_filter_cache_zmax_ = zmax;
        map_filter_cache_cx_ = cx; map_filter_cache_cy_ = cy; map_filter_cache_radius_ = radius;
      }
      target = &prior_map_points_filtered_;
    }

    constexpr size_t kMinPointsForMatching = 100;
    if (scan_local.size() < kMinPointsForMatching || target->size() < kMinPointsForMatching) {
      spdlog::warn("[TDF-Loc] KISS-Matcher skipped: too few points (src={}, tgt={})", scan_local.size(), target->size());
    } else {
      auto result = kiss_matcher_->estimate(scan_local, *target);
      const size_t num_inliers = kiss_matcher_->getNumFinalInliers();
      spdlog::info("[TDF-Loc] KISS-Matcher stages: initial_corr={}, pruned_corr={}, rot_inliers={}, trans_inliers={} (src_pts={}, tgt_pts={})",
                   kiss_matcher_->getInitialCorrespondences().size(), kiss_matcher_->getFinalCorrespondences().size(),
                   kiss_matcher_->getNumRotationInliers(), num_inliers, scan_local.size(), target->size());
      if (result.valid && static_cast<int>(num_inliers) >= kiss_matcher_min_inliers_) {
        Eigen::Isometry3d T_map_imu = Eigen::Isometry3d::Identity();
        T_map_imu.linear() = result.rotation;
        T_map_imu.translation() = result.translation;
        spdlog::info("[TDF-Loc] KISS-Matcher succeeded: inliers={}, t=[{:.3f}, {:.3f}, {:.3f}]",
                     num_inliers, T_map_imu.translation().x(), T_map_imu.translation().y(), T_map_imu.translation().z());
        std::lock_guard<std::mutex> lock(relocalize_mutex_);
        pending_relocalize_pose_ = T_map_imu;
        relocalize_is_3d_ = true;
        needs_relocalize_ = true;
        Callbacks::on_global_relocalize_success();
      } else {
        spdlog::warn("[TDF-Loc] KISS-Matcher failed: valid={}, inliers={} (min={})", result.valid, num_inliers, kiss_matcher_min_inliers_.load());
      }
    }
  }
#endif

  // ===== RViz "2D Nav Goal": refine the clicked pose via GPU scan-to-map VGICP =====
  if (needs_nav_goal_register_.load() && !has_map()) {
    needs_nav_goal_register_ = false;
    spdlog::warn("[TDF-Loc] Nav Goal registration skipped: prior map not loaded.");
  } else if (needs_nav_goal_register_.load() && current > 0 && frames[current] && frames[current]->frame) {
    needs_nav_goal_register_ = false;
    Eigen::Isometry3d T_init;
    {
      std::lock_guard<std::mutex> lock(relocalize_mutex_);
      T_init = nav_goal_pose_;
    }
    const double seed_yaw = std::atan2(T_init.linear()(1, 0), T_init.linear()(0, 0));
    Eigen::Isometry3d T_seed = Eigen::Isometry3d::Identity();
    T_seed.translation() = T_init.translation();
    T_seed.linear() = Eigen::AngleAxisd(seed_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() * gravity_aligned_rotation_;

    const gtsam::Key reg_key = X(0);
    const gtsam::Pose3 seed_pose(T_seed.matrix());
    gtsam::Pose3 cur = seed_pose;
    const int max_outer = 8;
    for (int outer = 0; outer < max_outer; outer++) {
      gtsam::NonlinearFactorGraph g;
      gtsam::Values v;
      v.insert(reg_key, cur);
      g.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(reg_key, seed_pose, gtsam::noiseModel::Isotropic::Precision(6, 1e-4));
      for (const auto& vmap : prior_map_voxelmaps_) {
        auto stream_buffer = stream_buffer_roundrobin->get_stream_buffer();
        auto f = gtsam::make_shared<gtsam_points::IntegratedVGICPFactorGPU>(
          gtsam::Pose3::Identity(), reg_key, vmap, frames[current]->frame, stream_buffer.first, stream_buffer.second);
        f->set_enable_surface_validation(true);
        g.add(f);
      }
      gtsam::LevenbergMarquardtParams lm;
      lm.setMaxIterations(100);
      lm.setRelativeErrorTol(1e-10);
      lm.setAbsoluteErrorTol(1e-10);
      lm.setlambdaUpperBound(1e10);
      gtsam::LevenbergMarquardtOptimizer opt(g, v, lm);
      const gtsam::Pose3 next = opt.optimize().at<gtsam::Pose3>(reg_key);
      const double step_t = (next.translation() - cur.translation()).norm();
      const double step_r = Eigen::AngleAxisd(cur.rotation().matrix().transpose() * next.rotation().matrix()).angle();
      cur = next;
      if (step_t < 1e-3 && step_r < 1e-3) break;
    }
    const Eigen::Isometry3d T_refined(cur.matrix());
    spdlog::info("[TDF-Loc] Nav Goal GICP @frame {}: t=[{:.2f}, {:.2f}, {:.2f}] -> [{:.2f}, {:.2f}, {:.2f}]",
                 current, T_seed.translation().x(), T_seed.translation().y(), T_seed.translation().z(),
                 T_refined.translation().x(), T_refined.translation().y(), T_refined.translation().z());
    std::lock_guard<std::mutex> lock(relocalize_mutex_);
    pending_relocalize_pose_ = T_refined;
    relocalize_is_3d_ = true;
    needs_relocalize_ = true;
  }

  // ===== Apply a pending relocalization: reset the smoother and reseed at the relocalized pose =====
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
      spdlog::info("[TDF-Loc] Relocalization (3D) at frame {}: t=[{:.3f}, {:.3f}, {:.3f}]",
                   current, new_pose.translation().x(), new_pose.translation().y(), new_pose.translation().z());
    } else {
      const double yaw = std::atan2(reloc_pose.linear()(1, 0), reloc_pose.linear()(0, 0));
      new_pose.translation() = reloc_pose.translation();
      new_pose.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() * gravity_aligned_rotation_;
      spdlog::info("[TDF-Loc] Relocalization (2D) at frame {}: t=[{:.3f}, {:.3f}, {:.3f}], yaw={:.3f}",
                   current, new_pose.translation().x(), new_pose.translation().y(), new_pose.translation().z(), yaw);
    }

    init_T_map_imu_ = new_pose;
    localized_ = true;

    if (current > 0) {
      gtsam::ISAM2Params isam2_params;
      if (this->params->use_isam2_dogleg) {
        gtsam::ISAM2DoglegParams dogleg_params; dogleg_params.setWildfireThreshold(1e-6);
        isam2_params.setOptimizationParams(dogleg_params);
      } else {
        gtsam::ISAM2GaussNewtonParams gn_params; gn_params.setWildfireThreshold(1e-6);
        isam2_params.setOptimizationParams(gn_params);
      }
      isam2_params.findUnusedFactorSlots = true;
      isam2_params.relinearizeSkip = this->params->isam2_relinearize_skip;
      isam2_params.setRelinearizeThreshold(this->params->isam2_relinearize_thresh);
      smoother.reset(new FixedLagSmootherExt(this->params->smoother_lag, isam2_params));

      gtsam::NonlinearFactorGraph init_factors;
      gtsam::Values init_values;
      std::map<std::uint64_t, double> init_stamps;
      const double stamp = frames[current]->stamp;
      const gtsam::Pose3 reloc_pose_gtsam(new_pose.matrix());

      gtsam::SharedNoiseModel pose_prior_noise;
      if (is_3d) {
        pose_prior_noise = gtsam::noiseModel::Diagonal::Precisions((Eigen::VectorXd(6) << 1e2, 1e2, 1e2, 1e3, 1e3, 1e3).finished());
      } else {
        pose_prior_noise = gtsam::noiseModel::Isotropic::Precision(6, 1e6);
      }
      init_factors.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(X(current), reloc_pose_gtsam, pose_prior_noise);
      const gtsam::Vector3 reset_vel = gtsam::Vector3::Zero();
      const gtsam::imuBias::ConstantBias reset_bias;
      init_factors.emplace_shared<gtsam::PriorFactor<gtsam::Vector3>>(V(current), reset_vel, gtsam::noiseModel::Isotropic::Precision(3, 1e2));
      init_factors.emplace_shared<gtsam::PriorFactor<gtsam::imuBias::ConstantBias>>(B(current), reset_bias, gtsam::noiseModel::Isotropic::Precision(6, 1e2));

      init_values.insert(X(current), reloc_pose_gtsam);
      init_values.insert(V(current), reset_vel);
      init_values.insert(B(current), reset_bias);
      init_stamps[X(current)] = stamp;
      init_stamps[V(current)] = stamp;
      init_stamps[B(current)] = stamp;

      add_scan_to_map_factors(init_factors, current);

      smoother->update(init_factors, init_values, init_stamps);
      const int num_extra = is_3d ? 5 : 1;
      for (int iter = 0; iter < num_extra; iter++) smoother->update();

      Eigen::Isometry3d optimized_pose(smoother->calculateEstimate<gtsam::Pose3>(X(current)).matrix());
      frames[current]->T_world_imu = optimized_pose;
      marginalized_cursor = current;
      needs_smoother_reset_ = true;

      keyframes.clear();
      keyframes.push_back(frames[current]);
      return gtsam::NonlinearFactorGraph();
    }
  }

  // ===== Frame 0: seed the initial pose / publish the prior map =====
  if (current == 0) {
    gravity_aligned_rotation_ = frames[0]->T_world_imu.linear();
    if (localized_ && has_map()) {
      frames[0]->T_world_imu = init_T_map_imu_;
      if (new_values.exists(X(0))) new_values.update(X(0), gtsam::Pose3(init_T_map_imu_.matrix()));
      else new_values.insert(X(0), gtsam::Pose3(init_T_map_imu_.matrix()));
    }
    if (!prior_map_published_ && !prior_map_points_cpu_.empty()) {
      Callbacks::on_prior_map_loaded(prior_map_points_cpu_);
      prior_map_published_ = true;
    }
    return gtsam::NonlinearFactorGraph();
  }

  // ===== Scan-to-scan + IMU (base GPU) then scan-to-map (VGICP and/or point-to-TDF, GPU) =====
  gtsam::NonlinearFactorGraph factors = OdometryEstimationGPU::create_factors(current, imu_factor, new_values);
  add_scan_to_map_factors(factors, current);

  return factors;
}

void LocalizationEstimationGPU::update_smoother(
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
