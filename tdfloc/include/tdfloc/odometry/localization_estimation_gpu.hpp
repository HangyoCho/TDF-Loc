#pragma once

#include <map>
#include <mutex>
#include <atomic>
#include <memory>
#include <vector>

#include <gtsam/inference/Key.h>
#include <tdfloc/odometry/odometry_estimation_gpu.hpp>
#include <tdfloc/odometry/tdf_prior_map.hpp>
#include <tdfloc/odometry/gpu_tdf.hpp>
#include <tdfloc/odometry/integrated_point_to_tdf_factor.hpp>
#include <gtsam_points/types/point_cloud_gpu.hpp>
#include <gtsam_points/types/gaussian_voxelmap_gpu.hpp>

namespace gtsam_points {
class PointCloud;
}  // namespace gtsam_points

namespace gtsam {
class NonlinearFactor;
}  // namespace gtsam

#ifdef TDFLOC_USE_KISS_MATCHER
namespace kiss_matcher {
class KISSMatcher;
}  // namespace kiss_matcher
#endif

namespace tdfloc {

/**
 * @brief Parameters for LocalizationEstimationGPU (TDF-Loc)
 * @ref Koide et al., "Tightly Coupled Range Inertial Localization on a 3D Prior Map
 *      Based on Sliding Window Factor Graph Optimization", ICRA2024
 */
struct LocalizationEstimationGPUParams : public OdometryEstimationGPUParams {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  LocalizationEstimationGPUParams();
  virtual ~LocalizationEstimationGPUParams();

public:
  // Map loading params
  std::string map_path;        // localization map: continuous scan-to-map tracking
  std::string reloc_map_path;  // relocalization map: KISS-Matcher + Nav Goal GICP ("" = reuse map_path)
  double map_voxel_resolution;
  int map_voxelmap_levels;
  double map_voxelmap_scaling_factor;
  // Relocalization-map voxelmap params (Nav Goal scan-to-map GICP target; CPU VGICP).
  double reloc_map_voxel_resolution;
  int reloc_map_voxelmap_levels;
  double reloc_map_voxelmap_scaling_factor;

  // Initial pose params
  bool init_by_params;
  Eigen::Isometry3d init_T_world_imu_loc;

  // Scan-to-map registration params
  bool enable_scan_to_map;  // master switch: false = no scan-to-map factor at all (neither VGICP nor TDF)
  std::string scan_to_map;  // scan-to-map factor: "tdf" (default) | "vgicp" | "tdf+vgicp"
  double scan_to_map_weight;  // VGICP only: number of copies of the VGICP scan-to-map factor

  // Point-to-TDF scan-to-map (scan_to_map = "tdf" or "tdf+vgicp"). The field is built on the CPU
  // and queried on the GPU (GpuTDF, float32).
  double tdf_resolution;          // [m] grid TDF voxel size
  double tdf_truncation;          // [m] mu_t: Phi is clamped to this; beyond it the gradient is 0
  double tdf_sigma;               // [m] residual std (information = 1 / sigma^2)
  std::string tdf_robust_kernel;  // "none" | "huber" | "cauchy" | "dcs"
  double tdf_huber_delta;         // Huber threshold [sigma units]
  double tdf_dcs_phi0;            // DCS Phi0 [chi^2 units]
  int tdf_num_threads;            // OpenMP threads (CPU backend only; unused by the GPU query)

  // GNC robust scan-to-map weighting (per-correspondence Geman-McClure on the GPU kernel).
  // c^2 is adaptive per frame (residual median); gnc_noise_bound is the fixed floor.
  bool enable_gnc;
  double gnc_noise_bound;
  double gnc_mu_init;
  double gnc_mu_decay;

#ifdef TDFLOC_USE_KISS_MATCHER
  // KISS-Matcher global relocalization (CPU FPFH/RANSAC; produces a pose that resets the smoother)
  bool enable_kiss_matcher;
  double kiss_matcher_voxel_size;
  bool kiss_matcher_use_quatro;
  int kiss_matcher_min_inliers;
  double kiss_matcher_robin_noise_bound_gain;
  double kiss_matcher_solver_noise_bound_gain;
  int kiss_matcher_num_accum_frames;
  bool kiss_matcher_use_ratio_test;
  bool kiss_matcher_scan_z_filter_enable;
  double kiss_matcher_scan_z_min;
  double kiss_matcher_scan_z_max;
  bool kiss_matcher_map_z_filter_enable;
  double kiss_matcher_map_z_min;
  double kiss_matcher_map_z_max;
  bool kiss_matcher_map_crop_enable;
  double kiss_matcher_map_crop_radius;
#endif
};

/**
 * @brief GPU-based tightly coupled LiDAR-IMU localization on a prior map (TDF-Loc)
 *
 * Same factor-graph structure as LocalizationEstimationCPU, but scan-to-scan / scan-to-map
 * VGICP run on the GPU (gtsam_points CUDA). Per frame the iSAM2 fixed-lag smoother jointly
 * optimizes IMU preintegration + scan-to-scan VGICP(GPU) + scan-to-map VGICP(GPU).
 *
 * Relocalization (ported from the CPU module; CPU/pose-level, GPU frames retain CPU points):
 *   - KISS-Matcher global relocalization (recovery from large offsets)
 *   - RViz "2D Pose Estimate" 2D relocalization
 *   - RViz "2D Nav Goal" scan-to-map GICP refinement (CPU VGICP on the reloc map)
 * A successful relocalization resets the smoother and reseeds it at the relocalized pose.
 *
 * @ref Koide et al., ICRA2024
 */
class LocalizationEstimationGPU : public OdometryEstimationGPU {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  LocalizationEstimationGPU(const LocalizationEstimationGPUParams& params = LocalizationEstimationGPUParams());
  virtual ~LocalizationEstimationGPU() override;

  bool load_prior_map(const std::string& map_path);
  // Loads the relocalization map: CPU Nav-Goal scan-to-map GICP voxelmaps and
  // (if KISS-Matcher is enabled) the KISS-Matcher target points.
  bool load_reloc_map(const std::string& map_path);
  void set_initial_pose(const Eigen::Isometry3d& T_map_imu);
  bool has_map() const { return !prior_map_voxelmaps_.empty(); }
  bool is_localized() const { return localized_; }

protected:
  virtual gtsam::NonlinearFactorGraph create_factors(
    const int current,
    const std::shared_ptr<gtsam::ImuFactor>& imu_factor,
    gtsam::Values& new_values) override;

  // Skip the base smoother update for one cycle after a relocalization reset
  // (the reset updates the smoother directly).
  virtual void update_smoother(
    const gtsam::NonlinearFactorGraph& new_factors,
    const gtsam::Values& new_values,
    const std::map<std::uint64_t, double>& new_stamp,
    int update_count = 0) override;

  // Build a unary scan-to-map VGICP(GPU) factor against the prior map.
  std::shared_ptr<gtsam::NonlinearFactor> make_scan_to_map_factor_gpu(
    const gtsam::Key key,
    const std::shared_ptr<gtsam_points::GaussianVoxelMapGPU>& map_voxelmap,
    const std::shared_ptr<const gtsam_points::PointCloud>& source);

  // Adds the scan-to-map factors selected by enable_scan_to_map / scan_to_map for frames[index]
  // (VGICP, then point-to-TDF) to `graph`.
  void add_scan_to_map_factors(gtsam::NonlinearFactorGraph& graph, int index);

private:
  // Params
  double map_voxel_resolution_;
  int map_voxelmap_levels_;
  double map_voxelmap_scaling_factor_;
  double reloc_map_voxel_resolution_;
  int reloc_map_voxelmap_levels_;
  double reloc_map_voxelmap_scaling_factor_;
  bool enable_scan_to_map_;
  bool use_vgicp_scan_to_map_;  // scan_to_map = "vgicp" | "tdf+vgicp"
  bool use_tdf_scan_to_map_;    // scan_to_map = "tdf" | "tdf+vgicp"
  double scan_to_map_weight_;
  bool enable_gnc_;
  double gnc_noise_bound_;
  double gnc_mu_init_;
  double gnc_mu_decay_;

  // State
  bool localized_;
  Eigen::Isometry3d init_T_map_imu_;
  Eigen::Matrix3d gravity_aligned_rotation_;  // roll/pitch from initial gravity alignment

  // Relocalization (from RViz /initialpose or KISS-Matcher)
  std::atomic<bool> needs_relocalize_;
  std::mutex relocalize_mutex_;
  Eigen::Isometry3d pending_relocalize_pose_;
  bool relocalize_is_3d_;
  bool needs_smoother_reset_;

  // RViz "2D Nav Goal": move pose to the clicked location and refine via scan-to-map VGICP (CPU).
  std::atomic<bool> needs_nav_goal_register_{false};
  Eigen::Isometry3d nav_goal_pose_;  // guarded by relocalize_mutex_

  // Point-to-TDF scan-to-map: CPU-built field, GPU-resident copy used by the factor.
  TDFPriorMap::Params tdf_map_params_;
  IntegratedPointToTDFFactor::Params tdf_factor_params_;
  GpuTDF::ConstPtr gpu_tdf_map_;

  // Map Data (GPU). Nav-Goal refine reuses prior_map_voxelmaps_ via GPU VGICP.
  std::shared_ptr<gtsam_points::PointCloudGPU> prior_map_points_;
  std::vector<std::shared_ptr<gtsam_points::GaussianVoxelMapGPU>> prior_map_voxelmaps_;

  // For viewer visualization (delayed publish)
  std::vector<Eigen::Vector4d> prior_map_points_cpu_;
  bool prior_map_published_;

#ifdef TDFLOC_USE_KISS_MATCHER
  std::atomic<bool> enable_kiss_matcher_;
  std::atomic<int> kiss_matcher_min_inliers_;
  std::atomic<double> kiss_matcher_voxel_size_runtime_;
  std::atomic<bool> kiss_matcher_use_quatro_runtime_;
  std::atomic<double> kiss_matcher_robin_noise_bound_gain_;
  std::atomic<double> kiss_matcher_solver_noise_bound_gain_;
  std::atomic<int> kiss_matcher_num_accum_frames_;
  std::atomic<bool> kiss_matcher_use_ratio_test_;
  std::atomic<bool> kiss_matcher_scan_z_filter_enable_;
  std::atomic<double> kiss_matcher_scan_z_min_;
  std::atomic<double> kiss_matcher_scan_z_max_;
  std::atomic<bool> kiss_matcher_map_z_filter_enable_;
  std::atomic<double> kiss_matcher_map_z_min_;
  std::atomic<double> kiss_matcher_map_z_max_;
  std::atomic<bool> kiss_matcher_map_crop_enable_;
  std::atomic<double> kiss_matcher_map_crop_radius_;
  std::atomic<bool> kiss_matcher_prior_valid_{false};
  std::atomic<double> kiss_matcher_prior_cx_{0.0};
  std::atomic<double> kiss_matcher_prior_cy_{0.0};
  std::atomic<bool> needs_global_relocalize_;
  std::mutex kiss_matcher_mutex_;
  std::unique_ptr<kiss_matcher::KISSMatcher> kiss_matcher_;
  std::vector<Eigen::Vector3f> prior_map_points_3f_;
  std::vector<Eigen::Vector3f> prior_map_points_filtered_;
  bool map_filter_cache_valid_ = false;
  bool map_filter_cache_z_on_ = false;
  bool map_filter_cache_crop_on_ = false;
  double map_filter_cache_zmin_ = 0.0;
  double map_filter_cache_zmax_ = 0.0;
  double map_filter_cache_cx_ = 0.0;
  double map_filter_cache_cy_ = 0.0;
  double map_filter_cache_radius_ = 0.0;
#endif
};

}  // namespace tdfloc
