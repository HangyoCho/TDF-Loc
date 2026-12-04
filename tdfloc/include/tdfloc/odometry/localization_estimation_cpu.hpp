#pragma once

#include <map>
#include <mutex>
#include <atomic>
#include <memory>
#include <gtsam/inference/Key.h>
#include <tdfloc/odometry/odometry_estimation_cpu.hpp>
#include <tdfloc/odometry/tdf_prior_map.hpp>
#include <tdfloc/odometry/integrated_point_to_tdf_factor.hpp>

namespace gtsam_points {
class PointCloud;
class PointCloudCPU;
class GaussianVoxelMap;
class GaussianVoxelMapCPU;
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
 * @brief Parameters for LocalizationEstimationCPU (TDF-Loc CPU)
 * @ref Koide et al., "Tightly Coupled Range Inertial Localization on a 3D Prior Map
 *      Based on Sliding Window Factor Graph Optimization", ICRA2024
 */
struct LocalizationEstimationCPUParams : public OdometryEstimationCPUParams {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  LocalizationEstimationCPUParams();
  virtual ~LocalizationEstimationCPUParams();

public:
  // Map loading params
  std::string map_path;        // localization map: continuous scan-to-map tracking
  std::string reloc_map_path;  // relocalization map: KISS-Matcher + Nav Goal scan-to-map GICP (empty = reuse map_path)
  double map_voxel_resolution;
  int map_voxelmap_levels;
  double map_voxelmap_scaling_factor;
  // Relocalization-map voxelmap params (Nav Goal scan-to-map GICP target).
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

  // Point-to-TDF scan-to-map (scan_to_map = "tdf" or "tdf+vgicp")
  double tdf_resolution;          // [m] grid TDF voxel size
  double tdf_truncation;          // [m] mu_t: Phi is clamped to this; beyond it the gradient is 0
  double tdf_sigma;               // [m] residual std (information = 1 / sigma^2)
  std::string tdf_robust_kernel;  // "none" | "huber" | "cauchy" | "dcs"
  double tdf_huber_delta;         // Huber threshold [sigma units]
  double tdf_dcs_phi0;            // DCS Phi0 [chi^2 units]
  int tdf_num_threads;            // OpenMP threads for the factor

  // GNC robust scan-to-map weighting.
  // When enabled, the scan-to-map constraint uses a Geman-McClure cost minimized by
  // Graduated Non-Convexity so outlier-dominated frames (dynamic objects absent from the
  // prior map) are progressively down-weighted instead of biasing the pose estimate.
  bool enable_gnc;
  double gnc_noise_bound;   // outlier noise bound c^2 (squared residual scale)
  double gnc_mu_init;       // initial control parameter (near-convex surrogate)
  double gnc_mu_decay;      // geometric annealing factor toward mu = 1

  // Scan-to-scan / keyframe params
  int full_connection_window_size;
  int max_num_keyframes;
  std::string keyframe_update_strategy;  // "OVERLAP" | "DISPLACEMENT"
  double keyframe_min_overlap;
  double keyframe_max_overlap;
  double keyframe_delta_trans;
  double keyframe_delta_rot;
  double occupancy_grid_resolution;

  // IMU-rate odometry output
  bool enable_imu_rate_odom;

#ifdef TDFLOC_USE_KISS_MATCHER
  // KISS-Matcher global relocalization
  bool enable_kiss_matcher;
  double kiss_matcher_voxel_size;
  bool kiss_matcher_use_quatro;
  int kiss_matcher_min_inliers;
  // Graph-theoretic / solver noise bounds: final_bound = voxel_size * gain (clamped to 1.0m).
  // Larger gains loosen ROBIN pruning and the final translation-inlier test -> more inliers.
  // Constraint enforced by KISS-Matcher: robin_gain >= solver_gain.
  double kiss_matcher_robin_noise_bound_gain;
  double kiss_matcher_solver_noise_bound_gain;
  // Number of recent sliding-window frames accumulated into the source scan for relocalization.
  int kiss_matcher_num_accum_frames;
  // FPFH ratio test. In feature-poor / repetitive scenes (e.g. wide halls) the ratio test
  // rejects almost every correspondence; disabling it can recover initial matches.
  bool kiss_matcher_use_ratio_test;
  // Z crop applied to the source scan (current IMU frame) before matching.
  bool kiss_matcher_scan_z_filter_enable;
  double kiss_matcher_scan_z_min;
  double kiss_matcher_scan_z_max;
  // Z crop applied to the prior-map target (map frame) before matching.
  bool kiss_matcher_map_z_filter_enable;
  double kiss_matcher_map_z_min;
  double kiss_matcher_map_z_max;
  // XY crop of the prior map around the last manual 2D pose (local matching).
  bool kiss_matcher_map_crop_enable;
  double kiss_matcher_map_crop_radius;
#endif
};

/**
 * @brief CPU-based tightly coupled LiDAR-IMU localization on a prior map (TDF-Loc CPU)
 *
 * Tightly coupled CPU TDF-Loc with live factors in the fixed-lag smoother (no local LM, no
 * frozen Between/Prior factors). Per frame the smoother jointly optimizes:
 *   - IMU preintegration (base OdometryEstimationIMU)
 *   - scan-to-scan: live binary IntegratedVGICPFactor between consecutive frames
 *     (full_connection_window_size frames back)
 *   - scan-to-map:  live unary IntegratedVGICPFactor to the prior map at identity
 *   - (KISS-Matcher global relocalization triggers a smoother reset to recover from big offsets)
 *
 * Off-map / environment change: scan-to-map correspondence count drops -> its information
 * naturally drops -> odometry (IMU + scan-to-scan) carries until the map matches again.
 *
 * @ref Koide et al., ICRA2024
 */
class LocalizationEstimationCPU : public OdometryEstimationCPU {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  LocalizationEstimationCPU(const LocalizationEstimationCPUParams& params = LocalizationEstimationCPUParams());
  virtual ~LocalizationEstimationCPU() override;

  bool load_prior_map(const std::string& map_path);
  // Loads the relocalization map: builds the Nav Goal scan-to-map GICP voxelmaps and
  // (if KISS-Matcher is enabled) the KISS-Matcher target points.
  bool load_reloc_map(const std::string& map_path);
  void set_initial_pose(const Eigen::Isometry3d& T_map_imu);
  bool has_map() const { return !prior_map_voxelmaps_.empty(); }
  bool is_localized() const { return localized_; }

  // REMOVED: insert_imu override (use tdfloc_ext imu_prediction module instead)
  // virtual void insert_imu(const double stamp, const Eigen::Vector3d& linear_acc, const Eigen::Vector3d& angular_vel) override;

protected:
  // Build per-frame voxelmaps (for binary scan-to-scan factors).
  virtual void create_frame(EstimationFrame::Ptr& frame) override;

  virtual gtsam::NonlinearFactorGraph create_factors(
    const int current,
    const std::shared_ptr<gtsam::ImuFactor>& imu_factor,
    gtsam::Values& new_values) override;

  // Keyframe management (overlap / displacement).
  virtual void update_frames(const int current, const gtsam::NonlinearFactorGraph& new_factors) override;

  virtual void update_smoother(
    const gtsam::NonlinearFactorGraph& new_factors,
    const gtsam::Values& new_values,
    const std::map<std::uint64_t, double>& new_stamp,
    int update_count = 0) override;

  void update_keyframes_overlap(int current);
  void update_keyframes_displacement(int current);

  // Build a unary scan-to-map VGICP factor against the prior map. Returns a GNC robust
  // factor when enable_gnc_ is set, otherwise a plain IntegratedVGICPFactor.
  std::shared_ptr<gtsam::NonlinearFactor> make_scan_to_map_factor(
    const gtsam::Key key,
    const std::shared_ptr<const gtsam_points::GaussianVoxelMap>& map_voxelmap,
    const std::shared_ptr<const gtsam_points::PointCloud>& source) const;

  // Adds the scan-to-map factors selected by enable_scan_to_map / scan_to_map for frames[index]
  // (VGICP, then point-to-TDF) to `graph`.
  void add_scan_to_map_factors(gtsam::NonlinearFactorGraph& graph, int index) const;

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

  // Scan-to-scan / keyframe params — copied to members because the base
  // OdometryEstimationCPU slices params down to OdometryEstimationCPUParams (this->params is NOT
  // a LocalizationEstimationCPUParams).
  int full_connection_window_size_;
  int max_num_keyframes_;
  std::string keyframe_update_strategy_;
  double keyframe_min_overlap_;
  double keyframe_max_overlap_;
  double keyframe_delta_trans_;
  double keyframe_delta_rot_;


  // Scan-to-scan keyframes
  std::vector<EstimationFrame::ConstPtr> keyframes_;

  // State
  bool localized_;
  Eigen::Isometry3d init_T_map_imu_;
  Eigen::Matrix3d gravity_aligned_rotation_;  // roll/pitch from initial gravity alignment

  // Relocalization (from RViz /initialpose or KISS-Matcher)
  std::atomic<bool> needs_relocalize_;
  std::mutex relocalize_mutex_;
  Eigen::Isometry3d pending_relocalize_pose_;
  bool relocalize_is_3d_;       // true: use full 6DOF (KISS-Matcher), false: x,y,yaw only (RViz 2D)
  bool needs_smoother_reset_;   // Flag to skip base class update_smoother after reset

  // RViz "2D Nav Goal": move pose to the clicked location and refine via scan-to-map VGICP.
  std::atomic<bool> needs_nav_goal_register_{false};
  Eigen::Isometry3d nav_goal_pose_;  // guarded by relocalize_mutex_

  // Point-to-TDF scan-to-map (CPU TDFPriorMap backend)
  TDFPriorMap::Params tdf_map_params_;
  IntegratedPointToTDFFactor::Params tdf_factor_params_;
  TDFPriorMap::ConstPtr tdf_map_;

  // Map Data (CPU-only)
  std::shared_ptr<gtsam_points::PointCloudCPU> prior_map_points_;
  std::vector<std::shared_ptr<gtsam_points::GaussianVoxelMapCPU>> prior_map_voxelmaps_;
  // Relocalization-map voxelmaps for the Nav Goal scan-to-map GICP (separate from tracking).
  std::vector<std::shared_ptr<gtsam_points::GaussianVoxelMapCPU>> reloc_map_voxelmaps_;

  // For viewer visualization
  std::vector<Eigen::Vector4d> prior_map_points_cpu_;
  bool prior_map_published_;

  // IMU-rate forward prediction (REMOVED - use tdfloc_ext imu_prediction module instead)

#ifdef TDFLOC_USE_KISS_MATCHER
  // KISS-Matcher global relocalization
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
  // Center of the local map crop, taken from the last manual 2D pose (map frame XY).
  std::atomic<bool> kiss_matcher_prior_valid_{false};
  std::atomic<double> kiss_matcher_prior_cx_{0.0};
  std::atomic<double> kiss_matcher_prior_cy_{0.0};
  std::atomic<bool> needs_global_relocalize_;
  std::mutex kiss_matcher_mutex_;
  std::unique_ptr<kiss_matcher::KISSMatcher> kiss_matcher_;
  std::vector<Eigen::Vector3f> prior_map_points_3f_;
  // Cached z-filtered + XY-cropped copy of the prior-map target; rebuilt only when the crop changes.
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
