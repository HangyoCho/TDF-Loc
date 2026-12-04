#pragma once

#include <map>
#include <tdfloc/util/callback_slot.hpp>
#include <tdfloc/odometry/estimation_frame.hpp>

#ifdef TDFLOC_USE_OPENCV
namespace cv {
class Mat;
}
#endif

namespace gtsam {
class Values;
class NonlinearFactorGraph;
}  // namespace gtsam

namespace gtsam_points {
class IncrementalFixedLagSmootherExt;
class IncrementalFixedLagSmootherExtWithFallback;
}  // namespace gtsam_points

namespace tdfloc {

/**
 * @brief IMU state initialization-related callbacks
 */
struct IMUStateInitializationCallbacks {
public:
  /**
   * @brief Initialization update callback
   * @param points         Input points
   * @param T_world_lidar  Estimated LiDAR pose w.r.t. the first frame
   */
  static CallbackSlot<void(const PreprocessedFrame::ConstPtr& points, const Eigen::Isometry3d& T_odom_lidar)> on_updated;

  /**
   * @brief IMU state initialization termination callback
   * @param estimated_frame  Estimated LiDAR-IMU state
   */
  static CallbackSlot<void(const EstimationFrame::ConstPtr& estimated_frame)> on_finished;
};

/**
 * @brief Runtime-tunable KISS-Matcher relocalization parameters (rqt_reconfigure / RViz panel).
 * @note  scan_z_* applies to the accumulated source scan (current IMU frame);
 *        map_z_* applies to the prior-map target (map frame). They are separate
 *        because the two clouds live in different frames.
 */
struct KissMatcherParams {
  double voxel_size = 0.5;
  int min_inliers = 5;
  bool use_quatro = false;
  bool enable = true;
  double robin_noise_bound_gain = 1.0;
  double solver_noise_bound_gain = 0.75;
  int num_accum_frames = 20;
  bool use_ratio_test = true;
  // Source-scan z crop (current IMU frame)
  bool scan_z_filter_enable = false;
  double scan_z_min = -1e3;
  double scan_z_max = 1e3;
  // Prior-map target z crop (map frame)
  bool map_z_filter_enable = false;
  double map_z_min = -1e3;
  double map_z_max = 1e3;
  // Prior-map XY crop around the last manual 2D pose (RViz 2D Pose Estimate).
  // Restricts global matching to a local region -> removes large-scale aliasing.
  bool map_crop_enable = false;
  double map_crop_radius = 15.0;
};

/**
 * @brief Odometry estimation-related callbacks
 *
 */
struct OdometryEstimationCallbacks {
#ifdef TDFLOC_USE_OPENCV
  /**
   * @brief Image input callback
   * @param stamp  Timestamp
   * @param image  Image
   */
  static CallbackSlot<void(const double stamp, const cv::Mat& image)> on_insert_image;
#endif

  /**
   * @brief IMU input callback
   * @param stamp        Timestamp
   * @param linear_acc   Linear acceleration
   * @param angular_vel  Angular velocity
   */
  static CallbackSlot<void(const double stamp, const Eigen::Vector3d& linear_acc, const Eigen::Vector3d& angular_vel)> on_insert_imu;

  /**
   * @brief PointCloud input callback
   * @param frame  Preprocessed point cloud frame
   */
  static CallbackSlot<void(const PreprocessedFrame::Ptr& frame)> on_insert_frame;

  /**
   * @brief New odometry estimation frame creation callback (Sensor state predicted with IMU forward integration)
   * @param frame  Odometry estimation frame (deskewed points and initial transformation estimate)
   */
  static CallbackSlot<void(const EstimationFrame::ConstPtr& frame)> on_new_frame;

  /**
   * @brief New odometry estimation frame update callback (Sensor state corrected with point cloud observation)
   * @param frame  Updated odometry estimation frame
   * @note  This is equivalent to `on_update_frames` with only the latest frame
   */
  static CallbackSlot<void(const EstimationFrame::ConstPtr& frame)> on_update_new_frame;

  /**
   * @brief Odometry estimation frames update callback
   * @param frames  Updated frames
   * @note  Sensor states will be updated in the odometry estimation thread
   *        Accessing them from another thread is not thread-safe
   */
  static CallbackSlot<void(const std::vector<EstimationFrame::ConstPtr>& frames)> on_update_frames;

  /**
   * @brief Odometry estimation keyframes update callback
   * @param keyframes  Updated keyframes
   * @note  Sensor states will be updated in the odometry estimation thread
   *        Accessing them from another thread is not thread-safe
   */
  static CallbackSlot<void(const std::vector<EstimationFrame::ConstPtr>& keyframes)> on_update_keyframes;

  /**
   * @brief Odometry estimation frame marginalization callback
   * @param marginalized_frames  Marginalized odometry frames
   */
  static CallbackSlot<void(const std::vector<EstimationFrame::ConstPtr>& marginalized_frames)> on_marginalized_frames;

  /**
   * @brief Odometry estimation keyframe marginalization callback
   * @param marginalized_keyframes  Marginalized odometry keyframes
   */
  static CallbackSlot<void(const std::vector<EstimationFrame::ConstPtr>& marginalized_keyframes)> on_marginalized_keyframes;

  /**
   * @brief Odometry estimation optimization callback (just before optimization)
   * @param smoother     FixedLagSmoother
   * @param new_factors  New factors to be inserted into the graph
   * @param new_values   New values to be inserted into the graph
   */
  static CallbackSlot<void(
    gtsam_points::IncrementalFixedLagSmootherExtWithFallback& smoother,
    gtsam::NonlinearFactorGraph& new_factors,
    gtsam::Values& new_values,
    std::map<std::uint64_t, double>& new_stamps)>
    on_smoother_update;

  /**
   * @brief Odometry estimation optimization callback (just after optimization)
   * @param smoother     FixedLagSmoother
   */
  static CallbackSlot<void(gtsam_points::IncrementalFixedLagSmootherExtWithFallback& smoother)> on_smoother_update_finish;

  /**
   * @brief Smoother corruption callback
   * @note  We should not forget that FixedLagSmoothers are in "gtsam_unstable" directory!!
   */
  static CallbackSlot<void(double)> on_smoother_corruption;

  /**
   * @brief Prior map loaded callback (for localization mode)
   * @param points  Prior map point cloud (CPU)
   */
  static CallbackSlot<void(const std::vector<Eigen::Vector4d>& points)> on_prior_map_loaded;

  /**
   * @brief Set initial pose callback (for localization mode, e.g. from RViz 2D Pose Estimate)
   * @param T_map_imu  Initial IMU pose in map frame
   */
  static CallbackSlot<void(const Eigen::Isometry3d& T_map_imu)> on_set_initial_pose;

  /**
   * @brief Called at IMU rate with forward-predicted pose (between LiDAR corrections)
   * @param stamp  IMU timestamp
   * @param T_world_imu  Predicted IMU pose in world frame
   * @param v_world_imu  Predicted IMU velocity in world frame
   * @param angular_vel_body  Bias-corrected angular velocity in body frame
   */
  static CallbackSlot<void(double stamp, const Eigen::Isometry3d& T_world_imu, const Eigen::Vector3d& v_world_imu, const Eigen::Vector3d& angular_vel_body)>
    on_imu_rate_pose;

  /**
   * @brief Global relocalization request (e.g. from RViz panel, KISS-Matcher)
   * @note  The localization module uses the latest scan to estimate pose against the prior map.
   */
  static CallbackSlot<void()> on_global_relocalize;

  /**
   * @brief Global relocalization seeded at a given pose (e.g. RViz "2D Nav Goal").
   * @note  Sets the local map-crop center to this pose and triggers KISS-Matcher there.
   */
  static CallbackSlot<void(const Eigen::Isometry3d& T_map_imu)> on_global_relocalize_seed;

  /**
   * @brief Fired when global relocalization succeeds (KISS-Matcher inliers above threshold).
   */
  static CallbackSlot<void()> on_global_relocalize_success;

  /**
   * @brief Runtime KISS-Matcher parameter update (from rqt_reconfigure / RViz panel).
   */
  static CallbackSlot<void(const KissMatcherParams&)> on_kiss_matcher_param_update;
};

}  // namespace tdfloc