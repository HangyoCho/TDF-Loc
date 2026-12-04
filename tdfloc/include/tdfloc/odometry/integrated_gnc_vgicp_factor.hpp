// SPDX-License-Identifier: MIT
// Copyright (c) 2024

#pragma once

#include <gtsam_points/factors/integrated_vgicp_factor.hpp>

namespace tdfloc {

/**
 * @brief Per-correspondence GNC (Graduated Non-Convexity) robust scan-to-map VGICP factor.
 *
 * On a prior map the live scan often contains points that are not in the map: other agents
 * (opponent cars), pedestrians, recently moved objects. A plain VGICP scan-to-map factor is a
 * least-squares cost and is biased by such outliers, pulling the pose toward dynamic geometry.
 *
 * This is a thin wrapper that enables the Geman-McClure per-correspondence robust weighting
 * built into gtsam_points::IntegratedVGICPFactor_: every correspondence gets its own weight
 *   w_i(mu) = ( mu * c2 / (mu * c2 + e_i) )^2
 * (e_i = per-point Mahalanobis residual), so individual outlier points are down-weighted
 * instead of trusting/rejecting the whole frame. The control parameter mu starts large
 * (near-convex, behaves like plain LS) and is annealed toward 1 over successive linearizations
 * (Yang et al., RA-L 2020 / Black-Rangarajan duality) — no external scheduler required.
 *
 * Tunables (inherited from the base factor):
 *   set_gnc_noise_bound(c2), set_gnc_mu_init(mu0), set_gnc_mu_decay(decay).
 */
template <typename SourceFrame = gtsam_points::PointCloud>
class IntegratedGNCVGICPFactor_ : public gtsam_points::IntegratedVGICPFactor_<SourceFrame> {
public:
  using Base = gtsam_points::IntegratedVGICPFactor_<SourceFrame>;
  using shared_ptr = std::shared_ptr<IntegratedGNCVGICPFactor_>;

  IntegratedGNCVGICPFactor_(
    const gtsam::Pose3& fixed_target_pose,
    gtsam::Key source_key,
    const gtsam_points::GaussianVoxelMap::ConstPtr& target_voxels,
    const std::shared_ptr<const SourceFrame>& source)
  : Base(fixed_target_pose, source_key, target_voxels, source) {
    this->set_gnc(true);
  }

  ~IntegratedGNCVGICPFactor_() override = default;

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return gtsam::NonlinearFactor::shared_ptr(new IntegratedGNCVGICPFactor_(*this));
  }
};

using IntegratedGNCVGICPFactor = IntegratedGNCVGICPFactor_<>;

}  // namespace tdfloc
