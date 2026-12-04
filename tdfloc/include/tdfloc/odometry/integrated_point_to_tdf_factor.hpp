// SPDX-License-Identifier: MIT
//
// Robust point-to-TDF scan-to-map factor. Header-only; subclasses gtsam_points'
// IntegratedMatchingCostFactor (the gtsam_points submodule is not modified).

#pragma once

#include <cmath>
#include <memory>
#include <string>
#include <vector>
#include <iostream>
#include <algorithm>
#include <Eigen/Core>
#include <Eigen/Geometry>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/SO3.h>
#include <gtsam_points/types/point_cloud.hpp>
#include <gtsam_points/factors/integrated_matching_cost_factor.hpp>

#include <tdfloc/odometry/tdf_prior_map.hpp>
#include <tdfloc/odometry/gpu_tdf.hpp>

namespace tdfloc {

/// Robust kernel applied to the per-point TDF residuals.
enum class TDFRobustKernel { NONE, HUBER, CAUCHY, DCS };

/// @brief Parse "none" | "huber" | "cauchy" | "dcs". Returns false for anything else.
inline bool parse_tdf_robust_kernel(const std::string& name, TDFRobustKernel* kernel) {
  if (name == "none") {
    *kernel = TDFRobustKernel::NONE;
  } else if (name == "huber") {
    *kernel = TDFRobustKernel::HUBER;
  } else if (name == "cauchy") {
    *kernel = TDFRobustKernel::CAUCHY;
  } else if (name == "dcs") {
    *kernel = TDFRobustKernel::DCS;
  } else {
    return false;
  }
  return true;
}

/// @brief Parse the localization "scan_to_map" option: "tdf" | "vgicp" | "tdf+vgicp".
///        Returns false for anything else.
inline bool parse_scan_to_map_mode(const std::string& mode, bool* use_vgicp, bool* use_tdf) {
  if (mode == "tdf") {
    *use_vgicp = false;
    *use_tdf = true;
  } else if (mode == "vgicp") {
    *use_vgicp = true;
    *use_tdf = false;
  } else if (mode == "tdf+vgicp") {
    *use_vgicp = true;
    *use_tdf = true;
  } else {
    return false;
  }
  return true;
}

/**
 * @brief Robust point-to-TDF scan-to-map factor.
 *
 * Unary factor on the current frame pose T (the "target" is the fixed prior-map TDF at identity).
 *  Residual (per scan point):  e_i = Phi(T * p_i)
 *  Jacobian (1x6, GTSAM Pose3 [rot, trans] right perturbation, same convention as VGICP):
 *      J_i = grad(Phi)(q_i)^T [ -R hat(p_i), R ],  q_i = R p_i + t
 *  Cost: sum_i w(e_i) * Omega * e_i^2, Omega = 1 / sigma^2, w = robust kernel weight
 *  (iteratively reweighted; the weights are fixed per linearization).
 *
 * The pose information sum_i w Omega J_i^T J_i is naturally anisotropic: it is rank-deficient in
 * directions the map does not constrain (e.g. along a corridor), exactly like point-to-plane.
 *
 * Two evaluation backends: the CPU TDFPriorMap (OpenMP over points) or a GpuTDF (batched CUDA
 * query of Phi / grad(Phi); the 6x6 system is still accumulated on the CPU).
 */
class IntegratedPointToTDFFactor : public gtsam_points::IntegratedMatchingCostFactor {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  using shared_ptr = std::shared_ptr<IntegratedPointToTDFFactor>;

  struct Params {
    double sigma = 0.1;                               ///< residual std [m]; Omega = 1/sigma^2
    TDFRobustKernel robust = TDFRobustKernel::CAUCHY;  ///< robust kernel
    double huber_delta = 1.345;                       ///< Huber threshold k [sigma units]
    double cauchy_c = 2.3849;                         ///< Cauchy scale c [sigma units]; w = 1/(1+(r/c)^2)
    double dcs_phi0 = 1.0;                            ///< DCS Phi0 [chi^2 units]
    int num_threads = 4;                              ///< OpenMP threads (CPU backend)
  };

  /// CPU backend: query the TDFPriorMap.
  IntegratedPointToTDFFactor(
    gtsam::Key source_key,
    const std::shared_ptr<const gtsam_points::PointCloud>& source,
    const TDFPriorMap::ConstPtr& tdf,
    const Params& params)
  : gtsam_points::IntegratedMatchingCostFactor(gtsam::Pose3::Identity(), source_key),
    source_(source),
    tdf_(tdf),
    params_(params) {
    if (!source_ || source_->points == nullptr) {
      std::cerr << "error: IntegratedPointToTDFFactor needs a source frame with CPU points" << std::endl;
      abort();
    }
    if (!tdf_) {
      std::cerr << "error: IntegratedPointToTDFFactor needs a TDF prior map" << std::endl;
      abort();
    }
  }

  /// GPU backend: query a GpuTDF.
  IntegratedPointToTDFFactor(
    gtsam::Key source_key,
    const std::shared_ptr<const gtsam_points::PointCloud>& source,
    const GpuTDF::ConstPtr& gpu_tdf,
    const Params& params)
  : gtsam_points::IntegratedMatchingCostFactor(gtsam::Pose3::Identity(), source_key),
    source_(source),
    gpu_tdf_(gpu_tdf),
    params_(params) {
    if (!source_ || source_->points == nullptr) {
      std::cerr << "error: IntegratedPointToTDFFactor needs a source frame with CPU points" << std::endl;
      abort();
    }
    if (!gpu_tdf_) {
      std::cerr << "error: IntegratedPointToTDFFactor (GPU) needs a GpuTDF" << std::endl;
      abort();
    }
  }

  ~IntegratedPointToTDFFactor() override = default;

  gtsam::NonlinearFactor::shared_ptr clone() const override { return gtsam::NonlinearFactor::shared_ptr(new IntegratedPointToTDFFactor(*this)); }

  void print(const std::string& s = "", const gtsam::KeyFormatter& kf = gtsam::DefaultKeyFormatter) const override {
    std::cout << s << "IntegratedPointToTDFFactor(fixed-TDF, " << kf(this->keys()[0]) << ")\n"
              << "|source|=" << (source_ ? source_->size() : 0) << "pts, sigma=" << params_.sigma << ", backend=" << (gpu_tdf_ ? "gpu" : "cpu")
              << std::endl;
  }

  void update_correspondences(const Eigen::Isometry3d& delta) const override {
    const size_t n = source_->size();
    e_.resize(n);
    w_.resize(n);
    J_.resize(n);
    valid_.resize(n);
    const Eigen::Matrix3d R = delta.linear();

    if (gpu_tdf_) {  // GPU batch query
      cache_source_points();
      std::vector<float> phi;
      std::vector<Eigen::Vector3f> grad;
      gpu_tdf_->query(pts_, R, delta.translation(), phi, grad);
      for (size_t i = 0; i < n; i++) {
        const double e = phi[i];
        e_[i] = e;
        w_[i] = robust_weight(e);
        const Eigen::Vector3d g = grad[i].cast<double>();
        if (g.squaredNorm() < 1e-18) {
          valid_[i] = 0;
          J_[i].setZero();
          continue;
        }
        valid_[i] = 1;
        const Eigen::RowVector3d gR = g.transpose() * R;
        J_[i].block<1, 3>(0, 0) = -gR * gtsam::SO3::Hat(pts_[i]);
        J_[i].block<1, 3>(0, 3) = gR;
      }
      return;
    }

    const auto perpoint = [&](int i) {
      const Eigen::Vector3d p = source_->points[i].head<3>();
      const Eigen::Vector3d q = R * p + delta.translation();
      Eigen::Vector3d g;
      const double e = tdf_->phi_and_grad(q, &g);
      e_[i] = e;
      w_[i] = robust_weight(e);
      if (g.squaredNorm() < 1e-18) {
        valid_[i] = 0;
        J_[i].setZero();
        return;
      }
      valid_[i] = 1;
      const Eigen::RowVector3d gR = g.transpose() * R;
      J_[i].block<1, 3>(0, 0) = -gR * gtsam::SO3::Hat(p);
      J_[i].block<1, 3>(0, 3) = gR;
    };

#pragma omp parallel for num_threads(params_.num_threads) schedule(guided, 64)
    for (int i = 0; i < static_cast<int>(n); i++) {
      perpoint(i);
    }
  }

  double evaluate(
    const Eigen::Isometry3d& delta,
    Eigen::Matrix<double, 6, 6>* H_target = nullptr,
    Eigen::Matrix<double, 6, 6>* H_source = nullptr,
    Eigen::Matrix<double, 6, 6>* H_target_source = nullptr,
    Eigen::Matrix<double, 6, 1>* b_target = nullptr,
    Eigen::Matrix<double, 6, 1>* b_source = nullptr) const override {
    (void)H_target;
    (void)H_target_source;
    (void)b_target;

    const double sigma = std::max(params_.sigma, 1e-9);
    const double omega = 1.0 / (sigma * sigma);
    const size_t n = source_->size();

    if (H_source == nullptr) {  // error-only path (cost evaluation): recompute Phi, no cache
      double err = 0.0;
      if (gpu_tdf_) {
        cache_source_points();
        std::vector<float> phi;
        std::vector<Eigen::Vector3f> grad;
        gpu_tdf_->query(pts_, delta.linear(), delta.translation(), phi, grad);
        for (size_t i = 0; i < n; i++) {
          const double e = phi[i];
          err += robust_weight(e) * omega * e * e;
        }
        return err;
      }
      const Eigen::Matrix3d R = delta.linear();
#pragma omp parallel for num_threads(params_.num_threads) schedule(guided, 64) reduction(+ : err)
      for (int i = 0; i < static_cast<int>(n); i++) {
        const Eigen::Vector3d q = R * source_->points[i].head<3>() + delta.translation();
        const double e = tdf_->phi(q);
        err += robust_weight(e) * omega * e * e;
      }
      return err;
    }

    if (e_.size() != n) {
      update_correspondences(delta);
    }

    Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
    double err = 0.0;
    for (size_t i = 0; i < n; i++) {
      const double we = w_[i] * omega;
      err += we * e_[i] * e_[i];
      if (!valid_[i]) {
        continue;
      }
      H.noalias() += we * (J_[i].transpose() * J_[i]);
      b.noalias() += we * (J_[i].transpose() * e_[i]);
    }

    *H_source = H;
    *b_source = b;
    return err;
  }

  const std::shared_ptr<const gtsam_points::PointCloud>& get_source() const { return source_; }

private:
  // IRLS weight w(e) for the residual e [m]; r = |e| / sigma.
  double robust_weight(double e) const {
    const double sigma = std::max(params_.sigma, 1e-9);
    switch (params_.robust) {
      case TDFRobustKernel::NONE:
        return 1.0;
      case TDFRobustKernel::HUBER: {
        const double r = std::abs(e) / sigma, k = params_.huber_delta;
        return (r <= k) ? 1.0 : (k / r);
      }
      case TDFRobustKernel::CAUCHY: {
        // Cauchy / Lorentzian: falls off as ~1/r^2 (between Huber ~1/r and DCS ~1/r^4).
        const double rc = (std::abs(e) / sigma) / std::max(params_.cauchy_c, 1e-9);
        return 1.0 / (1.0 + rc * rc);
      }
      case TDFRobustKernel::DCS: {
        const double chi2 = (e * e) / (sigma * sigma), phi0 = params_.dcs_phi0;
        const double s = std::min(1.0, 2.0 * phi0 / (phi0 + chi2));
        return s * s;
      }
    }
    return 1.0;
  }

  // Source points as Vector3d for the GPU query (filled once; the source frame is immutable).
  void cache_source_points() const {
    const size_t n = source_->size();
    if (pts_.size() == n) {
      return;
    }
    pts_.resize(n);
    for (size_t i = 0; i < n; i++) {
      pts_[i] = source_->points[i].head<3>();
    }
  }

  std::shared_ptr<const gtsam_points::PointCloud> source_;
  TDFPriorMap::ConstPtr tdf_;  // CPU backend (exactly one of tdf_ / gpu_tdf_ is set)
  GpuTDF::ConstPtr gpu_tdf_;   // GPU backend
  Params params_;

  mutable std::vector<Eigen::Vector3d> pts_;  // cached source points (GPU backend)
  mutable std::vector<double> e_;
  mutable std::vector<double> w_;
  mutable std::vector<Eigen::Matrix<double, 1, 6>> J_;
  mutable std::vector<unsigned char> valid_;
};

}  // namespace tdfloc
