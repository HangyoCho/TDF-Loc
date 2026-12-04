// SPDX-License-Identifier: MIT
//
// Truncated distance field (TDF) of the static prior map, used by the point-to-TDF scan-to-map
// factor (integrated_point_to_tdf_factor.hpp). Header-only.

#pragma once

#include <cmath>
#include <memory>
#include <vector>
#include <algorithm>
#include <Eigen/Core>
#include <spdlog/spdlog.h>

// OpenMP pragmas only when compiling with OpenMP: gpu_tdf.cu also includes this header, and
// nvcc's host pass is not given -fopenmp (it only needs the accessors, not the constructor).
#ifdef _OPENMP
#define TDFLOC_TDF_OMP(directive) _Pragma(#directive)
#else
#define TDFLOC_TDF_OMP(directive)
#endif

namespace tdfloc {

// Felzenszwalb-Huttenlocher exact 1D squared-distance transform: d[q] = min_q'((q-q')^2 + f[q']).
// f, d hold squared distances; v (parabola sites) and z (envelope boundaries) are caller scratch of
// length >= n and n+1. Linear time. Composed over x/y/z it gives the exact 3D squared EDT.
static inline void tdf_edt_1d(const double* f, double* d, int n, int* v, double* z) {
  const double BIG = 1e20;
  int k = 0;
  v[0] = 0;
  z[0] = -BIG;
  z[1] = BIG;
  for (int q = 1; q < n; q++) {
    double s = ((f[q] + static_cast<double>(q) * q) - (f[v[k]] + static_cast<double>(v[k]) * v[k])) / (2.0 * q - 2.0 * v[k]);
    while (s <= z[k]) {
      k--;
      s = ((f[q] + static_cast<double>(q) * q) - (f[v[k]] + static_cast<double>(v[k]) * v[k])) / (2.0 * q - 2.0 * v[k]);
    }
    k++;
    v[k] = q;
    z[k] = s;
    z[k + 1] = BIG;
  }
  k = 0;
  for (int q = 0; q < n; q++) {
    while (z[k + 1] < q) k++;
    const double dq = static_cast<double>(q) - v[k];
    d[q] = dq * dq + f[v[k]];
  }
}

/**
 * @brief Dense-grid truncated distance field Phi(x) of the static prior map.
 *
 * Phi >= 0, Phi ~ 0 on mapped surfaces, growing to the truncation mu_t in free space. Beyond
 * mu_t the field is saturated and its gradient is 0 (a point there exerts no pull).
 *
 * Built ONCE from the prior cloud: points are rasterized into a voxel grid over the map AABB
 * (padded by mu_t + one voxel), an exact Euclidean distance transform (Felzenszwalb-Huttenlocher,
 * three separable 1D passes, linear in the number of cells) gives the per-cell distance to the
 * nearest occupied cell, which is then truncated at mu_t. Queries use trilinear interpolation,
 * giving a C0 field with an analytic gradient from the interpolation weights (O(1) lookup).
 *
 * Unsigned: a pose-less prior .pcd has no inside/outside information.
 */
class TDFPriorMap {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  using Ptr = std::shared_ptr<TDFPriorMap>;
  using ConstPtr = std::shared_ptr<const TDFPriorMap>;

  struct Params {
    double truncation = 1.0;  ///< mu_t [m]: distances are clamped to this; beyond it grad = 0.
    double resolution = 0.2;  ///< [m] voxel size of the grid.
  };

  /// @param points  Prior-map points in the map frame (homogeneous, w = 1).
  TDFPriorMap(const std::vector<Eigen::Vector4d>& points, const Params& params) : mu_t_(params.truncation), res_(params.resolution) {
    if (points.empty()) {
      spdlog::warn("[TDF-Loc][TDF] prior cloud is empty; TDF queries saturate to mu_t={}", mu_t_);
      dims_.setZero();
      return;
    }
    inv_res_ = 1.0 / res_;

    Eigen::Vector3d lo = points[0].head<3>(), hi = points[0].head<3>();
    for (const auto& p : points) {
      lo = lo.cwiseMin(p.head<3>());
      hi = hi.cwiseMax(p.head<3>());
    }
    const double pad = mu_t_ + res_;
    origin_ = lo - Eigen::Vector3d::Constant(pad);
    const Eigen::Vector3d extent = (hi + Eigen::Vector3d::Constant(pad)) - origin_;
    dims_ = (extent * inv_res_).array().ceil().cast<int>() + 1;

    const long ncells = static_cast<long>(dims_.x()) * dims_.y() * dims_.z();
    spdlog::info(
      "[TDF-Loc][TDF] building grid TDF (res={:.3f}m, mu_t={:.3f}m) dims=[{},{},{}] = {} cells from {} points",
      res_,
      mu_t_,
      dims_.x(),
      dims_.y(),
      dims_.z(),
      ncells,
      points.size());

    // Rasterize: 0 at occupied cells, BIG elsewhere; squared EDT in grid units; then sqrt * res and
    // truncate. Same result as a per-cell nearest-neighbor search, but linear time.
    const float BIG = 1e18f;
    tdf_.assign(ncells, BIG);
    for (const auto& p : points) {
      const Eigen::Vector3d gg = (p.head<3>() - origin_) * inv_res_;
      const int i = static_cast<int>(std::lround(gg.x()));
      const int j = static_cast<int>(std::lround(gg.y()));
      const int k = static_cast<int>(std::lround(gg.z()));
      if (i < 0 || j < 0 || k < 0 || i >= dims_.x() || j >= dims_.y() || k >= dims_.z()) continue;
      tdf_[(static_cast<long>(k) * dims_.y() + j) * dims_.x() + i] = 0.0f;
    }
    const int dx = dims_.x(), dy = dims_.y(), dz = dims_.z();
    const int dmax = std::max(dx, std::max(dy, dz));
    TDFLOC_TDF_OMP(omp parallel)
    {
      std::vector<double> f(dmax), d(dmax), z(dmax + 1);
      std::vector<int> v(dmax);
      TDFLOC_TDF_OMP(omp for collapse(2) schedule(guided))
      for (int k = 0; k < dz; k++)
        for (int j = 0; j < dy; j++) {
          const long base = (static_cast<long>(k) * dy + j) * dx;
          for (int i = 0; i < dx; i++) f[i] = tdf_[base + i];
          tdf_edt_1d(f.data(), d.data(), dx, v.data(), z.data());
          for (int i = 0; i < dx; i++) tdf_[base + i] = static_cast<float>(d[i]);
        }
      TDFLOC_TDF_OMP(omp for collapse(2) schedule(guided))
      for (int k = 0; k < dz; k++)
        for (int i = 0; i < dx; i++) {
          for (int j = 0; j < dy; j++) f[j] = tdf_[(static_cast<long>(k) * dy + j) * dx + i];
          tdf_edt_1d(f.data(), d.data(), dy, v.data(), z.data());
          for (int j = 0; j < dy; j++) tdf_[(static_cast<long>(k) * dy + j) * dx + i] = static_cast<float>(d[j]);
        }
      TDFLOC_TDF_OMP(omp for collapse(2) schedule(guided))
      for (int j = 0; j < dy; j++)
        for (int i = 0; i < dx; i++) {
          for (int k = 0; k < dz; k++) f[k] = tdf_[(static_cast<long>(k) * dy + j) * dx + i];
          tdf_edt_1d(f.data(), d.data(), dz, v.data(), z.data());
          for (int k = 0; k < dz; k++) tdf_[(static_cast<long>(k) * dy + j) * dx + i] = static_cast<float>(d[k]);
        }
    }
    TDFLOC_TDF_OMP(omp parallel for schedule(static))
    for (long c = 0; c < ncells; c++) {
      const double dist = std::sqrt(static_cast<double>(tdf_[c])) * res_;
      tdf_[c] = static_cast<float>(std::min(dist, mu_t_));
    }
    spdlog::info("[TDF-Loc][TDF] grid TDF ready ({} cells, {:.1f} MB)", ncells, ncells * 4.0 / 1e6);
  }

  /// @brief Phi and grad(Phi) in one trilinear lookup. Returns Phi(x); writes grad(Phi)(x) to *grad if set.
  double phi_and_grad(const Eigen::Vector3d& x, Eigen::Vector3d* grad) const {
    if (grad) grad->setZero();
    if (tdf_.empty()) return mu_t_;

    const Eigen::Vector3d g = (x - origin_) * inv_res_;
    const Eigen::Vector3i i0 = g.array().floor().cast<int>();
    if ((i0.array() < 0).any() || (i0.array() >= (dims_.array() - 1)).any()) return mu_t_;

    const double xd = g.x() - i0.x(), yd = g.y() - i0.y(), zd = g.z() - i0.z();
    const int i = i0.x(), j = i0.y(), k = i0.z();
    const double c000 = at(i, j, k), c100 = at(i + 1, j, k);
    const double c010 = at(i, j + 1, k), c110 = at(i + 1, j + 1, k);
    const double c001 = at(i, j, k + 1), c101 = at(i + 1, j, k + 1);
    const double c011 = at(i, j + 1, k + 1), c111 = at(i + 1, j + 1, k + 1);

    const double c00 = c000 * (1 - xd) + c100 * xd;
    const double c01 = c001 * (1 - xd) + c101 * xd;
    const double c10 = c010 * (1 - xd) + c110 * xd;
    const double c11 = c011 * (1 - xd) + c111 * xd;
    const double c0 = c00 * (1 - yd) + c10 * yd;
    const double c1 = c01 * (1 - yd) + c11 * yd;
    const double phi = c0 * (1 - zd) + c1 * zd;

    if (grad) {
      const double dphi_dx = (1 - yd) * (1 - zd) * (c100 - c000) + yd * (1 - zd) * (c110 - c010) + (1 - yd) * zd * (c101 - c001) + yd * zd * (c111 - c011);
      const double dphi_dy = (1 - xd) * (1 - zd) * (c010 - c000) + xd * (1 - zd) * (c110 - c100) + (1 - xd) * zd * (c011 - c001) + xd * zd * (c111 - c101);
      const double dphi_dz = (1 - xd) * (1 - yd) * (c001 - c000) + xd * (1 - yd) * (c101 - c100) + (1 - xd) * yd * (c011 - c010) + xd * yd * (c111 - c110);
      *grad = Eigen::Vector3d(dphi_dx, dphi_dy, dphi_dz) * inv_res_;
    }
    return phi;
  }

  double phi(const Eigen::Vector3d& x) const { return phi_and_grad(x, nullptr); }

  double truncation() const { return mu_t_; }
  double resolution() const { return res_; }
  size_t size() const { return static_cast<size_t>(dims_.x()) * dims_.y() * dims_.z(); }

  // Grid accessors (used to upload the field to a GpuTDF).
  const std::vector<float>& grid() const { return tdf_; }
  const Eigen::Vector3i& grid_dims() const { return dims_; }
  const Eigen::Vector3d& grid_origin() const { return origin_; }

private:
  float at(int i, int j, int k) const { return tdf_[(static_cast<long>(k) * dims_.y() + j) * dims_.x() + i]; }

  double mu_t_;
  double res_;
  double inv_res_ = 1.0;
  Eigen::Vector3d origin_ = Eigen::Vector3d::Zero();
  Eigen::Vector3i dims_ = Eigen::Vector3i::Zero();
  std::vector<float> tdf_;
};

}  // namespace tdfloc
