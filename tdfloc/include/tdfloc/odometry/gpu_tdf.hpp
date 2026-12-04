// SPDX-License-Identifier: MIT
//
// GpuTDF: GPU-resident copy of the prior-map truncated distance field (TDFPriorMap).
//
// The field is built once on the CPU (TDFPriorMap) and uploaded as a float grid. Per frame the
// point-to-TDF factor queries Phi / grad(Phi) for all scan points at the current pose on the GPU
// (trilinear interpolation, float32); the 6x6 system is accumulated on the CPU.
// Plain C++ header (no CUDA syntax). Implementation: gpu_tdf.cu (BUILD_WITH_CUDA=ON) or
// gpu_tdf_stub.cpp (CPU-only builds; aborts if called).

#pragma once

#include <memory>
#include <vector>
#include <Eigen/Core>

namespace tdfloc {

class TDFPriorMap;

class GpuTDF {
public:
  using Ptr = std::shared_ptr<GpuTDF>;
  using ConstPtr = std::shared_ptr<const GpuTDF>;

  /// Upload a CPU grid TDF (dims / origin / resolution + per-cell truncated distance) to the GPU.
  GpuTDF(const Eigen::Vector3i& dims, const Eigen::Vector3d& origin, double resolution, double truncation, const std::vector<float>& host_tdf);
  ~GpuTDF();

  GpuTDF(const GpuTDF&) = delete;
  GpuTDF& operator=(const GpuTDF&) = delete;

  /// Upload the grid of a CPU TDFPriorMap.
  static Ptr from_cpu(const TDFPriorMap& cpu);

  /// Query Phi / grad(Phi) at q_i = R * p_i + t. Outputs are resized to pts.size().
  /// phi[i] is in meters; grad[i] is 0 where the field is saturated or outside the grid.
  /// Not thread-safe (reuses device scratch buffers); factors are linearized sequentially.
  void query(
    const std::vector<Eigen::Vector3d>& pts,
    const Eigen::Matrix3d& R,
    const Eigen::Vector3d& t,
    std::vector<float>& phi,
    std::vector<Eigen::Vector3f>& grad) const;

  double truncation() const { return mu_t_; }
  double resolution() const { return res_; }

private:
  void* d_grid_ = nullptr;           // float* on the device (opaque to non-CUDA translation units)
  int dx_ = 0, dy_ = 0, dz_ = 0;     // grid dims
  double ox_ = 0, oy_ = 0, oz_ = 0;  // grid origin
  double res_ = 0.2, inv_res_ = 5.0, mu_t_ = 1.0;

  // Device scratch for the query batch, grown on demand.
  mutable void* d_pts_ = nullptr;
  mutable void* d_phi_ = nullptr;
  mutable void* d_grad_ = nullptr;
  mutable size_t capacity_ = 0;
};

}  // namespace tdfloc
