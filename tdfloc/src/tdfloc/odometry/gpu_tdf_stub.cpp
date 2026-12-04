// SPDX-License-Identifier: MIT
//
// CPU-only build stub for GpuTDF.
//
// The header-only point-to-TDF factor (integrated_point_to_tdf_factor.hpp) has a GPU backend that
// calls GpuTDF. In a BUILD_WITH_CUDA=OFF build gpu_tdf.cu is not compiled, so these definitions
// satisfy the linker. They are never reached: the GPU localization module is not built without
// CUDA, and LocalizationEstimationCPU always uses the CPU TDFPriorMap backend.

#include <tdfloc/odometry/gpu_tdf.hpp>

#include <cstdlib>
#include <spdlog/spdlog.h>

namespace tdfloc {

namespace {
[[noreturn]] void gpu_tdf_unavailable(const char* what) {
  spdlog::critical("[TDF-Loc][TDF] GpuTDF::{} called in a CPU-only build (BUILD_WITH_CUDA=OFF)", what);
  std::abort();
}
}  // namespace

GpuTDF::GpuTDF(const Eigen::Vector3i&, const Eigen::Vector3d&, double, double, const std::vector<float>&) {
  gpu_tdf_unavailable("GpuTDF");
}

GpuTDF::~GpuTDF() {}

GpuTDF::Ptr GpuTDF::from_cpu(const TDFPriorMap&) {
  gpu_tdf_unavailable("from_cpu");
}

void GpuTDF::query(const std::vector<Eigen::Vector3d>&, const Eigen::Matrix3d&, const Eigen::Vector3d&, std::vector<float>&, std::vector<Eigen::Vector3f>&)
  const {
  gpu_tdf_unavailable("query");
}

}  // namespace tdfloc
