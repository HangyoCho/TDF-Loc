#include <tdfloc/odometry/localization_estimation_gpu.hpp>

extern "C" tdfloc::OdometryEstimationBase* create_odometry_estimation_module() {
  tdfloc::LocalizationEstimationGPUParams params;
  return new tdfloc::LocalizationEstimationGPU(params);
}
