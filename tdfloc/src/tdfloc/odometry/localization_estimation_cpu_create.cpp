#include <tdfloc/odometry/localization_estimation_cpu.hpp>

extern "C" tdfloc::OdometryEstimationBase* create_odometry_estimation_module() {
  tdfloc::LocalizationEstimationCPUParams params;
  return new tdfloc::LocalizationEstimationCPU(params);
}
