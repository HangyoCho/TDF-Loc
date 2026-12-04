#include <tdfloc/odometry/odometry_estimation_gpu.hpp>

extern "C" tdfloc::OdometryEstimationBase* create_odometry_estimation_module() {
  tdfloc::OdometryEstimationGPUParams params;
  return new tdfloc::OdometryEstimationGPU(params);
}