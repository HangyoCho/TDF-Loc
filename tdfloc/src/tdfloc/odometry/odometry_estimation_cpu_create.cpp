#include <tdfloc/odometry/odometry_estimation_cpu.hpp>

extern "C" tdfloc::OdometryEstimationBase* create_odometry_estimation_module() {
  tdfloc::OdometryEstimationCPUParams params;
  return new tdfloc::OdometryEstimationCPU(params);
}