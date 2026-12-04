#include <tdfloc/odometry/odometry_estimation_ct.hpp>

extern "C" tdfloc::OdometryEstimationBase* create_odometry_estimation_module() {
  tdfloc::OdometryEstimationCTParams params;
  return new tdfloc::OdometryEstimationCT(params);
}