#include <tdfloc/mapping/global_mapping_pose_graph.hpp>

extern "C" tdfloc::GlobalMappingBase* create_global_mapping_module() {
  tdfloc::GlobalMappingPoseGraphParams params;
  return new tdfloc::GlobalMappingPoseGraph(params);
}
