#include <tdfloc/mapping/global_mapping.hpp>

extern "C" tdfloc::GlobalMappingBase* create_global_mapping_module() {
  tdfloc::GlobalMappingParams params;
  return new tdfloc::GlobalMapping(params);
}
