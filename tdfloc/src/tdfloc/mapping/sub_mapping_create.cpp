#include <tdfloc/mapping/sub_mapping.hpp>

extern "C" tdfloc::SubMappingBase* create_sub_mapping_module() {
  tdfloc::SubMappingParams params;
  return new tdfloc::SubMapping(params);
}
