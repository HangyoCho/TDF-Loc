#include <tdfloc/mapping/sub_mapping_passthrough.hpp>

extern "C" tdfloc::SubMappingBase* create_sub_mapping_module() {
  tdfloc::SubMappingPassthroughParams params;
  return new tdfloc::SubMappingPassthrough(params);
}
