#include <tdfloc/preprocess/callbacks.hpp>

namespace tdfloc {
CallbackSlot<void(const RawPoints::ConstPtr& points)> PreprocessCallbacks::on_raw_points_received;
}  // namespace tdfloc