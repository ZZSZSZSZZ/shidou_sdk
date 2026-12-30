#include "adapter_internal.hpp"

#if !SHIDOU_BRIDGE_WITH_ZENOH_C
namespace shidou::bridge {

// Default build has no zenoh-c toolchain; the real adapter seam is unavailable.
std::unique_ptr<IBridgeAdapter> make_real_zenoh_adapter() { return nullptr; }

}  // namespace shidou::bridge
#endif
