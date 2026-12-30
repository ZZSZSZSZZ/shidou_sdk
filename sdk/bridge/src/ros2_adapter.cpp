#include "adapter_internal.hpp"

#if !SHIDOU_BRIDGE_WITH_ROS2
namespace shidou::bridge {

// Default build has no ROS 2 toolchain; the real adapter seam is unavailable.
std::unique_ptr<IBridgeAdapter> make_real_ros2_adapter() { return nullptr; }

}  // namespace shidou::bridge
#endif
