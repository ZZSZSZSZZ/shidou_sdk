#pragma once

#include <memory>

#include "shidou_bridge/bridge.hpp"

namespace shidou::bridge {

// Concrete adapter constructors used by create_adapter().
std::unique_ptr<IBridgeAdapter> make_ros2_adapter();
std::unique_ptr<IBridgeAdapter> make_zenoh_ext_adapter();

// Real transport seam. When SHIDOU_BRIDGE_WITH_ROS2 is enabled the build
// compiles src/ros2_real.cpp, which must define make_real_ros2_adapter(); the
// same applies to src/zenoh_real.cpp and make_real_zenoh_adapter() under
// SHIDOU_BRIDGE_WITH_ZENOH_C. The default build returns nullptr and the
// adapters report a build error when a real backend is selected.
std::unique_ptr<IBridgeAdapter> make_real_ros2_adapter();
std::unique_ptr<IBridgeAdapter> make_real_zenoh_adapter();

}  // namespace shidou::bridge
