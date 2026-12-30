#pragma once

#include <optional>
#include <string>

#include "shidou/spec/messages.hpp"
#include "shidou_bridge/bridge.hpp"

namespace shidou::bridge::codec {

// External wire style. The simulator transports exchange JSON documents shaped
// like the corresponding ROS 2 messages or external Zenoh JSON encoding.
enum class Style {
  Ros2,
  ZenohExt,
};

struct ChassisCommand {
  double vx = 0.0;
  double wz = 0.0;
};

std::string system_mode_name(shidou::v1::SystemMode mode);
std::string system_health_name(shidou::v1::SystemHealth health);

// Telemetry payloads published by adapters.
sdk::Json joint_state_payload(Style style, const JointStateSnapshot& state,
                              const std::string& sn);
sdk::Json odom_payload(Style style, const OdomSnapshot& odom, const std::string& sn);
sdk::Json tf_payload(Style style, const OdomSnapshot& odom, const std::string& sn);
sdk::Json lidar_payload(Style style, const sdk::Json& raw, const std::string& sn);
sdk::Json system_state_payload(Style style, const SystemStateSnapshot& state);
sdk::Json action_payload(Style style, const ActionUpdate& update, const std::string& sn);

// Command payload parsers. They throw AdapterError with a stable code on
// malformed or unsupported input.
shidou::v1::JointAngleTarget parse_joint_target(const std::string& group,
                                                const sdk::Json& payload, Style style);
shidou::v1::CartesianTarget parse_cartesian_target(const std::string& group,
                                                   const sdk::Json& payload, Style style);
ChassisCommand parse_twist(const sdk::Json& payload);
shidou::v1::CartesianMoveMultiRequest parse_follow_goal(const sdk::Json& goal, Style style);

}  // namespace shidou::bridge::codec
