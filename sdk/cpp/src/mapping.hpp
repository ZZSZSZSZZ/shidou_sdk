#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "shidou/spec/messages.hpp"
#include "shidou_sdk/json.hpp"

namespace shidou::sdk::mapping {

inline constexpr std::uint32_t kGroupWholeBody = 31;
inline constexpr std::uint32_t kGroupLeftArm = 1;
inline constexpr std::uint32_t kGroupRightArm = 2;
inline constexpr std::uint32_t kGroupDualArm = 3;
inline constexpr std::uint32_t kGroupGrippers = 4;
inline constexpr std::uint32_t kGroupLift = 8;
inline constexpr std::uint32_t kGroupChassis = 16;

std::uint64_t monotonic_now_ns();
std::uint32_t group_mask_from_name(const std::string& name);
std::string group_name_from_mask(std::uint32_t mask);
std::vector<std::string> group_names_from_mask(std::uint32_t mask);
std::vector<std::string> joint_names_for_group(const std::string& group);
std::int32_t control_mode_value(const std::string& mode);
std::int32_t control_mode_value(const Json& value);

shidou::v1::SystemMode parse_system_mode(const Json& payload);
shidou::v1::SystemHealth parse_system_health(const Json& payload);
shidou::v1::SystemHealth derive_system_health(shidou::v1::SystemMode mode, bool estop_latched,
                                              bool motion_enabled);
std::string system_mode_name(shidou::v1::SystemMode mode);

Json snapshot_payload(const Json& payload);
shidou::v1::MotionSummary motion_summary_from_payload(const Json& payload, const Json* hello = nullptr,
                                                      const Json* event = nullptr);
shidou::v1::RobotGlobalState global_state_from_payload(const Json& payload, const Json* hello = nullptr,
                                                       const Json* event = nullptr);
shidou::v1::ActuatorFeedback actuator_feedback_from_payload(const Json& payload,
                                                            const Json* hello = nullptr,
                                                            const Json* event = nullptr);
shidou::v1::NavPoseState nav_pose_from_payload(const Json& payload, const Json* hello = nullptr,
                                               const Json* event = nullptr);

Json joint_angle_target_to_json(const shidou::v1::JointAngleTarget& target, std::uint64_t sequence,
                                std::uint64_t sender_mono_ns);
Json cartesian_target_to_json(const shidou::v1::CartesianTarget& target, std::uint64_t sequence,
                              std::uint64_t sender_mono_ns);
Json move_preset_to_json(const shidou::v1::MovePresetRequest& request);
Json set_gripper_to_json(const shidou::v1::SetGripperRequest& request);
Json set_chassis_vel_to_json(const shidou::v1::SetChassisVelRequest& request);
Json cartesian_move_single_to_json(const shidou::v1::CartesianMoveSingleRequest& request);
Json cartesian_move_multi_to_json(const shidou::v1::CartesianMoveMultiRequest& request);

}  // namespace shidou::sdk::mapping
