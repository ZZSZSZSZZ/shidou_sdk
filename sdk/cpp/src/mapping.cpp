#include "mapping.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <initializer_list>
#include <limits>

#include "shidou_sdk/client.hpp"
#include "shidou_sdk/errors.hpp"

namespace shidou::sdk::mapping {
namespace {

std::string trim_upper(const std::string& text) {
  std::size_t begin = 0;
  std::size_t end = text.size();
  while (begin < end && (text[begin] == ' ' || text[begin] == '\t' || text[begin] == '\r' ||
                         text[begin] == '\n')) {
    ++begin;
  }
  while (end > begin && (text[end - 1] == ' ' || text[end - 1] == '\t' || text[end - 1] == '\r' ||
                         text[end - 1] == '\n')) {
    --end;
  }
  std::string out = text.substr(begin, end - begin);
  for (char& ch : out) {
    if (ch >= 'a' && ch <= 'z') {
      ch = static_cast<char>(ch - 'a' + 'A');
    }
  }
  return out;
}

bool strip_prefix(std::string& value, const char* prefix) {
  std::string prefix_text(prefix);
  if (value.rfind(prefix_text, 0) == 0) {
    value.erase(0, prefix_text.size());
    return true;
  }
  return false;
}

bool read_number(const Json& object, const char* key, double& out) {
  if (!object.is_object() || !object.contains(key)) {
    return false;
  }
  const Json& value = object.at(key);
  if (!value.is_number()) {
    return false;
  }
  try {
    double number = value.as_double();
    if (!std::isfinite(number)) {
      return false;
    }
    out = number;
    return true;
  } catch (const std::exception&) {
    return false;
  }
}

bool read_int(const Json& object, const char* key, std::int64_t& out) {
  if (!object.is_object() || !object.contains(key)) {
    return false;
  }
  const Json& value = object.at(key);
  if (!value.is_number()) {
    return false;
  }
  try {
    out = value.as_int64();
    return true;
  } catch (const std::exception&) {
    return false;
  }
}

double number_or(const Json& object, const char* key, double fallback = 0.0) {
  double value = 0.0;
  return read_number(object, key, value) ? value : fallback;
}

std::int64_t int_or(const Json& object, const char* key, std::int64_t fallback = 0) {
  std::int64_t value = 0;
  return read_int(object, key, value) ? value : fallback;
}

std::uint64_t uint_or(const Json& object, const char* key, std::uint64_t fallback = 0) {
  std::int64_t value = 0;
  if (read_int(object, key, value)) {
    return value < 0 ? fallback : static_cast<std::uint64_t>(value);
  }
  double number = 0.0;
  if (read_number(object, key, number) && number >= 0.0) {
    return static_cast<std::uint64_t>(number);
  }
  return fallback;
}

std::string string_or(const Json& object, const char* key, const std::string& fallback = "") {
  if (!object.is_object() || !object.contains(key)) {
    return fallback;
  }
  const Json& value = object.at(key);
  return value.is_string() ? value.as_string() : fallback;
}

bool bool_or(const Json& object, const char* key, bool fallback = false) {
  if (!object.is_object() || !object.contains(key)) {
    return fallback;
  }
  const Json& value = object.at(key);
  if (value.is_bool()) {
    return value.as_bool();
  }
  if (value.is_number()) {
    return value.as_double() != 0.0;
  }
  return fallback;
}

std::uint64_t timestamp_ns(const Json& payload, const Json* event) {
  if (payload.is_object() && payload.contains("ts_mono_ns")) {
    return uint_or(payload, "ts_mono_ns", 0);
  }
  if (payload.is_object() && payload.contains("mono_time_ns")) {
    return uint_or(payload, "mono_time_ns", 0);
  }
  if (event != nullptr && event->is_object()) {
    if (event->contains("ts_mono_ns")) {
      return uint_or(*event, "ts_mono_ns", 0);
    }
    return uint_or(*event, "mono_time_ns", 0);
  }
  return 0;
}

const Json& as_object_or_empty(const Json& payload) {
  static const Json kEmptyObject = Json::object();
  return payload.is_object() ? payload : kEmptyObject;
}

shidou::v1::SystemMode parse_system_mode_value(const Json& value) {
  if (value.is_string()) {
    std::string key = trim_upper(value.as_string());
    strip_prefix(key, "SYSTEM_MODE_");
    if (key == "INIT") return shidou::v1::SystemMode::SYSTEM_MODE_INIT;
    if (key == "OPERATIONAL") return shidou::v1::SystemMode::SYSTEM_MODE_OPERATIONAL;
    if (key == "MAINTENANCE") return shidou::v1::SystemMode::SYSTEM_MODE_MAINTENANCE;
    if (key == "FAULT") return shidou::v1::SystemMode::SYSTEM_MODE_FAULT;
    if (key == "ESTOP") return shidou::v1::SystemMode::SYSTEM_MODE_ESTOP;
    return shidou::v1::SystemMode::SYSTEM_MODE_UNSPECIFIED;
  }
  if (value.is_number()) {
    auto raw = static_cast<std::int32_t>(value.as_int64());
    if (raw >= 0 && raw <= 5) {
      return static_cast<shidou::v1::SystemMode>(raw);
    }
  }
  return shidou::v1::SystemMode::SYSTEM_MODE_UNSPECIFIED;
}

shidou::v1::SystemHealth parse_system_health_value(const Json& value) {
  if (value.is_string()) {
    std::string key = trim_upper(value.as_string());
    strip_prefix(key, "SYSTEM_HEALTH_");
    if (key == "ESTOP") return shidou::v1::SystemHealth::SYSTEM_HEALTH_ESTOP;
    if (key == "FAULT") return shidou::v1::SystemHealth::SYSTEM_HEALTH_FAULT;
    if (key == "SAFE_STOP") return shidou::v1::SystemHealth::SYSTEM_HEALTH_SAFE_STOP;
    if (key == "UPDATING") return shidou::v1::SystemHealth::SYSTEM_HEALTH_UPDATING;
    if (key == "MAINTENANCE") return shidou::v1::SystemHealth::SYSTEM_HEALTH_MAINTENANCE;
    if (key == "DEGRADED") return shidou::v1::SystemHealth::SYSTEM_HEALTH_DEGRADED;
    if (key == "ACTIVE") return shidou::v1::SystemHealth::SYSTEM_HEALTH_ACTIVE;
    if (key == "READY") return shidou::v1::SystemHealth::SYSTEM_HEALTH_READY;
    if (key == "BOOTING") return shidou::v1::SystemHealth::SYSTEM_HEALTH_BOOTING;
    return shidou::v1::SystemHealth::SYSTEM_HEALTH_UNSPECIFIED;
  }
  if (value.is_number()) {
    auto raw = static_cast<std::int32_t>(value.as_int64());
    if (raw >= 0 && raw <= 9) {
      return static_cast<shidou::v1::SystemHealth>(raw);
    }
  }
  return shidou::v1::SystemHealth::SYSTEM_HEALTH_UNSPECIFIED;
}

shidou::v1::ActuatorState parse_actuator_state_value(const Json& value) {
  if (value.is_string()) {
    std::string key = trim_upper(value.as_string());
    strip_prefix(key, "ACTUATOR_STATE_");
    if (key == "DISABLED") return shidou::v1::ActuatorState::ACTUATOR_STATE_DISABLED;
    if (key == "ENABLING") return shidou::v1::ActuatorState::ACTUATOR_STATE_ENABLING;
    if (key == "ENABLED") return shidou::v1::ActuatorState::ACTUATOR_STATE_ENABLED;
    if (key == "DISABLING") return shidou::v1::ActuatorState::ACTUATOR_STATE_DISABLING;
    if (key == "FAULT") return shidou::v1::ActuatorState::ACTUATOR_STATE_FAULT;
    if (key == "COMM_LOST") return shidou::v1::ActuatorState::ACTUATOR_STATE_COMM_LOST;
    return shidou::v1::ActuatorState::ACTUATOR_STATE_UNSPECIFIED;
  }
  if (value.is_number()) {
    auto raw = static_cast<std::int32_t>(value.as_int64());
    if (raw >= 0 && raw <= 6) {
      return static_cast<shidou::v1::ActuatorState>(raw);
    }
  }
  return shidou::v1::ActuatorState::ACTUATOR_STATE_UNSPECIFIED;
}

shidou::v1::ControlMode parse_control_mode_value(const Json& value) {
  if (value.is_string()) {
    std::string key = trim_upper(value.as_string());
    strip_prefix(key, "CONTROL_MODE_");
    if (key == "MIT") return shidou::v1::ControlMode::CONTROL_MODE_MIT;
    if (key == "CSP") return shidou::v1::ControlMode::CONTROL_MODE_CSP;
    if (key == "PP") return shidou::v1::ControlMode::CONTROL_MODE_PP;
    if (key == "VEL") return shidou::v1::ControlMode::CONTROL_MODE_VEL;
    if (key == "ZERO_TORQUE") return shidou::v1::ControlMode::CONTROL_MODE_ZERO_TORQUE;
    if (key == "DAMPING") return shidou::v1::ControlMode::CONTROL_MODE_DAMPING;
    return shidou::v1::ControlMode::CONTROL_MODE_UNSPECIFIED;
  }
  if (value.is_number()) {
    auto raw = static_cast<std::int32_t>(value.as_int64());
    if (raw >= 0 && raw <= 6) {
      return static_cast<shidou::v1::ControlMode>(raw);
    }
  }
  return shidou::v1::ControlMode::CONTROL_MODE_UNSPECIFIED;
}

shidou::v1::GroupState parse_group_state_value(const Json& value) {
  if (value.is_string()) {
    std::string key = trim_upper(value.as_string());
    strip_prefix(key, "GROUP_STATE_");
    if (key == "DISABLED") return shidou::v1::GroupState::GROUP_STATE_DISABLED;
    if (key == "ENABLING") return shidou::v1::GroupState::GROUP_STATE_ENABLING;
    if (key == "HOLD") return shidou::v1::GroupState::GROUP_STATE_HOLD;
    if (key == "RUNNING") return shidou::v1::GroupState::GROUP_STATE_RUNNING;
    if (key == "STOPPING") return shidou::v1::GroupState::GROUP_STATE_STOPPING;
    if (key == "GROUP_FAULT") return shidou::v1::GroupState::GROUP_STATE_GROUP_FAULT;
    return shidou::v1::GroupState::GROUP_STATE_UNSPECIFIED;
  }
  if (value.is_number()) {
    auto raw = static_cast<std::int32_t>(value.as_int64());
    if (raw >= 0 && raw <= 6) {
      return static_cast<shidou::v1::GroupState>(raw);
    }
  }
  return shidou::v1::GroupState::GROUP_STATE_UNSPECIFIED;
}

Json vector3_to_json(const shidou::v1::Vector3& value) {
  Json out = Json::object();
  out["x"] = value.x;
  out["y"] = value.y;
  out["z"] = value.z;
  return out;
}

Json quaternion_to_json(const shidou::v1::Quaternion& value) {
  Json out = Json::object();
  out["x"] = value.x;
  out["y"] = value.y;
  out["z"] = value.z;
  out["w"] = value.w;
  return out;
}

Json pose_to_json(const std::optional<shidou::v1::Pose>& pose) {
  if (!pose.has_value()) {
    return Json(nullptr);
  }
  Json out = Json::object();
  out["position"] = pose->position.has_value() ? vector3_to_json(*pose->position) : Json(nullptr);
  out["orientation"] =
      pose->orientation.has_value() ? quaternion_to_json(*pose->orientation) : Json(nullptr);
  return out;
}

Json twist_to_json(const std::optional<shidou::v1::Twist>& twist) {
  if (!twist.has_value()) {
    return Json(nullptr);
  }
  Json out = Json::object();
  out["linear"] = twist->linear.has_value() ? vector3_to_json(*twist->linear) : Json(nullptr);
  out["angular"] = twist->angular.has_value() ? vector3_to_json(*twist->angular) : Json(nullptr);
  return out;
}

shidou::v1::Quaternion parse_rotation(const Json& value) {
  shidou::v1::Quaternion quaternion;
  quaternion.w = 1.0;
  if (value.is_object()) {
    if (value.contains("w") || value.contains("x")) {
      quaternion.x = number_or(value, "x");
      quaternion.y = number_or(value, "y");
      quaternion.z = number_or(value, "z");
      quaternion.w = number_or(value, "w", 1.0);
      return quaternion;
    }
    double half = number_or(value, "yaw") * 0.5;
    quaternion.x = 0.0;
    quaternion.y = 0.0;
    quaternion.z = std::sin(half);
    quaternion.w = std::cos(half);
    return quaternion;
  }
  if (value.is_array() && value.size() >= 4) {
    quaternion.x = value.at(0).is_number() ? value.at(0).as_double() : 0.0;
    quaternion.y = value.at(1).is_number() ? value.at(1).as_double() : 0.0;
    quaternion.z = value.at(2).is_number() ? value.at(2).as_double() : 0.0;
    quaternion.w = value.at(3).is_number() ? value.at(3).as_double() : 1.0;
    return quaternion;
  }
  return quaternion;
}

shidou::v1::ActuatorFeedbackItem parse_feedback_item(const Json& item, std::size_t index,
                                                    bool fallback_motor_id) {
  shidou::v1::ActuatorFeedbackItem out;
  std::int64_t motor_id = 0;
  if (read_int(item, "motor_id", motor_id)) {
    out.motor_id = static_cast<std::uint32_t>(std::max<std::int64_t>(0, motor_id));
  } else {
    out.motor_id = fallback_motor_id ? static_cast<std::uint32_t>(index + 1) : 0;
  }
  out.joint_name = string_or(item, "joint_name");
  out.group_bit = static_cast<std::uint32_t>(
      std::max<std::int64_t>(0, int_or(item, "group_bit", 0)));
  out.state = item.contains("state") ? parse_actuator_state_value(item.at("state"))
                                     : shidou::v1::ActuatorState::ACTUATOR_STATE_UNSPECIFIED;
  out.active_mode = item.contains("active_mode")
                        ? parse_control_mode_value(item.at("active_mode"))
                        : shidou::v1::ControlMode::CONTROL_MODE_UNSPECIFIED;
  out.position = number_or(item, "position");
  out.velocity = number_or(item, "velocity");
  out.torque = number_or(item, "torque");
  out.motor_raw_position = number_or(item, "motor_raw_position");
  out.temp_winding_c = static_cast<float>(number_or(item, "temp_winding_c"));
  out.temp_driver_c = static_cast<float>(number_or(item, "temp_driver_c"));
  out.bus_voltage_v = static_cast<float>(number_or(item, "bus_voltage_v"));
  out.raw_vendor_fault =
      static_cast<std::uint32_t>(std::max<std::int64_t>(0, int_or(item, "raw_vendor_fault", 0)));
  out.unexpected_disable = bool_or(item, "unexpected_disable");
  out.drive_reboot_detected = bool_or(item, "drive_reboot_detected");
  return out;
}

}  // namespace

std::uint64_t monotonic_now_ns() {
  auto now = std::chrono::steady_clock::now().time_since_epoch();
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
}

std::uint32_t group_mask_from_name(const std::string& name) {
  std::string key = name;
  for (char& ch : key) {
    if (ch >= 'A' && ch <= 'Z') {
      ch = static_cast<char>(ch - 'A' + 'a');
    }
  }
  while (!key.empty() && (key.front() == ' ' || key.front() == '\t')) {
    key.erase(key.begin());
  }
  while (!key.empty() && (key.back() == ' ' || key.back() == '\t')) {
    key.pop_back();
  }
  if (key == "left_arm") return 1;
  if (key == "right_arm") return 2;
  if (key == "dual_arm") return 3;
  if (key == "grippers") return 4;
  if (key == "lift") return 8;
  if (key == "chassis") return 16;
  if (key == "whole_body") return 31;
  throw SdkError("unknown actuator group: " + name);
}

std::string group_name_from_mask(std::uint32_t mask) {
  switch (mask) {
    case 1:
      return "left_arm";
    case 2:
      return "right_arm";
    case 3:
      return "dual_arm";
    case 4:
      return "grippers";
    case 8:
      return "lift";
    case 16:
      return "chassis";
    case 31:
      return "whole_body";
    default:
      return "mask_" + std::to_string(mask);
  }
}

std::vector<std::string> group_names_from_mask(std::uint32_t mask) {
  std::vector<std::string> names;
  if (mask == 0) {
    return names;
  }
  if ((mask & 1U) != 0) names.push_back("left_arm");
  if ((mask & 2U) != 0) names.push_back("right_arm");
  if ((mask & 4U) != 0) names.push_back("grippers");
  if ((mask & 8U) != 0) names.push_back("lift");
  if ((mask & 16U) != 0) names.push_back("chassis");
  return names;
}

std::vector<std::string> joint_names_for_group(const std::string& group) {
  std::string key = group;
  for (char& ch : key) {
    if (ch >= 'A' && ch <= 'Z') {
      ch = static_cast<char>(ch - 'A' + 'a');
    }
  }
  if (key == "left_arm") {
    return {"left_arm_joint_1", "left_arm_joint_2", "left_arm_joint_3", "left_arm_joint_4",
            "left_arm_joint_5", "left_arm_joint_6", "left_arm_joint_7"};
  }
  if (key == "right_arm") {
    return {"right_arm_joint_1", "right_arm_joint_2", "right_arm_joint_3", "right_arm_joint_4",
            "right_arm_joint_5", "right_arm_joint_6", "right_arm_joint_7"};
  }
  if (key == "dual_arm") {
    return {"left_arm_joint_1", "left_arm_joint_2", "left_arm_joint_3", "left_arm_joint_4",
            "left_arm_joint_5", "left_arm_joint_6", "left_arm_joint_7",
            "right_arm_joint_1", "right_arm_joint_2", "right_arm_joint_3", "right_arm_joint_4",
            "right_arm_joint_5", "right_arm_joint_6", "right_arm_joint_7"};
  }
  if (key == "grippers") {
    return {"left_gripper_joint", "right_gripper_joint"};
  }
  if (key == "lift") {
    return {"lift_joint"};
  }
  if (key == "chassis") {
    return {"chassis_left_wheel_joint", "chassis_right_wheel_joint"};
  }
  return {};
}

std::int32_t control_mode_value(const std::string& mode) {
  std::string key = trim_upper(mode);
  strip_prefix(key, "CONTROL_MODE_");
  if (key == "MIT") return 1;
  if (key == "CSP") return 2;
  if (key == "PP") return 3;
  if (key == "VEL") return 4;
  if (key == "ZERO_TORQUE") return 5;
  if (key == "DAMPING") return 6;
  return 0;
}

std::int32_t control_mode_value(const Json& value) {
  return static_cast<std::int32_t>(parse_control_mode_value(value));
}

shidou::v1::SystemMode parse_system_mode(const Json& payload) {
  if (!payload.is_object() || !payload.contains("system_mode")) {
    return shidou::v1::SystemMode::SYSTEM_MODE_UNSPECIFIED;
  }
  return parse_system_mode_value(payload.at("system_mode"));
}

shidou::v1::SystemHealth parse_system_health(const Json& payload) {
  if (!payload.is_object() || !payload.contains("system_health")) {
    return shidou::v1::SystemHealth::SYSTEM_HEALTH_UNSPECIFIED;
  }
  return parse_system_health_value(payload.at("system_health"));
}

shidou::v1::SystemHealth derive_system_health(shidou::v1::SystemMode mode, bool estop_latched,
                                              bool motion_enabled) {
  using shidou::v1::SystemHealth;
  using shidou::v1::SystemMode;
  if (estop_latched || mode == SystemMode::SYSTEM_MODE_ESTOP) {
    return SystemHealth::SYSTEM_HEALTH_ESTOP;
  }
  if (mode == SystemMode::SYSTEM_MODE_FAULT) {
    return SystemHealth::SYSTEM_HEALTH_FAULT;
  }
  if (mode == SystemMode::SYSTEM_MODE_MAINTENANCE) {
    return SystemHealth::SYSTEM_HEALTH_MAINTENANCE;
  }
  if (mode == SystemMode::SYSTEM_MODE_OPERATIONAL) {
    return motion_enabled ? SystemHealth::SYSTEM_HEALTH_ACTIVE : SystemHealth::SYSTEM_HEALTH_READY;
  }
  if (mode == SystemMode::SYSTEM_MODE_INIT) {
    return SystemHealth::SYSTEM_HEALTH_READY;
  }
  return SystemHealth::SYSTEM_HEALTH_UNSPECIFIED;
}

std::string system_mode_name(shidou::v1::SystemMode mode) {
  switch (mode) {
    case shidou::v1::SystemMode::SYSTEM_MODE_INIT:
      return "INIT";
    case shidou::v1::SystemMode::SYSTEM_MODE_OPERATIONAL:
      return "OPERATIONAL";
    case shidou::v1::SystemMode::SYSTEM_MODE_MAINTENANCE:
      return "MAINTENANCE";
    case shidou::v1::SystemMode::SYSTEM_MODE_FAULT:
      return "FAULT";
    case shidou::v1::SystemMode::SYSTEM_MODE_ESTOP:
      return "ESTOP";
    default:
      return "UNSPECIFIED";
  }
}

}  // namespace shidou::sdk::mapping

namespace shidou::sdk {

namespace {

template <typename Enum, std::size_t N>
std::string strip_enum_label(Enum value, const shidou::v1::EnumValueInfo (&values)[N],
                             const std::string& prefix) {
  const auto raw = static_cast<std::int32_t>(value);
  for (const auto& entry : values) {
    if (entry.number == raw) {
      std::string name(entry.name);
      if (name.rfind(prefix, 0) == 0) {
        name = name.substr(prefix.size());
      }
      return name;
    }
  }
  return "UNSPECIFIED";
}

}  // namespace

std::string system_health_name(shidou::v1::SystemHealth value) {
  return strip_enum_label(value, shidou::v1::kSystemHealthValues, "SYSTEM_HEALTH_");
}

std::string system_mode_name(shidou::v1::SystemMode value) {
  return mapping::system_mode_name(value);
}

std::string group_state_name(shidou::v1::GroupState value) {
  return strip_enum_label(value, shidou::v1::kGroupStateValues, "GROUP_STATE_");
}

std::string control_mode_name(shidou::v1::ControlMode value) {
  return strip_enum_label(value, shidou::v1::kControlModeValues, "CONTROL_MODE_");
}

}  // namespace shidou::sdk

namespace shidou::sdk::mapping {

Json snapshot_payload(const Json& payload) {
  const Json& raw = as_object_or_empty(payload);
  if (!raw.contains("state") || !raw.at("state").is_object()) {
    return raw;
  }
  Json snapshot = raw.at("state");
  for (const char* key : {"caller_auth", "ok", "health", "summary_zh", "mono_ns", "wall_ns",
                          "ts_mono_ns", "routed_via"}) {
    if (!snapshot.contains(key) && raw.contains(key)) {
      snapshot[key] = raw.at(key);
    }
  }
  const Json* motion = snapshot.contains("motion") && snapshot.at("motion").is_object()
                           ? &snapshot.at("motion")
                           : nullptr;
  if (!snapshot.contains("motion_enabled")) {
    bool motion_enabled = false;
    if (motion != nullptr && motion->contains("groups") && motion->at("groups").is_array()) {
      for (const Json& group : motion->at("groups").as_array()) {
        if (!group.is_object()) {
          continue;
        }
        std::string group_state = trim_upper(string_or(group, "state"));
        strip_prefix(group_state, "GROUP_STATE_");
        if (group_state == "ENABLING" || group_state == "HOLD" || group_state == "RUNNING" ||
            group_state == "STOPPING") {
          motion_enabled = true;
          break;
        }
      }
    }
    snapshot["motion_enabled"] = motion_enabled;
  }
  if (!snapshot.contains("estop_latched")) {
    std::string health = trim_upper(string_or(snapshot, "system_health", string_or(raw, "health")));
    strip_prefix(health, "SYSTEM_HEALTH_");
    std::string mode;
    if (motion != nullptr) {
      mode = trim_upper(string_or(*motion, "system_mode"));
      strip_prefix(mode, "SYSTEM_MODE_");
    }
    const bool power_estop = snapshot.contains("power") && snapshot.at("power").is_object() &&
                             bool_or(snapshot.at("power"), "estop_hw_asserted", false);
    snapshot["estop_latched"] = health == "ESTOP" || mode == "ESTOP" || power_estop;
  }
  return snapshot;
}

shidou::v1::MotionSummary motion_summary_from_payload(const Json& payload, const Json* /*hello*/,
                                                      const Json* event) {
  const Json& data = as_object_or_empty(payload);
  shidou::v1::MotionSummary summary;
  summary.mono_time_ns = timestamp_ns(data, event);
  summary.system_mode = parse_system_mode(data);
  summary.maint_submode = shidou::v1::MaintenanceSubmode::MAINTENANCE_SUBMODE_UNSPECIFIED;
  summary.calibration_state = shidou::v1::CalibrationState::CALIBRATION_STATE_UNSPECIFIED;
  summary.park_before_disable = bool_or(data, "park_before_disable");
  if (data.contains("groups") && data.at("groups").is_array()) {
    for (const Json& item : data.at("groups").as_array()) {
      if (!item.is_object()) {
        continue;
      }
      shidou::v1::MotionGroupStatus group;
      group.group_bit =
          static_cast<std::uint32_t>(std::max<std::int64_t>(0, int_or(item, "group_bit", 0)));
      group.group_name = string_or(item, "group_name");
      group.state = item.contains("state") ? parse_group_state_value(item.at("state"))
                                           : shidou::v1::GroupState::GROUP_STATE_UNSPECIFIED;
      group.active_mode = item.contains("active_mode")
                              ? parse_control_mode_value(item.at("active_mode"))
                              : shidou::v1::ControlMode::CONTROL_MODE_UNSPECIFIED;
      group.active_fault_code =
          static_cast<std::uint32_t>(std::max<std::int64_t>(0, int_or(item, "active_fault_code", 0)));
      group.active_fault_short = string_or(item, "active_fault_short");
      summary.groups.push_back(std::move(group));
    }
  }
  if (data.contains("joints") && data.at("joints").is_array()) {
    const auto& joints = data.at("joints").as_array();
    summary.joints.reserve(joints.size());
    for (std::size_t index = 0; index < joints.size(); ++index) {
      if (joints[index].is_object()) {
        summary.joints.push_back(parse_feedback_item(joints[index], index, false));
      }
    }
  }
  return summary;
}

shidou::v1::RobotGlobalState global_state_from_payload(const Json& payload, const Json* hello,
                                                       const Json* event) {
  const Json& raw = as_object_or_empty(payload);
  const Json& data =
      raw.contains("state") && raw.at("state").is_object() ? raw.at("state") : raw;
  const Json* motion_data =
      data.contains("motion") && data.at("motion").is_object() ? &data.at("motion") : nullptr;
  const Json& power_data =
      data.contains("power") && data.at("power").is_object() ? data.at("power") : data;
  auto power_number = [&](std::initializer_list<const char*> keys) {
    for (const Json* source : {&power_data, &data}) {
      if (!source->is_object()) {
        continue;
      }
      for (const char* key : keys) {
        double value = 0.0;
        if (read_number(*source, key, value)) {
          return value;
        }
      }
    }
    return 0.0;
  };
  auto power_optional = [&](std::initializer_list<const char*> keys) -> std::optional<float> {
    for (const Json* source : {&power_data, &data}) {
      if (!source->is_object()) {
        continue;
      }
      for (const char* key : keys) {
        double value = 0.0;
        if (read_number(*source, key, value)) {
          return static_cast<float>(value);
        }
      }
    }
    return std::nullopt;
  };
  auto power_string = [&](const char* key) -> std::string {
    for (const Json* source : {&power_data, &data}) {
      if (!source->is_object() || !source->contains(key)) {
        continue;
      }
      const Json& value = source->at(key);
      if (value.is_null()) {
        continue;
      }
      return value.is_string() ? value.as_string() : "";
    }
    return "";
  };
  auto power_bool = [&](const char* key, bool fallback) {
    for (const Json* source : {&power_data, &data}) {
      if (!source->is_object() || !source->contains(key)) {
        continue;
      }
      const Json& value = source->at(key);
      if (value.is_null()) {
        continue;
      }
      return bool_or(*source, key, fallback);
    }
    return fallback;
  };
  shidou::v1::RobotGlobalState state;
  state.mono_time_ns = timestamp_ns(data, event);
  state.wall_time_ns = uint_or(data, "wall_time_ns", 0);
  state.sn = string_or(data, "sn");
  if (state.sn.empty() && hello != nullptr && hello->is_object()) {
    state.sn = string_or(*hello, "sn");
  }
  state.alias = string_or(data, "alias");
  state.hardware_sku = string_or(data, "hardware_sku");
  const auto mode =
      data.contains("system_mode") && !data.at("system_mode").is_null()
          ? parse_system_mode(data)
          : (motion_data != nullptr
                 ? parse_system_mode(*motion_data)
                 : shidou::v1::SystemMode::SYSTEM_MODE_UNSPECIFIED);
  const bool estop = data.contains("estop_latched") && !data.at("estop_latched").is_null()
                         ? bool_or(data, "estop_latched", false)
                         : power_bool("estop_hw_asserted", false);
  bool motion_enabled = false;
  if (data.contains("motion_enabled") && !data.at("motion_enabled").is_null()) {
    motion_enabled = bool_or(data, "motion_enabled", false);
  } else if (motion_data != nullptr) {
    if (motion_data->contains("groups") && motion_data->at("groups").is_array()) {
      for (const Json& group : motion_data->at("groups").as_array()) {
        if (!group.is_object()) {
          continue;
        }
        std::string group_state = trim_upper(string_or(group, "state"));
        strip_prefix(group_state, "GROUP_STATE_");
        if (group_state == "ENABLING" || group_state == "HOLD" || group_state == "RUNNING" ||
            group_state == "STOPPING") {
          motion_enabled = true;
          break;
        }
      }
    }
  }
  if (data.contains("system_health") && !data.at("system_health").is_null()) {
    state.system_health = parse_system_health(data);
  } else {
    state.system_health = derive_system_health(mode, estop, motion_enabled);
  }
  state.active_summary_zh = string_or(data, "active_summary_zh");
  if (motion_data != nullptr) {
    state.motion = motion_summary_from_payload(*motion_data, hello, event);
    if (state.motion->mono_time_ns == 0) {
      state.motion->mono_time_ns = state.mono_time_ns;
    }
  } else {
    shidou::v1::MotionSummary summary;
    summary.mono_time_ns = state.mono_time_ns;
    summary.system_mode = mode;
    state.motion = std::move(summary);
  }
  shidou::v1::PowerStatus power;
  power.mono_time_ns = state.mono_time_ns;
  power.power_source = power_string("power_source");
  power.battery_present = power_bool("battery_present", false);
  power.bus_voltage_v = static_cast<float>(power_number({"bus_voltage_v", "voltage_v"}));
  power.bus_current_a = static_cast<float>(power_number({"bus_current_a", "current_a"}));
  power.soc_pct = power_optional({"soc_pct", "battery_pct"});
  power.battery_temp_c = power_optional({"battery_temp_c"});
  power.estop_hw_asserted = power_bool("estop_hw_asserted", estop);
  state.power = power;
  state.var_disk_used_pct = static_cast<float>(number_or(data, "var_disk_used_pct"));
  state.mem_used_mb = static_cast<float>(number_or(data, "mem_used_mb"));
  state.mem_total_mb = static_cast<float>(number_or(data, "mem_total_mb"));
  return state;
}

shidou::v1::ActuatorFeedback actuator_feedback_from_payload(const Json& payload, const Json* /*hello*/,
                                                            const Json* event) {
  const Json& data = as_object_or_empty(payload);
  shidou::v1::ActuatorFeedback feedback;
  feedback.mono_time_ns = timestamp_ns(data, event);
  feedback.tick_seq = uint_or(data, "tick_seq", 0);
  feedback.system_mode = parse_system_mode(data);
  feedback.maint_submode = shidou::v1::MaintenanceSubmode::MAINTENANCE_SUBMODE_UNSPECIFIED;
  const Json* raw_items = nullptr;
  if (data.contains("items") && data.at("items").is_array()) {
    raw_items = &data.at("items");
  } else if (data.contains("joints") && data.at("joints").is_array()) {
    raw_items = &data.at("joints");
  } else if (data.contains("actuators") && data.at("actuators").is_array()) {
    raw_items = &data.at("actuators");
  }
  if (raw_items != nullptr) {
    const auto& items = raw_items->as_array();
    feedback.items.reserve(items.size());
    for (std::size_t index = 0; index < items.size(); ++index) {
      if (items[index].is_object()) {
        feedback.items.push_back(parse_feedback_item(items[index], index, true));
      }
    }
  }
  return feedback;
}

shidou::v1::NavPoseState nav_pose_from_payload(const Json& payload, const Json* /*hello*/,
                                               const Json* event) {
  const Json& data = as_object_or_empty(payload);
  shidou::v1::NavPoseState state;
  state.mono_time_ns = timestamp_ns(data, event);
  state.map_frame = string_or(data, "frame_id", string_or(data, "map_frame"));
  if (data.contains("pose_3d") && data.at("pose_3d").is_object()) {
    const Json& raw_pose = data.at("pose_3d");
    shidou::v1::Pose pose;
    const Json& raw_pos =
        raw_pose.contains("position") && raw_pose.at("position").is_object()
            ? raw_pose.at("position")
            : Json::object();
    shidou::v1::Vector3 position;
    position.x = number_or(raw_pos, "x");
    position.y = number_or(raw_pos, "y");
    position.z = number_or(raw_pos, "z");
    pose.position = position;
    if (raw_pose.contains("orientation")) {
      pose.orientation = parse_rotation(raw_pose.at("orientation"));
    }
    state.pose_3d = pose;
  } else {
    shidou::v1::Pose pose;
    shidou::v1::Vector3 position;
    position.x = number_or(data, "x");
    position.y = number_or(data, "y");
    position.z = number_or(data, "z");
    pose.position = position;
    double half = number_or(data, "yaw") * 0.5;
    shidou::v1::Quaternion orientation;
    orientation.x = 0.0;
    orientation.y = 0.0;
    orientation.z = std::sin(half);
    orientation.w = std::cos(half);
    pose.orientation = orientation;
    state.pose_3d = pose;
  }
  if (data.contains("velocity_body") && data.at("velocity_body").is_object()) {
    const Json& raw_velocity = data.at("velocity_body");
    const Json& raw_linear =
        raw_velocity.contains("linear") && raw_velocity.at("linear").is_object()
            ? raw_velocity.at("linear")
            : Json::object();
    const Json& raw_angular =
        raw_velocity.contains("angular") && raw_velocity.at("angular").is_object()
            ? raw_velocity.at("angular")
            : Json::object();
    shidou::v1::Twist twist;
    shidou::v1::Vector3 linear;
    linear.x = number_or(raw_linear, "x");
    linear.y = number_or(raw_linear, "y");
    linear.z = number_or(raw_linear, "z");
    twist.linear = linear;
    shidou::v1::Vector3 angular;
    angular.x = number_or(raw_angular, "x");
    angular.y = number_or(raw_angular, "y");
    angular.z = number_or(raw_angular, "z");
    twist.angular = angular;
    state.velocity_body = twist;
  }
  state.relocalized = bool_or(data, "relocalized");
  state.localization_score = static_cast<float>(number_or(data, "localization_score"));
  return state;
}

Json joint_angle_target_to_json(const shidou::v1::JointAngleTarget& target, std::uint64_t sequence,
                                std::uint64_t sender_mono_ns) {
  Json out = Json::object();
  out["sequence"] = target.sequence != 0 ? target.sequence : sequence;
  out["sender_mono_ns"] = target.sender_mono_ns != 0 ? target.sender_mono_ns : sender_mono_ns;
  out["planning_group"] = target.planning_group;
  Json joint_names = Json::array();
  for (const auto& name : target.joint_names) {
    joint_names.push_back(name);
  }
  out["joint_names"] = std::move(joint_names);
  Json positions = Json::array();
  for (double value : target.positions) {
    positions.push_back(value);
  }
  out["positions"] = std::move(positions);
  Json max_vel = Json::array();
  for (double value : target.max_vel) {
    max_vel.push_back(value);
  }
  out["max_vel"] = std::move(max_vel);
  Json max_accel = Json::array();
  for (double value : target.max_accel) {
    max_accel.push_back(value);
  }
  out["max_accel"] = std::move(max_accel);
  out["duration_sec"] = target.duration_sec;
  auto emit_opt_vec = [&](const char* key, const std::vector<double>& values) {
    if (!values.empty()) {
      Json arr = Json::array();
      for (double v : values) {
        arr.push_back(v);
      }
      out[key] = std::move(arr);
    }
  };
  emit_opt_vec("velocities", target.velocities);
  emit_opt_vec("effort_ff", target.effort_ff);
  emit_opt_vec("kp", target.kp);
  emit_opt_vec("kd", target.kd);
  emit_opt_vec("max_torque", target.max_torque);
  if (target.gravity_comp.has_value()) {
    out["gravity_comp"] = *target.gravity_comp;
  }
  return out;
}

Json cartesian_target_to_json(const shidou::v1::CartesianTarget& target, std::uint64_t sequence,
                              std::uint64_t sender_mono_ns) {
  Json out = Json::object();
  out["sequence"] = target.sequence != 0 ? target.sequence : sequence;
  out["sender_mono_ns"] = target.sender_mono_ns != 0 ? target.sender_mono_ns : sender_mono_ns;
  out["planning_group"] = target.planning_group;
  out["base_frame"] = target.base_frame;
  out["ee_frame"] = target.ee_frame;
  out["target_pose"] = pose_to_json(target.target_pose);
  out["feedforward_vel"] = twist_to_json(target.feedforward_vel);
  out["velocity_scale"] = target.velocity_scale;
  return out;
}

Json move_preset_to_json(const shidou::v1::MovePresetRequest& request) {
  Json out = Json::object();
  out["planning_group"] = request.planning_group;
  out["preset_name"] = request.preset_name;
  out["velocity_scale"] = request.velocity_scale;
  return out;
}

Json set_gripper_to_json(const shidou::v1::SetGripperRequest& request) {
  Json out = Json::object();
  out["side"] = request.side;
  out["position"] = request.position;
  out["max_effort"] = request.max_effort;
  out["max_vel"] = request.max_vel;
  return out;
}

Json set_chassis_vel_to_json(const shidou::v1::SetChassisVelRequest& request) {
  Json out = Json::object();
  out["linear_x_mps"] = request.linear_x_mps;
  out["angular_z_rps"] = request.angular_z_rps;
  out["hold_ms"] = request.hold_ms;
  return out;
}

Json cartesian_move_single_to_json(const shidou::v1::CartesianMoveSingleRequest& request) {
  Json out = Json::object();
  out["planning_group"] = request.planning_group;
  out["base_frame"] = request.base_frame;
  out["ee_frame"] = request.ee_frame;
  out["target_pose"] = pose_to_json(request.target_pose);
  out["motion_type"] = request.motion_type;
  out["velocity_scale"] = request.velocity_scale;
  out["accel_scale"] = request.accel_scale;
  out["check_env_collision"] = request.check_env_collision;
  return out;
}

Json cartesian_move_multi_to_json(const shidou::v1::CartesianMoveMultiRequest& request) {
  Json out = Json::object();
  out["planning_group"] = request.planning_group;
  out["base_frame"] = request.base_frame;
  out["ee_frame"] = request.ee_frame;
  Json waypoints = Json::array();
  for (const auto& waypoint : request.waypoints) {
    Json item = Json::object();
    item["pose"] = pose_to_json(waypoint.pose);
    item["blend_radius_m"] = waypoint.blend_radius_m;
    item["velocity_scale"] = waypoint.velocity_scale;
    waypoints.push_back(std::move(item));
  }
  out["waypoints"] = std::move(waypoints);
  out["accel_scale"] = request.accel_scale;
  out["jerk_scale"] = request.jerk_scale;
  out["check_env_collision"] = request.check_env_collision;
  return out;
}

}  // namespace shidou::sdk::mapping
