#include "shidou_bridge/codec.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace shidou::bridge::codec {
namespace {

using sdk::Json;

std::uint64_t monotonic_now_ns() {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

AdapterError invalid(const std::string& message) {
  return AdapterError("invalid_payload", message);
}

std::string trim_lower(std::string text) {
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
  for (char& c : out) {
    if (c >= 'A' && c <= 'Z') {
      c = static_cast<char>(c - 'A' + 'a');
    }
  }
  return out;
}

std::string normalize_group(const std::string& raw) {
  const std::string group = trim_lower(raw);
  if (group == "left_arm" || group == "right_arm" || group == "dual_arm" ||
      group == "grippers" || group == "lift" || group == "chassis") {
    return group;
  }
  throw AdapterError("unknown_group", "unknown actuator group '" + raw + "'");
}

std::string normalize_planning_group(const Json& object, const std::string& fallback) {
  std::string raw = fallback;
  if (object.contains("planning_group")) {
    const Json& value = object.at("planning_group");
    if (!value.is_string()) {
      throw invalid("planning_group must be a string");
    }
    raw = value.as_string();
  }
  return normalize_group(raw);
}

double read_number(const Json& value, const std::string& what) {
  if (!value.is_number()) {
    throw invalid(what + " must be a number");
  }
  const double number = value.as_double();
  if (!std::isfinite(number)) {
    throw invalid(what + " must be finite");
  }
  return number;
}

double optional_number(const Json& object, const char* key, double fallback,
                       const std::string& what) {
  if (!object.is_object() || !object.contains(key)) {
    return fallback;
  }
  return read_number(object.at(key), what);
}

bool optional_bool(const Json& object, const char* key, bool fallback) {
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
  throw invalid(std::string(key) + " must be a boolean");
}

std::string optional_string(const Json& object, const char* key, const std::string& fallback) {
  if (!object.is_object() || !object.contains(key)) {
    return fallback;
  }
  const Json& value = object.at(key);
  if (!value.is_string()) {
    throw invalid(std::string(key) + " must be a string");
  }
  return value.as_string();
}

std::uint64_t optional_sequence(const Json& object) {
  if (!object.contains("sequence")) {
    return 0;
  }
  const Json& value = object.at("sequence");
  if (!value.is_number()) {
    throw invalid("sequence must be an unsigned integer");
  }
  try {
    if (value.storage().index() == 3) {
      return value.as_uint64();
    }
    const std::int64_t parsed = value.as_int64();
    if (parsed < 0) {
      throw invalid("sequence must not be negative");
    }
    return static_cast<std::uint64_t>(parsed);
  } catch (const AdapterError&) {
    throw;
  } catch (const std::exception&) {
    throw invalid("sequence must be an unsigned integer");
  }
}

Json header_json(std::uint64_t stamp_ns, const std::string& frame_id) {
  Json stamp = Json::object();
  stamp["sec"] = static_cast<std::int64_t>(stamp_ns / 1000000000ULL);
  stamp["nanosec"] = static_cast<std::int64_t>(stamp_ns % 1000000000ULL);
  Json header = Json::object();
  header["stamp"] = std::move(stamp);
  header["frame_id"] = frame_id;
  return header;
}

Json vector3_json(double x, double y, double z) {
  Json out = Json::object();
  out["x"] = x;
  out["y"] = y;
  out["z"] = z;
  return out;
}

Json quaternion_json(double x, double y, double z, double w) {
  Json out = Json::object();
  out["x"] = x;
  out["y"] = y;
  out["z"] = z;
  out["w"] = w;
  return out;
}

Json zeros_covariance() {
  Json covariance = Json::array();
  for (int i = 0; i < 36; ++i) {
    covariance.push_back(Json(0.0));
  }
  return covariance;
}

Json double_array(const std::vector<double>& values) {
  Json array = Json::array();
  for (double value : values) {
    array.push_back(Json(value));
  }
  return array;
}

Json string_array(const std::vector<std::string>& values) {
  Json array = Json::array();
  for (const std::string& value : values) {
    array.push_back(Json(value));
  }
  return array;
}

std::vector<double> read_double_array(const Json& value, const std::string& what) {
  if (!value.is_array()) {
    throw invalid(what + " must be an array");
  }
  std::vector<double> out;
  out.reserve(value.size());
  for (std::size_t i = 0; i < value.size(); ++i) {
    out.push_back(read_number(value.at(i), what + "[" + std::to_string(i) + "]"));
  }
  return out;
}

std::vector<std::string> read_string_array(const Json& value, const std::string& what) {
  if (!value.is_array()) {
    throw invalid(what + " must be an array");
  }
  std::vector<std::string> out;
  out.reserve(value.size());
  for (std::size_t i = 0; i < value.size(); ++i) {
    const Json& item = value.at(i);
    if (!item.is_string() || item.as_string().empty()) {
      throw invalid(what + "[" + std::to_string(i) + "] must be a non-empty string");
    }
    out.push_back(item.as_string());
  }
  return out;
}

const Json* find_field(const Json& object, std::initializer_list<const char*> keys) {
  for (const char* key : keys) {
    if (object.contains(key)) {
      return &object.at(key);
    }
  }
  return nullptr;
}

shidou::v1::Quaternion parse_quaternion(const Json& value, const std::string& what) {
  shidou::v1::Quaternion quaternion;
  quaternion.x = 0.0;
  quaternion.y = 0.0;
  quaternion.z = 0.0;
  quaternion.w = 1.0;
  if (value.is_object()) {
    quaternion.x = optional_number(value, "x", 0.0, what + ".x");
    quaternion.y = optional_number(value, "y", 0.0, what + ".y");
    quaternion.z = optional_number(value, "z", 0.0, what + ".z");
    quaternion.w = optional_number(value, "w", 1.0, what + ".w");
    return quaternion;
  }
  if (value.is_array() && value.size() == 4) {
    quaternion.x = read_number(value.at(0), what + "[0]");
    quaternion.y = read_number(value.at(1), what + "[1]");
    quaternion.z = read_number(value.at(2), what + "[2]");
    quaternion.w = read_number(value.at(3), what + "[3]");
    return quaternion;
  }
  throw invalid(what + " must be an object or a four element array");
}

shidou::v1::Pose parse_pose(const Json& value, const std::string& what) {
  if (!value.is_object()) {
    throw invalid(what + " must be an object");
  }
  if (!value.contains("position") || !value.at("position").is_object()) {
    throw invalid(what + ".position must be an object");
  }
  const Json& position = value.at("position");
  if (!position.contains("x") || !position.contains("y") || !position.contains("z")) {
    throw invalid(what + ".position requires x, y, and z");
  }
  shidou::v1::Pose pose;
  shidou::v1::Vector3 vector;
  vector.x = read_number(position.at("x"), what + ".position.x");
  vector.y = read_number(position.at("y"), what + ".position.y");
  vector.z = read_number(position.at("z"), what + ".position.z");
  pose.position = vector;
  if (value.contains("orientation") && !value.at("orientation").is_null()) {
    pose.orientation = parse_quaternion(value.at("orientation"), what + ".orientation");
  } else {
    shidou::v1::Quaternion identity;
    identity.x = 0.0;
    identity.y = 0.0;
    identity.z = 0.0;
    identity.w = 1.0;
    pose.orientation = identity;
  }
  return pose;
}

std::optional<shidou::v1::Twist> parse_optional_twist(const Json& value, const std::string& what) {
  if (value.is_null()) {
    return std::nullopt;
  }
  if (!value.is_object()) {
    throw invalid(what + " must be an object");
  }
  shidou::v1::Twist twist;
  shidou::v1::Vector3 linear;
  shidou::v1::Vector3 angular;
  if (value.contains("linear") && !value.at("linear").is_null()) {
    if (!value.at("linear").is_object()) {
      throw invalid(what + ".linear must be an object");
    }
    const Json& raw = value.at("linear");
    linear.x = optional_number(raw, "x", 0.0, what + ".linear.x");
    linear.y = optional_number(raw, "y", 0.0, what + ".linear.y");
    linear.z = optional_number(raw, "z", 0.0, what + ".linear.z");
  }
  if (value.contains("angular") && !value.at("angular").is_null()) {
    if (!value.at("angular").is_object()) {
      throw invalid(what + ".angular must be an object");
    }
    const Json& raw = value.at("angular");
    angular.x = optional_number(raw, "x", 0.0, what + ".angular.x");
    angular.y = optional_number(raw, "y", 0.0, what + ".angular.y");
    angular.z = optional_number(raw, "z", 0.0, what + ".angular.z");
  }
  twist.linear = linear;
  twist.angular = angular;
  return twist;
}

}  // namespace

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

std::string system_health_name(shidou::v1::SystemHealth health) {
  switch (health) {
    case shidou::v1::SystemHealth::SYSTEM_HEALTH_ESTOP:
      return "ESTOP";
    case shidou::v1::SystemHealth::SYSTEM_HEALTH_FAULT:
      return "FAULT";
    case shidou::v1::SystemHealth::SYSTEM_HEALTH_SAFE_STOP:
      return "SAFE_STOP";
    case shidou::v1::SystemHealth::SYSTEM_HEALTH_UPDATING:
      return "UPDATING";
    case shidou::v1::SystemHealth::SYSTEM_HEALTH_MAINTENANCE:
      return "MAINTENANCE";
    case shidou::v1::SystemHealth::SYSTEM_HEALTH_DEGRADED:
      return "DEGRADED";
    case shidou::v1::SystemHealth::SYSTEM_HEALTH_ACTIVE:
      return "ACTIVE";
    case shidou::v1::SystemHealth::SYSTEM_HEALTH_READY:
      return "READY";
    case shidou::v1::SystemHealth::SYSTEM_HEALTH_BOOTING:
      return "BOOTING";
    default:
      return "UNSPECIFIED";
  }
}

Json joint_state_payload(Style style, const JointStateSnapshot& state, const std::string& sn) {
  Json out = Json::object();
  if (style == Style::Ros2) {
    out["header"] = header_json(state.stamp_ns, "");
    out["name"] = string_array(state.names);
    out["position"] = double_array(state.positions);
    out["velocity"] = double_array(state.velocities);
    out["effort"] = double_array(state.efforts);
    return out;
  }
  out["sn"] = sn;
  out["stamp_ns"] = state.stamp_ns;
  out["names"] = string_array(state.names);
  out["positions"] = double_array(state.positions);
  out["velocities"] = double_array(state.velocities);
  out["efforts"] = double_array(state.efforts);
  return out;
}

Json odom_payload(Style style, const OdomSnapshot& odom, const std::string& sn) {
  Json out = Json::object();
  if (style == Style::Ros2) {
    out["header"] = header_json(odom.stamp_ns, odom.frame_id);
    out["child_frame_id"] = odom.child_frame_id;
    Json pose_with_cov = Json::object();
    Json pose = Json::object();
    pose["position"] = vector3_json(odom.px, odom.py, odom.pz);
    pose["orientation"] = quaternion_json(odom.qx, odom.qy, odom.qz, odom.qw);
    pose_with_cov["pose"] = std::move(pose);
    pose_with_cov["covariance"] = zeros_covariance();
    out["pose"] = std::move(pose_with_cov);
    Json twist_with_cov = Json::object();
    Json twist = Json::object();
    twist["linear"] = vector3_json(odom.linear_x, odom.linear_y, odom.linear_z);
    twist["angular"] = vector3_json(odom.angular_x, odom.angular_y, odom.angular_z);
    twist_with_cov["twist"] = std::move(twist);
    twist_with_cov["covariance"] = zeros_covariance();
    out["twist"] = std::move(twist_with_cov);
    return out;
  }
  out["sn"] = sn;
  out["stamp_ns"] = odom.stamp_ns;
  out["frame_id"] = odom.frame_id;
  out["child_frame_id"] = odom.child_frame_id;
  Json pose = Json::object();
  pose["position"] = vector3_json(odom.px, odom.py, odom.pz);
  pose["orientation"] = quaternion_json(odom.qx, odom.qy, odom.qz, odom.qw);
  out["pose"] = std::move(pose);
  Json twist = Json::object();
  twist["linear"] = vector3_json(odom.linear_x, odom.linear_y, odom.linear_z);
  twist["angular"] = vector3_json(odom.angular_x, odom.angular_y, odom.angular_z);
  out["twist"] = std::move(twist);
  return out;
}

Json tf_payload(Style style, const OdomSnapshot& odom, const std::string& sn) {
  Json transform = Json::object();
  transform["translation"] = vector3_json(odom.px, odom.py, odom.pz);
  transform["rotation"] = quaternion_json(odom.qx, odom.qy, odom.qz, odom.qw);
  Json out = Json::object();
  if (style == Style::Ros2) {
    Json entry = Json::object();
    entry["header"] = header_json(odom.stamp_ns, odom.frame_id);
    entry["child_frame_id"] = odom.child_frame_id;
    entry["transform"] = std::move(transform);
    Json transforms = Json::array();
    transforms.push_back(std::move(entry));
    out["transforms"] = std::move(transforms);
    return out;
  }
  out["sn"] = sn;
  out["stamp_ns"] = odom.stamp_ns;
  out["frame_id"] = odom.frame_id;
  out["child_frame_id"] = odom.child_frame_id;
  out["transform"] = std::move(transform);
  return out;
}

Json lidar_payload(Style style, const Json& raw, const std::string& sn) {
  const Json empty_object = Json::object();
  const Json& source = raw.is_object() ? raw : empty_object;
  std::string frame_id = "lidar_link";
  if (source.contains("frame_id") && source.at("frame_id").is_string() &&
      !source.at("frame_id").as_string().empty()) {
    frame_id = source.at("frame_id").as_string();
  }
  std::uint64_t stamp_ns = 0;
  if (source.contains("stamp_mono_ns") && source.at("stamp_mono_ns").is_number()) {
    stamp_ns = static_cast<std::uint64_t>(source.at("stamp_mono_ns").as_int64());
  } else if (source.contains("ts_mono_ns") && source.at("ts_mono_ns").is_number()) {
    stamp_ns = static_cast<std::uint64_t>(source.at("ts_mono_ns").as_int64());
  }
  Json points = Json::array();
  if (source.contains("points") && source.at("points").is_array()) {
    points = source.at("points");
  }
  const std::int64_t point_count = static_cast<std::int64_t>(points.size());
  std::int64_t source_points = point_count;
  if (source.contains("source_points") && source.at("source_points").is_number()) {
    source_points = source.at("source_points").as_int64();
  }
  Json out = Json::object();
  if (style == Style::Ros2) {
    out["header"] = header_json(stamp_ns, frame_id);
    out["frame_id"] = frame_id;
    out["height"] = static_cast<std::int64_t>(1);
    out["width"] = point_count;
    out["point_count"] = point_count;
    Json fields = Json::array();
    const char* axes[3] = {"x", "y", "z"};
    for (int i = 0; i < 3; ++i) {
      Json field = Json::object();
      field["name"] = axes[i];
      field["offset"] = static_cast<std::int64_t>(i * 4);
      field["datatype"] = static_cast<std::int64_t>(7);
      field["count"] = static_cast<std::int64_t>(1);
      fields.push_back(std::move(field));
    }
    out["fields"] = std::move(fields);
    out["is_bigendian"] = false;
    out["point_step"] = static_cast<std::int64_t>(12);
    out["row_step"] = point_count * 12;
    out["is_dense"] = true;
    out["points"] = points;
    return out;
  }
  out["sn"] = sn;
  out["stamp_ns"] = stamp_ns;
  out["frame_id"] = frame_id;
  out["point_count"] = point_count;
  out["source_points"] = source_points;
  out["points"] = points;
  return out;
}

Json system_state_payload(Style style, const SystemStateSnapshot& state) {
  Json out = Json::object();
  if (style == Style::Ros2) {
    out["header"] = header_json(state.stamp_ns, "");
  } else {
    out["stamp_ns"] = state.stamp_ns;
  }
  out["sn"] = state.sn;
  out["hardware_sku"] = state.hardware_sku;
  out["system_mode"] = state.system_mode;
  out["system_health"] = state.system_health;
  out["estop_latched"] = state.estop_latched;
  out["joint_count"] = static_cast<std::int64_t>(state.joint_count);
  out["group_count"] = static_cast<std::int64_t>(state.group_count);
  out["fault_count"] = static_cast<std::int64_t>(state.fault_count);
  return out;
}

Json action_payload(Style style, const ActionUpdate& update, const std::string& sn) {
  const std::uint64_t now = monotonic_now_ns();
  Json out = Json::object();
  if (style == Style::Ros2) {
    out["header"] = header_json(now, "");
  } else {
    out["sn"] = sn;
    out["stamp_ns"] = now;
  }
  out["goal_id"] = update.goal_id;
  out["action_id"] = update.action_id;
  out["status"] = update.status;
  out["progress_pct"] = update.progress_pct;
  out["detail"] = update.detail;
  if (update.kind == ActionEventKind::Result) {
    out["result"] = update.result.is_object() ? update.result : Json::object();
  }
  return out;
}

shidou::v1::JointAngleTarget parse_joint_target(const std::string& group, const Json& payload,
                                                Style /*style*/) {
  const std::string planning_group = normalize_group(group);
  if (!payload.is_object()) {
    throw invalid("joint target payload must be an object");
  }
  const Json* names = find_field(payload, {"name", "joint_names", "names"});
  if (names == nullptr) {
    throw invalid("joint target requires name or names");
  }
  const Json* positions = find_field(payload, {"position", "positions"});
  if (positions == nullptr) {
    throw invalid("joint target requires position or positions");
  }
  shidou::v1::JointAngleTarget target;
  target.planning_group = planning_group;
  target.sequence = optional_sequence(payload);
  target.joint_names = read_string_array(*names, "joint target names");
  target.positions = read_double_array(*positions, "joint target positions");
  if (target.joint_names.empty()) {
    throw invalid("joint target must name at least one joint");
  }
  if (target.joint_names.size() != target.positions.size()) {
    throw invalid("joint target names and positions must have the same length");
  }
  if (payload.contains("max_vel")) {
    target.max_vel = read_double_array(payload.at("max_vel"), "joint target max_vel");
    if (!target.max_vel.empty() && target.max_vel.size() != target.positions.size()) {
      throw invalid("joint target max_vel must match positions length");
    }
  }
  if (payload.contains("max_accel")) {
    target.max_accel = read_double_array(payload.at("max_accel"), "joint target max_accel");
    if (!target.max_accel.empty() && target.max_accel.size() != target.positions.size()) {
      throw invalid("joint target max_accel must match positions length");
    }
  }
  if (payload.contains("duration_sec")) {
    target.duration_sec = read_number(payload.at("duration_sec"), "joint target duration_sec");
    if (target.duration_sec < 0.0) {
      throw invalid("joint target duration_sec must not be negative");
    }
  }
  return target;
}

shidou::v1::CartesianTarget parse_cartesian_target(const std::string& group, const Json& payload,
                                                   Style /*style*/) {
  const std::string planning_group = normalize_group(group);
  if (!payload.is_object()) {
    throw invalid("cartesian target payload must be an object");
  }
  const Json* pose = find_field(payload, {"target_pose", "pose"});
  if (pose == nullptr) {
    throw invalid("cartesian target requires target_pose or pose");
  }
  shidou::v1::CartesianTarget target;
  target.planning_group = planning_group;
  target.sequence = optional_sequence(payload);
  target.base_frame = optional_string(payload, "base_frame", "base_link");
  target.ee_frame = optional_string(payload, "ee_frame", "ee_link");
  target.target_pose = parse_pose(*pose, "cartesian target_pose");
  if (payload.contains("feedforward_vel")) {
    target.feedforward_vel = parse_optional_twist(payload.at("feedforward_vel"), "feedforward_vel");
  } else if (payload.contains("feedforward")) {
    target.feedforward_vel = parse_optional_twist(payload.at("feedforward"), "feedforward");
  }
  target.velocity_scale = optional_number(payload, "velocity_scale", 0.5, "velocity_scale");
  if (target.velocity_scale <= 0.0 || target.velocity_scale > 10.0) {
    throw invalid("velocity_scale must be in (0, 10]");
  }
  return target;
}

ChassisCommand parse_twist(const Json& payload) {
  if (!payload.is_object()) {
    throw invalid("twist payload must be an object");
  }
  ChassisCommand command;
  double linear_y = 0.0;
  double linear_z = 0.0;
  double angular_x = 0.0;
  double angular_y = 0.0;
  if (payload.contains("linear") && !payload.at("linear").is_null()) {
    if (!payload.at("linear").is_object()) {
      throw invalid("twist.linear must be an object");
    }
    const Json& linear = payload.at("linear");
    command.vx = optional_number(linear, "x", 0.0, "twist.linear.x");
    linear_y = optional_number(linear, "y", 0.0, "twist.linear.y");
    linear_z = optional_number(linear, "z", 0.0, "twist.linear.z");
  }
  if (payload.contains("angular") && !payload.at("angular").is_null()) {
    if (!payload.at("angular").is_object()) {
      throw invalid("twist.angular must be an object");
    }
    const Json& angular = payload.at("angular");
    angular_x = optional_number(angular, "x", 0.0, "twist.angular.x");
    angular_y = optional_number(angular, "y", 0.0, "twist.angular.y");
    command.wz = optional_number(angular, "z", 0.0, "twist.angular.z");
  }
  const double eps = 1e-12;
  if (std::fabs(linear_y) > eps || std::fabs(linear_z) > eps || std::fabs(angular_x) > eps ||
      std::fabs(angular_y) > eps) {
    throw AdapterError("unsupported_twist",
                       "chassis twist supports only linear.x and angular.z");
  }
  return command;
}

shidou::v1::CartesianMoveMultiRequest parse_follow_goal(const Json& goal, Style /*style*/) {
  if (!goal.is_object()) {
    throw invalid("follow goal must be an object");
  }
  shidou::v1::CartesianMoveMultiRequest request;
  request.planning_group = normalize_planning_group(goal, "left_arm");
  request.base_frame = optional_string(goal, "base_frame", "base_link");
  request.ee_frame = optional_string(goal, "ee_frame", "ee_link");
  const double default_velocity_scale =
      optional_number(goal, "velocity_scale", 0.5, "velocity_scale");

  if (goal.contains("waypoints")) {
    const Json& waypoints = goal.at("waypoints");
    if (!waypoints.is_array() || waypoints.empty()) {
      throw invalid("waypoints must be a non-empty array");
    }
    for (std::size_t i = 0; i < waypoints.size(); ++i) {
      const Json& item = waypoints.at(i);
      const std::string prefix = "waypoints[" + std::to_string(i) + "]";
      if (!item.is_object()) {
        throw invalid(prefix + " must be an object");
      }
      const Json* pose = find_field(item, {"pose", "target_pose"});
      if (pose == nullptr) {
        throw invalid(prefix + " requires pose");
      }
      shidou::v1::CartesianWaypoint waypoint;
      waypoint.pose = parse_pose(*pose, prefix + ".pose");
      waypoint.blend_radius_m =
          optional_number(item, "blend_radius_m", 0.0, prefix + ".blend_radius_m");
      if (waypoint.blend_radius_m < 0.0) {
        throw invalid(prefix + ".blend_radius_m must not be negative");
      }
      waypoint.velocity_scale =
          optional_number(item, "velocity_scale", default_velocity_scale,
                          prefix + ".velocity_scale");
      if (waypoint.velocity_scale <= 0.0 || waypoint.velocity_scale > 10.0) {
        throw invalid(prefix + ".velocity_scale must be in (0, 10]");
      }
      request.waypoints.push_back(std::move(waypoint));
    }
  } else {
    const Json* pose = find_field(goal, {"target_pose", "pose"});
    if (pose == nullptr) {
      throw invalid("follow goal requires waypoints or target_pose");
    }
    if (default_velocity_scale <= 0.0 || default_velocity_scale > 10.0) {
      throw invalid("velocity_scale must be in (0, 10]");
    }
    shidou::v1::CartesianWaypoint waypoint;
    waypoint.pose = parse_pose(*pose, "target_pose");
    waypoint.blend_radius_m = optional_number(goal, "blend_radius_m", 0.0, "blend_radius_m");
    if (waypoint.blend_radius_m < 0.0) {
      throw invalid("blend_radius_m must not be negative");
    }
    waypoint.velocity_scale = default_velocity_scale;
    request.waypoints.push_back(std::move(waypoint));
  }
  request.accel_scale = optional_number(goal, "accel_scale", 1.0, "accel_scale");
  request.jerk_scale = optional_number(goal, "jerk_scale", 1.0, "jerk_scale");
  if (request.accel_scale <= 0.0 || request.accel_scale > 10.0) {
    throw invalid("accel_scale must be in (0, 10]");
  }
  if (request.jerk_scale <= 0.0 || request.jerk_scale > 10.0) {
    throw invalid("jerk_scale must be in (0, 10]");
  }
  request.check_env_collision = optional_bool(goal, "check_env_collision", true);
  return request;
}

}  // namespace shidou::bridge::codec
