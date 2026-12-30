#include "shidou_sdk/robot.hpp"

#include <chrono>
#include <thread>
#include <utility>

#include "mapping.hpp"

namespace shidou::sdk {
namespace {

std::string normalize_group(const std::string& group) {
  std::string key = group;
  std::size_t start = 0;
  std::size_t end = key.size();
  auto is_space = [](char ch) {
    return ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n';
  };
  while (start < end && is_space(key[start])) {
    ++start;
  }
  while (end > start && is_space(key[end - 1])) {
    --end;
  }
  key = key.substr(start, end - start);
  for (char& ch : key) {
    if (ch >= 'A' && ch <= 'Z') {
      ch = static_cast<char>(ch - 'A' + 'a');
    }
  }
  return key;
}

shidou::v1::JointAngleTarget make_joint_target(const std::string& group,
                                               const std::vector<double>& positions,
                                               const JointMoveOptions& options) {
  shidou::v1::JointAngleTarget target;
  target.planning_group = group;
  if (options.joint_names.empty()) {
    std::vector<std::string> canonical = mapping::joint_names_for_group(group);
    if (canonical.size() == positions.size()) {
      target.joint_names = std::move(canonical);
    }
  } else {
    target.joint_names = options.joint_names;
  }
  target.positions = positions;
  target.max_vel = options.max_vel;
  target.max_accel = options.max_accel;
  target.duration_sec = options.duration_s;
  target.velocities = options.velocities;
  target.effort_ff = options.effort_ff;
  target.kp = options.kp;
  target.kd = options.kd;
  target.max_torque = options.max_torque;
  target.gravity_comp = options.gravity_comp;
  return target;
}

std::string string_field(const Json& obj, const char* key) {
  if (!obj.is_object() || !obj.contains(key)) {
    return "";
  }
  const Json& value = obj.at(key);
  return value.is_string() ? value.as_string() : "";
}

}  // namespace

shidou::v1::Pose Pose::to_proto() const {
  shidou::v1::Pose out;
  shidou::v1::Vector3 pos;
  pos.x = x;
  pos.y = y;
  pos.z = z;
  shidou::v1::Quaternion ori;
  ori.x = qx;
  ori.y = qy;
  ori.z = qz;
  ori.w = qw;
  out.position = pos;
  out.orientation = ori;
  return out;
}

Pose Pose::from_json(const Json& payload) {
  Pose out;
  if (!payload.is_object()) {
    return out;
  }
  const Json& pose_obj = (payload.contains("pose") && payload.at("pose").is_object())
                             ? payload.at("pose")
                             : payload;
  const Json& pos = (pose_obj.contains("position") && pose_obj.at("position").is_object())
                        ? pose_obj.at("position")
                        : pose_obj;
  auto rd = [](const Json& obj, const char* key, double fallback) -> double {
    if (obj.is_object() && obj.contains(key) && obj.at(key).is_number()) {
      return obj.at(key).as_double();
    }
    return fallback;
  };
  out.x = rd(pos, "x", 0.0);
  out.y = rd(pos, "y", 0.0);
  out.z = rd(pos, "z", 0.0);
  if (pose_obj.contains("orientation") && pose_obj.at("orientation").is_object()) {
    const Json& ori = pose_obj.at("orientation");
    out.qx = rd(ori, "x", 0.0);
    out.qy = rd(ori, "y", 0.0);
    out.qz = rd(ori, "z", 0.0);
    out.qw = rd(ori, "w", 1.0);
  } else {
    out.qx = rd(pose_obj, "qx", 0.0);
    out.qy = rd(pose_obj, "qy", 0.0);
    out.qz = rd(pose_obj, "qz", 0.0);
    out.qw = rd(pose_obj, "qw", 1.0);
  }
  return out;
}

CommandResult CommandResult::from_payload(const Json& payload) {
  CommandResult result;
  result.ok = true;
  result.code = 0;
  result.data = payload.is_object() ? payload : Json::object();
  result.action_id = string_field(result.data, "action_id");
  result.message = string_field(result.data, "message");
  return result;
}

CommandResult CommandResult::from_error(const SdkError& err) {
  CommandResult result;
  result.ok = false;
  result.code = -1;
  result.message = err.what();
  result.data = Json::object();
  if (const auto* status = dynamic_cast<const StatusError*>(&err)) {
    result.code = static_cast<std::int32_t>(status->code());
    if (status->payload().is_object()) {
      result.data = status->payload();
    }
  }
  return result;
}

// ---------------------------------------------------------------------------
// GroupController
// ---------------------------------------------------------------------------

GroupController::GroupController(Robot& robot, std::string group)
    : owner_(robot), group_(std::move(group)) {}

CommandResult GroupController::enable(const std::string& mode, double timeout_s) {
  return owner_.run([this, &mode, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_, mode);
    return owner_.client().enable_motion(*lease, mode, timeout_s);
  });
}

CommandResult GroupController::disable(bool immediate, double timeout_s) {
  return owner_.run([this, immediate, timeout_s] {
    return owner_.client().disable_motion_group(group_, immediate, timeout_s);
  });
}

CommandResult GroupController::stop(double timeout_s) {
  return owner_.run([this, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().stop_group(*lease, group_, timeout_s);
  });
}

CommandResult GroupController::switch_mode(const std::string& mode, double timeout_s) {
  return owner_.run([this, &mode, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().switch_mode(*lease, group_, mode, timeout_s);
  });
}

GroupStatus GroupController::status(double timeout_s) {
  GroupStatus out;
  out.group = group_;
  const shidou::v1::RobotGlobalState global = owner_.state(timeout_s);
  if (!global.motion.has_value()) {
    return out;
  }
  auto find_status = [&](const std::string& target) -> std::optional<GroupStatus> {
    for (const auto& entry : global.motion->groups) {
      if (normalize_group(entry.group_name) == target) {
        GroupStatus st;
        st.group = target;
        st.state = group_state_name(entry.state);
        st.active_mode = control_mode_name(entry.active_mode);
        st.fault_code = entry.active_fault_code;
        st.fault_short = entry.active_fault_short;
        st.enabled = entry.state == shidou::v1::GroupState::GROUP_STATE_ENABLING ||
                     entry.state == shidou::v1::GroupState::GROUP_STATE_HOLD ||
                     entry.state == shidou::v1::GroupState::GROUP_STATE_RUNNING ||
                     entry.state == shidou::v1::GroupState::GROUP_STATE_STOPPING;
        st.faulted = entry.state == shidou::v1::GroupState::GROUP_STATE_GROUP_FAULT ||
                     entry.active_fault_code != 0;
        return st;
      }
    }
    return std::nullopt;
  };
  if (auto direct = find_status(group_); direct.has_value()) {
    return *direct;
  }
  if (group_ == "dual_arm") {
    const auto left = find_status("left_arm");
    const auto right = find_status("right_arm");
    if (!left.has_value() || !right.has_value()) {
      return out;
    }
    if (left->state == "GROUP_FAULT" || right->state == "GROUP_FAULT") {
      out.state = "GROUP_FAULT";
    } else if (left->state == "STOPPING" || right->state == "STOPPING") {
      out.state = "STOPPING";
    } else if (left->state == "ENABLING" || right->state == "ENABLING") {
      out.state = "ENABLING";
    } else if (left->state == "RUNNING" || right->state == "RUNNING") {
      out.state = "RUNNING";
    } else if (left->state == "HOLD" && right->state == "HOLD") {
      out.state = "HOLD";
    } else if (left->state == "DISABLED" && right->state == "DISABLED") {
      out.state = "DISABLED";
    } else {
      out.state = left->state;
    }
    out.active_mode = left->active_mode == right->active_mode ? left->active_mode : "MIXED";
    out.fault_code = left->fault_code != 0 ? left->fault_code : right->fault_code;
    out.fault_short = !left->fault_short.empty() ? left->fault_short : right->fault_short;
    out.enabled = left->enabled && right->enabled;
    out.faulted = left->faulted || right->faulted;
  }
  return out;
}

std::optional<RobotClient::GroupCapability> GroupController::capabilities(double timeout_s) {
  return owner_.capabilities(timeout_s).group(group_);
}

CommandResult GroupController::clear_fault(const std::string& reason, double timeout_s) {
  return owner_.run([this, &reason, timeout_s] {
    return owner_.client().clear_group_fault(group_, reason, timeout_s);
  });
}

void GroupController::release_control() { owner_.release_control(group_); }

// ---------------------------------------------------------------------------
// ArmController
// ---------------------------------------------------------------------------

ArmController::ArmController(Robot& robot, std::string group)
    : GroupController(robot, std::move(group)) {}

void ArmController::set_impedance(const ArmImpedance& impedance) { impedance_ = impedance; }

void ArmController::clear_impedance() { impedance_ = ArmImpedance{}; }

CommandResult ArmController::move_joints(const std::vector<double>& positions,
                                         const JointMoveOptions& options) {
  JointMoveOptions effective = options;
  if (effective.kp.empty() && !impedance_.kp.empty()) effective.kp = impedance_.kp;
  if (effective.kd.empty() && !impedance_.kd.empty()) effective.kd = impedance_.kd;
  if (!effective.gravity_comp.has_value() && impedance_.gravity_comp.has_value()) {
    effective.gravity_comp = impedance_.gravity_comp;
  }
  CommandResult res = owner_.run([this, &positions, &effective] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    shidou::v1::JointAngleTarget target = make_joint_target(group_, positions, effective);
    return owner_.client().move_joints(*lease, target, group_, effective.timeout_s);
  });
  if (effective.wait && res.ok && !res.action_id.empty()) {
    return owner_.wait_action(res.action_id, effective.wait_timeout_s);
  }
  return res;
}

CommandResult ArmController::stream_joints(const std::vector<double>& positions,
                                           const JointMoveOptions& options) {
  JointMoveOptions effective = options;
  if (effective.kp.empty() && !impedance_.kp.empty()) effective.kp = impedance_.kp;
  if (effective.kd.empty() && !impedance_.kd.empty()) effective.kd = impedance_.kd;
  if (!effective.gravity_comp.has_value() && impedance_.gravity_comp.has_value()) {
    effective.gravity_comp = impedance_.gravity_comp;
  }
  return owner_.run([this, &positions, &effective] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    shidou::v1::JointAngleTarget target = make_joint_target(group_, positions, effective);
    if (effective.nowait) {
      return owner_.client().stream_joints_nowait(*lease, target, group_);
    }
    return owner_.client().stream_joints(*lease, target, group_, effective.timeout_s);
  });
}

CommandResult ArmController::stream_joints_nowait(const std::vector<double>& positions,
                                                  const JointMoveOptions& options) {
  JointMoveOptions effective = options;
  effective.nowait = true;
  return stream_joints(positions, effective);
}

std::vector<double> ArmController::current_joints(bool fresh, double timeout_s) {
  return owner_.joint_feedback_field(group_, "position", fresh, timeout_s);
}

std::vector<double> ArmController::current_velocities(bool fresh, double timeout_s) {
  return owner_.joint_feedback_field(group_, "velocity", fresh, timeout_s);
}

std::vector<double> ArmController::current_torques(bool fresh, double timeout_s) {
  return owner_.joint_feedback_field(group_, "torque", fresh, timeout_s);
}

Pose ArmController::current_pose(const std::string& base_frame, const std::string& ee_frame,
                                 double timeout_s) {
  if (group_ == "dual_arm") {
    throw SdkError(
        "dual_arm does not support single-TCP Cartesian operations; use left_arm or right_arm");
  }
  return Pose::from_json(owner_.client().get_tcp_pose(group_, base_frame, ee_frame, timeout_s));
}

Pose ArmController::fk(const std::vector<double>& positions, const std::string& base_frame,
                       const std::string& ee_frame, double timeout_s) {
  if (group_ == "dual_arm") {
    throw SdkError(
        "dual_arm does not support single-TCP Cartesian operations; use left_arm or right_arm");
  }
  return Pose::from_json(
      owner_.client().compute_fk(group_, positions, base_frame, ee_frame, timeout_s));
}

IkSolution ArmController::ik(const Pose& pose, const std::vector<double>& seed,
                             const std::string& base_frame, const std::string& ee_frame,
                             double timeout_s) {
  if (group_ == "dual_arm") {
    throw SdkError(
        "dual_arm does not support single-TCP Cartesian operations; use left_arm or right_arm");
  }
  const Json payload =
      owner_.client().compute_ik(group_, pose.to_proto(), seed, base_frame, ee_frame, timeout_s);
  IkSolution out;
  if (!payload.is_object()) {
    return out;
  }
  out.ok = !payload.contains("ok") || (payload.at("ok").is_bool() && payload.at("ok").as_bool());
  if (payload.contains("positions") && payload.at("positions").is_array()) {
    for (const Json& v : payload.at("positions").as_array()) {
      if (v.is_number()) out.positions.push_back(v.as_double());
    }
  }
  if (payload.contains("joint_names") && payload.at("joint_names").is_array()) {
    for (const Json& v : payload.at("joint_names").as_array()) {
      if (v.is_string()) out.joint_names.push_back(v.as_string());
    }
  }
  if (payload.contains("iterations") && payload.at("iterations").is_number()) {
    const std::int64_t it = payload.at("iterations").as_int64();
    out.iterations = it > 0 ? static_cast<std::uint32_t>(it) : 0;
  }
  if (payload.contains("pos_error_m") && payload.at("pos_error_m").is_number()) {
    out.pos_error_m = payload.at("pos_error_m").as_double();
  }
  if (payload.contains("ori_error_rad") && payload.at("ori_error_rad").is_number()) {
    out.ori_error_rad = payload.at("ori_error_rad").as_double();
  }
  out.message = string_field(payload, "message");
  return out;
}

CommandResult ArmController::move_joints_relative(const std::vector<double>& deltas,
                                                  const JointMoveOptions& options) {
  std::vector<double> cur = current_joints(true, options.timeout_s);
  if (deltas.size() != cur.size()) {
    SdkError err("deltas length (" + std::to_string(deltas.size()) +
                 ") must match joint count (" + std::to_string(cur.size()) + ")");
    if (owner_.options_.throw_on_error) {
      throw err;
    }
    return CommandResult::from_error(err);
  }
  for (std::size_t i = 0; i < cur.size(); ++i) {
    cur[i] += deltas[i];
  }
  return move_joints(cur, options);
}

CommandResult ArmController::move_pose_relative(double dx, double dy, double dz,
                                                const PoseMoveOptions& options) {
  if (group_ == "dual_arm") {
    return owner_.run([]() -> Json {
      throw SdkError(
          "dual_arm does not support single-TCP Cartesian operations; use left_arm or right_arm");
    });
  }
  Pose cur = current_pose(options.base_frame, options.ee_frame, options.timeout_s);
  cur.x += dx;
  cur.y += dy;
  cur.z += dz;
  return move_pose(cur, options);
}

CommandResult ArmController::move_preset(const std::string& preset, double speed,
                                         double timeout_s, bool wait, double wait_timeout_s) {
  CommandResult res = owner_.run([this, &preset, speed, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().move_preset(*lease, group_, preset, speed, timeout_s);
  });
  if (wait && res.ok && !res.action_id.empty()) {
    return owner_.wait_action(res.action_id, wait_timeout_s);
  }
  return res;
}

CommandResult ArmController::move_pose(const Pose& pose, const PoseMoveOptions& options) {
  if (group_ == "dual_arm") {
    return owner_.run([]() -> Json {
      throw SdkError(
          "dual_arm does not support single-TCP Cartesian operations; use left_arm or right_arm");
    });
  }
  CommandResult res = owner_.run([this, &pose, &options] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    shidou::v1::CartesianMoveSingleRequest req;
    req.planning_group = group_;
    req.base_frame = options.base_frame;
    req.ee_frame = options.ee_frame;
    req.target_pose = pose.to_proto();
    req.motion_type = options.motion_type;
    req.velocity_scale = options.speed;
    req.accel_scale = options.accel;
    req.check_env_collision = options.check_env_collision;
    return owner_.client().move_pose(*lease, req, options.timeout_s);
  });
  if (options.wait && res.ok && !res.action_id.empty()) {
    return owner_.wait_action(res.action_id, options.wait_timeout_s);
  }
  return res;
}

CommandResult ArmController::move_pose(double x, double y, double z, double qx, double qy,
                                       double qz, double qw, const PoseMoveOptions& options) {
  return move_pose(Pose{x, y, z, qx, qy, qz, qw}, options);
}

CommandResult ArmController::move_waypoints(const std::vector<Waypoint>& waypoints,
                                            const WaypointMoveOptions& options) {
  if (group_ == "dual_arm") {
    return owner_.run([]() -> Json {
      throw SdkError(
          "dual_arm does not support single-TCP Cartesian operations; use left_arm or right_arm");
    });
  }
  CommandResult res = owner_.run([this, &waypoints, &options] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    shidou::v1::CartesianMoveMultiRequest req;
    req.planning_group = group_;
    req.base_frame = options.base_frame;
    req.ee_frame = options.ee_frame;
    req.accel_scale = options.accel;
    req.jerk_scale = options.jerk;
    req.check_env_collision = options.check_env_collision;
    req.waypoints.reserve(waypoints.size());
    for (const Waypoint& wp : waypoints) {
      shidou::v1::CartesianWaypoint item;
      item.pose = wp.pose.to_proto();
      item.blend_radius_m = wp.blend_radius_m;
      item.velocity_scale = wp.velocity_scale;
      req.waypoints.push_back(std::move(item));
    }
    return owner_.client().move_waypoints(*lease, req, options.timeout_s);
  });
  if (options.wait && res.ok && !res.action_id.empty()) {
    return owner_.wait_action(res.action_id, options.wait_timeout_s);
  }
  return res;
}

CommandResult ArmController::stream_pose(const Pose& pose, const std::string& base_frame,
                                         const std::string& ee_frame, double speed,
                                         double timeout_s) {
  if (group_ == "dual_arm") {
    return owner_.run([]() -> Json {
      throw SdkError(
          "dual_arm does not support single-TCP Cartesian operations; use left_arm or right_arm");
    });
  }
  return owner_.run([this, &pose, &base_frame, &ee_frame, speed, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    shidou::v1::CartesianTarget target;
    target.planning_group = group_;
    target.base_frame = base_frame;
    target.ee_frame = ee_frame;
    target.target_pose = pose.to_proto();
    target.velocity_scale = speed;
    return owner_.client().stream_pose(*lease, target, group_, timeout_s);
  });
}

CommandResult ArmController::stream_pose_nowait(const Pose& pose,
                                                const std::string& base_frame,
                                                const std::string& ee_frame,
                                                double speed) {
  if (group_ == "dual_arm") {
    return owner_.run([]() -> Json {
      throw SdkError(
          "dual_arm does not support single-TCP Cartesian operations; use left_arm or right_arm");
    });
  }
  return owner_.run([this, &pose, &base_frame, &ee_frame, speed] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    shidou::v1::CartesianTarget target;
    target.planning_group = group_;
    target.base_frame = base_frame;
    target.ee_frame = ee_frame;
    target.target_pose = pose.to_proto();
    target.velocity_scale = speed;
    return owner_.client().stream_pose_nowait(*lease, target, group_);
  });
}

CommandResult ArmController::enter_teach(double damping_scale, double timeout_s) {
  return owner_.run([this, damping_scale, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().enter_teach(*lease, group_, damping_scale, timeout_s);
  });
}

CommandResult ArmController::exit_teach(double timeout_s) {
  return owner_.run([this, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().exit_teach(*lease, group_, timeout_s);
  });
}

CommandResult ArmController::enter_servo(const std::string& ee_frame, double max_linear_vel,
                                         double max_angular_vel, double timeout_s) {
  if (group_ == "dual_arm") {
    return owner_.run([]() -> Json {
      throw SdkError(
          "dual_arm does not support single-TCP Cartesian operations; use left_arm or right_arm");
    });
  }
  return owner_.run([this, &ee_frame, max_linear_vel, max_angular_vel, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().enter_servo(*lease, group_, ee_frame, max_linear_vel,
                                       max_angular_vel, timeout_s);
  });
}

CommandResult ArmController::exit_servo(const std::string& ee_frame, double timeout_s) {
  if (group_ == "dual_arm") {
    return owner_.run([]() -> Json {
      throw SdkError(
          "dual_arm does not support single-TCP Cartesian operations; use left_arm or right_arm");
    });
  }
  return owner_.run([this, &ee_frame, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().exit_servo(*lease, group_, ee_frame, timeout_s);
  });
}

CommandResult ArmController::enter_damping(double kd, double timeout_s) {
  return owner_.run([this, kd, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().enter_damping(*lease, group_, kd, timeout_s);
  });
}

CommandResult ArmController::exit_damping(double timeout_s) {
  return owner_.run([this, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().exit_damping(*lease, group_, timeout_s);
  });
}

CommandResult ArmController::safe_disable(double damping_s, double kd, double timeout_s) {
  CommandResult damp_res = enter_damping(kd, timeout_s);
  if (!damp_res.ok) {
    return damp_res;
  }
  if (damping_s > 0.0) {
    const auto duration = std::chrono::duration<double>(damping_s);
    std::this_thread::sleep_for(
        std::chrono::duration_cast<std::chrono::milliseconds>(duration));
  }
  return disable(false, timeout_s);
}

CommandResult ArmController::enter_policy(const std::string& app_id, double timeout_s) {
  return owner_.run([this, &app_id, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().enter_policy(*lease, group_, app_id, timeout_s);
  });
}

CommandResult ArmController::exit_policy(const std::string& app_id, double timeout_s) {
  return owner_.run([this, &app_id, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().exit_policy(*lease, group_, app_id, timeout_s);
  });
}

CommandResult ArmController::set_mode(const std::string& mode, const ModeSwitchOptions& options) {
  const std::string key = normalize_group(mode);
  if (key == "position" || key == "normal" || key == "hold") {
    return stop(options.timeout_s);
  }
  if (key == "teach") {
    return enter_teach(options.damping_scale, options.timeout_s);
  }
  if (key == "servo") {
    return enter_servo(options.ee_frame, options.max_linear_vel, options.max_angular_vel,
                       options.timeout_s);
  }
  if (key == "damping") {
    return enter_damping(options.kd, options.timeout_s);
  }
  if (key == "policy") {
    return enter_policy(options.app_id, options.timeout_s);
  }
  SdkError err("unsupported arm mode: " + mode);
  if (owner_.options_.throw_on_error) {
    throw err;
  }
  return CommandResult::from_error(err);
}

// ---------------------------------------------------------------------------
// DualArmController / GripperController / LiftController / ChassisController
// ---------------------------------------------------------------------------

DualArmController::DualArmController(Robot& robot) : GroupController(robot, "dual_arm") {}

CommandResult DualArmController::move_joints(const std::vector<double>& left_positions,
                                             const std::vector<double>& right_positions,
                                             const JointMoveOptions& options) {
  std::vector<double> combined = left_positions;
  combined.insert(combined.end(), right_positions.begin(), right_positions.end());
  CommandResult res = owner_.run([this, &combined, &options] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    shidou::v1::JointAngleTarget target = make_joint_target(group_, combined, options);
    return owner_.client().move_joints(*lease, target, group_, options.timeout_s);
  });
  if (options.wait && res.ok && !res.action_id.empty()) {
    return owner_.wait_action(res.action_id, options.wait_timeout_s);
  }
  return res;
}

CommandResult DualArmController::stream_joints(const std::vector<double>& left_positions,
                                               const std::vector<double>& right_positions,
                                               const JointMoveOptions& options) {
  std::vector<double> combined = left_positions;
  combined.insert(combined.end(), right_positions.begin(), right_positions.end());
  return owner_.run([this, &combined, &options] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    shidou::v1::JointAngleTarget target = make_joint_target(group_, combined, options);
    if (options.nowait) {
      return owner_.client().stream_joints_nowait(*lease, target, group_);
    }
    return owner_.client().stream_joints(*lease, target, group_, options.timeout_s);
  });
}

CommandResult DualArmController::stream_joints_nowait(const std::vector<double>& left_positions,
                                                      const std::vector<double>& right_positions,
                                                      const JointMoveOptions& options) {
  JointMoveOptions effective = options;
  effective.nowait = true;
  return stream_joints(left_positions, right_positions, effective);
}

CommandResult DualArmController::move_preset(const std::string& preset, double speed,
                                             double timeout_s, bool wait, double wait_timeout_s) {
  CommandResult res = owner_.run([this, &preset, speed, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().move_preset(*lease, group_, preset, speed, timeout_s);
  });
  if (wait && res.ok && !res.action_id.empty()) {
    return owner_.wait_action(res.action_id, wait_timeout_s);
  }
  return res;
}

std::vector<double> DualArmController::current_joints(bool fresh, double timeout_s) {
  return owner_.joint_feedback_field(group_, "position", fresh, timeout_s);
}

std::vector<double> DualArmController::current_velocities(bool fresh, double timeout_s) {
  return owner_.joint_feedback_field(group_, "velocity", fresh, timeout_s);
}

std::vector<double> DualArmController::current_torques(bool fresh, double timeout_s) {
  return owner_.joint_feedback_field(group_, "torque", fresh, timeout_s);
}

GripperController::GripperController(Robot& robot) : GroupController(robot, "grippers") {}

CommandResult GripperController::set_position(double position, const GripperOptions& options) {
  CommandResult res = owner_.run([this, position, &options] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    shidou::v1::SetGripperRequest req;
    req.side = options.side;
    req.position = position;
    req.max_effort = options.max_effort;
    req.max_vel = options.max_vel;
    return owner_.client().set_gripper(*lease, req, options.timeout_s);
  });
  if (options.wait && res.ok && !res.action_id.empty()) {
    return owner_.wait_action(res.action_id, options.wait_timeout_s);
  }
  return res;
}

CommandResult GripperController::open(const GripperOptions& options) {
  return set_position(1.0, options);
}

CommandResult GripperController::close(const GripperOptions& options) {
  return set_position(0.0, options);
}

std::map<std::string, double> GripperController::current_positions(bool fresh, double timeout_s) {
  std::map<std::string, double> out;
  const Json snap = owner_.snapshot(fresh, timeout_s);
  const Json* joints = nullptr;
  if (snap.is_object() && snap.contains("motion") && snap.at("motion").is_object() &&
      snap.at("motion").contains("joints") && snap.at("motion").at("joints").is_array()) {
    joints = &snap.at("motion").at("joints");
  } else if (snap.is_object() && snap.contains("joints") && snap.at("joints").is_array()) {
    joints = &snap.at("joints");
  }
  if (joints == nullptr) {
    return out;
  }
  for (const Json& item : joints->as_array()) {
    if (!item.is_object()) continue;
    const std::string jname = normalize_group(string_field(item, "joint_name"));
    if (jname.find("gripper") == std::string::npos) continue;
    const double pos = (item.contains("position") && item.at("position").is_number())
                           ? item.at("position").as_double()
                           : 0.0;
    if (jname.find("left") != std::string::npos) {
      out["left"] = pos;
    } else if (jname.find("right") != std::string::npos) {
      out["right"] = pos;
    }
  }
  return out;
}

double GripperController::current_position(const std::string& side, bool fresh, double timeout_s) {
  const auto positions = current_positions(fresh, timeout_s);
  const std::string key = normalize_group(side);
  auto it = positions.find(key);
  return it != positions.end() ? it->second : 0.0;
}

CommandResult GripperController::enter_damping(double kd, double timeout_s) {
  return owner_.run([this, kd, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().enter_damping(*lease, group_, kd, timeout_s);
  });
}

CommandResult GripperController::exit_damping(double timeout_s) {
  return owner_.run([this, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().exit_damping(*lease, group_, timeout_s);
  });
}

CommandResult GripperController::safe_disable(double damping_s, double kd, double timeout_s) {
  CommandResult damp_res = enter_damping(kd, timeout_s);
  if (!damp_res.ok) {
    return damp_res;
  }
  if (damping_s > 0.0) {
    const auto duration = std::chrono::duration<double>(damping_s);
    std::this_thread::sleep_for(
        std::chrono::duration_cast<std::chrono::milliseconds>(duration));
  }
  return disable(false, timeout_s);
}

LiftController::LiftController(Robot& robot) : GroupController(robot, "lift") {}

CommandResult LiftController::move_to(double height_m, double max_vel, double timeout_s,
                                      bool wait, double wait_timeout_s) {
  CommandResult res = owner_.run([this, height_m, max_vel, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().set_lift(*lease, height_m, max_vel, timeout_s);
  });
  if (wait && res.ok && !res.action_id.empty()) {
    return owner_.wait_action(res.action_id, wait_timeout_s);
  }
  return res;
}

double LiftController::current_height(bool fresh, double timeout_s) {
  const Json snap = owner_.snapshot(fresh, timeout_s);
  const Json* joints = nullptr;
  if (snap.is_object() && snap.contains("motion") && snap.at("motion").is_object() &&
      snap.at("motion").contains("joints") && snap.at("motion").at("joints").is_array()) {
    joints = &snap.at("motion").at("joints");
  } else if (snap.is_object() && snap.contains("joints") && snap.at("joints").is_array()) {
    joints = &snap.at("joints");
  }
  if (joints == nullptr) {
    return 0.0;
  }
  for (const Json& item : joints->as_array()) {
    if (!item.is_object()) continue;
    const std::string jname = normalize_group(string_field(item, "joint_name"));
    if (jname.find("lift") != std::string::npos || jname.find("pushrod") != std::string::npos) {
      return (item.contains("position") && item.at("position").is_number())
                 ? item.at("position").as_double()
                 : 0.0;
    }
  }
  return 0.0;
}

ChassisController::ChassisController(Robot& robot) : GroupController(robot, "chassis") {}

CommandResult ChassisController::stream_velocity(double vx, double wz, std::uint32_t hold_ms,
                                                 double timeout_s, bool nowait) {
  return owner_.run([this, vx, wz, hold_ms, timeout_s, nowait] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    if (nowait) {
      return owner_.client().stream_chassis_velocity_nowait(*lease, vx, wz, hold_ms);
    }
    return owner_.client().stream_chassis_velocity(*lease, vx, wz, hold_ms, timeout_s);
  });
}

CommandResult ChassisController::stream_velocity_nowait(double vx, double wz, std::uint32_t hold_ms) {
  return stream_velocity(vx, wz, hold_ms, 5.0, true);
}

Pose ChassisController::current_pose(bool fresh, double timeout_s) {
  const Json snap = owner_.snapshot(fresh, timeout_s);
  if (snap.is_object()) {
    for (const char* key : {"nav_pose", "chassis_pose", "odom"}) {
      if (snap.contains(key) && snap.at(key).is_object()) {
        return Pose::from_json(snap.at(key));
      }
    }
  }
  return Pose{};
}

CommandResult ChassisController::stop(double timeout_s) {
  return stream_velocity(0.0, 0.0, 0, timeout_s);
}

// ---------------------------------------------------------------------------
// Robot
// ---------------------------------------------------------------------------

std::unique_ptr<Robot> Robot::connect() { return connect(RobotOptions{}); }

std::unique_ptr<Robot> Robot::connect(const std::string& host) {
  RobotOptions options;
  options.connect.host = host;
  return connect(options);
}

std::unique_ptr<Robot> Robot::connect(const std::string& host, std::uint16_t port) {
  RobotOptions options;
  options.connect.host = host;
  options.connect.port = port;
  return connect(options);
}

std::unique_ptr<Robot> Robot::connect(const ConnectOptions& connect_options) {
  RobotOptions options;
  options.connect = connect_options;
  return connect(options);
}

std::unique_ptr<Robot> Robot::connect(const RobotOptions& options) {
  std::unique_ptr<RobotClient> client = RobotClient::connect(options.connect);
  return std::make_unique<Robot>(std::move(client), options);
}

Robot::Robot(std::unique_ptr<RobotClient> client, const RobotOptions& options)
    : owned_client_(std::move(client)),
      client_(owned_client_.get()),
      options_(options),
      left_arm_(*this, "left_arm"),
      right_arm_(*this, "right_arm"),
      dual_arm_(*this),
      gripper_(*this),
      lift_(*this),
      chassis_(*this) {
  if (client_ == nullptr) {
    throw SdkError("Robot requires a non-null RobotClient");
  }
  if (options_.enable_state_cache) {
    enable_state_cache();
  }
}

Robot::Robot(RobotClient& client, const RobotOptions& options)
    : client_(&client),
      options_(options),
      left_arm_(*this, "left_arm"),
      right_arm_(*this, "right_arm"),
      dual_arm_(*this),
      gripper_(*this),
      lift_(*this),
      chassis_(*this) {
  if (options_.enable_state_cache) {
    enable_state_cache();
  }
}

Robot::~Robot() {
  try {
    close();
  } catch (...) {
  }
}

bool Robot::is_connected() const { return !closed_ && client_ != nullptr && client_->is_connected(); }
std::string Robot::sn() const { return client_ != nullptr ? client_->sn() : ""; }
std::string Robot::role() const { return client_ != nullptr ? client_->role() : ""; }
std::string Robot::session_id() const { return client_ != nullptr ? client_->session_id() : ""; }
std::uint32_t Robot::protocol_major() const {
  return client_ != nullptr ? client_->protocol_major() : 0;
}
std::string Robot::schema_hash() const { return client_ != nullptr ? client_->schema_hash() : ""; }
std::string Robot::spec_semver() const { return client_ != nullptr ? client_->spec_semver() : ""; }

ArmController Robot::arm(const std::string& group) {
  const std::string name = normalize_group(group);
  if (name != "left_arm" && name != "right_arm" && name != "dual_arm") {
    throw SdkError("arm() only accepts 'left_arm', 'right_arm', or 'dual_arm', got '" + group +
                   "'");
  }
  return ArmController(*this, name);
}

std::shared_ptr<LeaseGuard> Robot::ensure_lease(const std::string& group,
                                                const std::string& mode) {
  const std::string name = normalize_group(group);
  const std::uint32_t mask = mapping::group_mask_from_name(name);
  {
    std::lock_guard<std::mutex> lock(lease_mutex_);
    auto it = leases_.find(name);
    if (it != leases_.end() && it->second && it->second->is_active() && !it->second->is_released()) {
      return it->second;
    }
  }
  // Acquire without silently enabling motors; release the mutex across the RPC.
  LeaseOptions opts;
  opts.group_mask = mask;
  opts.groups = {name};
  opts.mode = mode.empty() ? options_.default_mode : mode;
  opts.delegated = options_.delegated;
  opts.ttl_ms = options_.lease_ttl_ms;
  opts.stop_before_release = options_.stop_before_release;
  opts.renew_interval_s = options_.renew_interval_s;
  std::shared_ptr<LeaseGuard> acquired(client_->acquire_control(opts));

  std::shared_ptr<LeaseGuard> discarded;
  std::shared_ptr<LeaseGuard> active;
  {
    std::lock_guard<std::mutex> lock(lease_mutex_);
    auto it = leases_.find(name);
    if (it != leases_.end() && it->second && it->second->is_active() && !it->second->is_released()) {
      active = it->second;
      discarded = std::move(acquired);
    } else {
      leases_[name] = acquired;
      active = std::move(acquired);
    }
  }
  if (discarded) {
    try {
      discarded->release();
    } catch (...) {
    }
  }
  return active;
}

CommandResult Robot::run(const std::function<Json()>& fn) {
  try {
    return CommandResult::from_payload(fn());
  } catch (const SdkError& exc) {
    if (options_.throw_on_error) {
      throw;
    }
    return CommandResult::from_error(exc);
  }
}

CommandResult Robot::estop(const std::string& reason, double timeout_s) {
  return run([this, &reason, timeout_s] { return client_->estop(reason, timeout_s); });
}

CommandResult Robot::clear_fault(const std::string& reason, double timeout_s) {
  return run([this, &reason, timeout_s] { return client_->clear_fault(reason, timeout_s); });
}

CommandResult Robot::disable_all(bool immediate, double timeout_s) {
  return run([this, immediate, timeout_s] {
    return client_->disable_motion_mask(0, immediate, timeout_s);
  });
}

CommandResult Robot::stop_all(double timeout_s) {
  return run([this, timeout_s] {
    std::shared_ptr<LeaseGuard> lease;
    {
      std::lock_guard<std::mutex> lock(lease_mutex_);
      for (const auto& entry : leases_) {
        if (entry.second && entry.second->is_active() && !entry.second->is_released()) {
          lease = entry.second;
          break;
        }
      }
    }
    if (!lease) {
      lease = ensure_lease("left_arm");
    }
    return client_->stop_group(*lease, "", timeout_s);
  });
}

CommandResult Robot::enter_maintenance(const std::string& submode, const std::string& reason,
                                       double timeout_s) {
  return run([this, &submode, &reason, timeout_s] {
    return client_->enter_maintenance(submode, reason, timeout_s);
  });
}

CommandResult Robot::exit_maintenance(double timeout_s) {
  return run([this, timeout_s] { return client_->exit_maintenance(timeout_s); });
}

bool Robot::is_estopped(double timeout_s) {
  const Json snap = snapshot(timeout_s);
  return snap.is_object() && snap.contains("estop_latched") && snap.at("estop_latched").is_bool() &&
         snap.at("estop_latched").as_bool();
}

bool Robot::is_ready(double timeout_s) {
  const shidou::v1::RobotGlobalState global = state(timeout_s);
  return global.system_health == shidou::v1::SystemHealth::SYSTEM_HEALTH_READY ||
         global.system_health == shidou::v1::SystemHealth::SYSTEM_HEALTH_ACTIVE;
}

CommandResult Robot::action_status(const std::string& action_id, double timeout_s) {
  return run([this, &action_id, timeout_s] {
    return client_->get_action_status(action_id, timeout_s);
  });
}

CommandResult Robot::wait_action(const std::string& action_id, double timeout_s,
                                 double poll_interval_s) {
  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                            std::chrono::duration<double>(std::max(0.0, timeout_s)));
  std::string last_state;
  while (true) {
    const auto now = std::chrono::steady_clock::now();
    const double rem_s = std::chrono::duration<double>(deadline - now).count();
    const double rpc_timeout = std::max(0.2, std::min(5.0, rem_s));
    CommandResult res = action_status(action_id, rpc_timeout);
    if (!res.ok) {
      return res;
    }
    std::string raw_state = string_field(res.data, "state");
    if (raw_state.empty()) {
      raw_state = string_field(res.data, "status");
    }
    std::string state;
    state.reserve(raw_state.size());
    for (char ch : raw_state) {
      if (ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n') continue;
      state.push_back(ch >= 'a' && ch <= 'z' ? static_cast<char>(ch - 'a' + 'A') : ch);
    }
    const std::string prefix = "ACTION_STATE_";
    if (state.rfind(prefix, 0) == 0) {
      state.erase(0, prefix.size());
    }
    last_state = state;
    if (state == "SUCCEEDED" || state == "DONE" || state == "COMPLETED") {
      res.ok = true;
      res.code = 0;
      res.action_id = action_id;
      if (res.message.empty()) {
        res.message = state;
      }
      return res;
    }
    if (state == "FAILED" || state == "CANCELED" || state == "CANCELLED" || state == "ABORTED" ||
        state == "REJECTED") {
      SdkError err("action " + action_id + " ended in state " + state);
      if (options_.throw_on_error) {
        throw err;
      }
      CommandResult out = CommandResult::from_error(err);
      out.action_id = action_id;
      out.data = res.data;
      return out;
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      TimeoutError err("timed out waiting for action " + action_id +
                       (last_state.empty() ? "" : " (last=" + last_state + ")"));
      if (options_.throw_on_error) {
        throw err;
      }
      return CommandResult::from_error(err);
    }
    const auto sleep_dur = std::chrono::duration<double>(
        std::min(std::max(0.005, poll_interval_s),
                 std::max(0.0, std::chrono::duration<double>(deadline - std::chrono::steady_clock::now()).count())));
    std::this_thread::sleep_for(sleep_dur);
  }
}

CommandResult Robot::cancel_action(const std::string& action_id, double timeout_s) {
  return run([this, &action_id, timeout_s] {
    return client_->cancel_action(action_id, timeout_s);
  });
}

CommandResult Robot::active_actions(double timeout_s) {
  return run([this, timeout_s] { return client_->list_active_actions(timeout_s); });
}

void Robot::enable_state_cache(std::size_t queue_size) {
  {
    std::lock_guard<std::mutex> lock(cache_mutex_);
    if (state_cache_sub_ && !state_cache_sub_->is_closed()) {
      return;
    }
  }
  const Json hello = client_->hello_ack();
  auto sub = client_->on_topic(
      "shidou/telemetry/snapshot",
      [this, hello](Json payload) {
        if (!payload.is_object()) {
          return;
        }
        Json snap = (payload.contains("state") && payload.at("state").is_object())
                        ? payload.at("state")
                        : payload;
        shidou::v1::RobotGlobalState mapped =
            mapping::global_state_from_payload(snap, &hello, nullptr);
        std::lock_guard<std::mutex> lock(cache_mutex_);
        cached_snapshot_ = std::move(snap);
        cached_state_ = std::move(mapped);
      },
      queue_size);
  std::lock_guard<std::mutex> lock(cache_mutex_);
  state_cache_sub_ = std::move(sub);
}

void Robot::disable_state_cache() {
  std::shared_ptr<Subscription<Json>> sub;
  {
    std::lock_guard<std::mutex> lock(cache_mutex_);
    sub = std::move(state_cache_sub_);
    cached_snapshot_.reset();
    cached_state_.reset();
  }
  if (sub) {
    try {
      sub->close();
    } catch (...) {
    }
  }
}

std::vector<double> Robot::joint_feedback_field(const std::string& group, const char* field,
                                                bool fresh, double timeout_s) {
  const std::vector<std::string> names = mapping::joint_names_for_group(group);
  std::map<std::string, double> by_name;
  const Json snap = snapshot(fresh, timeout_s);
  const Json* joints = nullptr;
  if (snap.is_object() && snap.contains("motion") && snap.at("motion").is_object() &&
      snap.at("motion").contains("joints") && snap.at("motion").at("joints").is_array()) {
    joints = &snap.at("motion").at("joints");
  } else if (snap.is_object() && snap.contains("joints") && snap.at("joints").is_array()) {
    joints = &snap.at("joints");
  }
  if (joints != nullptr) {
    for (const Json& item : joints->as_array()) {
      if (!item.is_object()) continue;
      const std::string jname = string_field(item, "joint_name");
      if (jname.empty()) continue;
      const double val =
          (item.contains(field) && item.at(field).is_number()) ? item.at(field).as_double() : 0.0;
      by_name[jname] = val;
    }
  }
  std::vector<double> out;
  out.reserve(names.size());
  for (const std::string& n : names) {
    auto it = by_name.find(n);
    out.push_back(it != by_name.end() ? it->second : 0.0);
  }
  return out;
}

shidou::v1::RobotGlobalState Robot::state(double timeout_s) { return state(false, timeout_s); }

shidou::v1::RobotGlobalState Robot::state(bool fresh, double timeout_s) {
  if (!fresh) {
    std::lock_guard<std::mutex> lock(cache_mutex_);
    if (cached_state_.has_value()) {
      return *cached_state_;
    }
  }
  return client_->get_global_state(timeout_s);
}

RobotClient::Capabilities Robot::capabilities(double timeout_s) {
  return client_->get_capabilities(timeout_s);
}

Json Robot::snapshot(double timeout_s) { return snapshot(false, timeout_s); }

Json Robot::snapshot(bool fresh, double timeout_s) {
  if (!fresh) {
    std::lock_guard<std::mutex> lock(cache_mutex_);
    if (cached_snapshot_.has_value()) {
      return *cached_snapshot_;
    }
  }
  return client_->get_snapshot(timeout_s);
}

std::shared_ptr<Subscription<shidou::v1::RobotGlobalState>> Robot::on_global_state(
    std::function<void(shidou::v1::RobotGlobalState)> callback, std::size_t queue_size) {
  return client_->on_global_state(std::move(callback), queue_size);
}

std::shared_ptr<Subscription<shidou::v1::MotionSummary>> Robot::on_motion_summary(
    std::function<void(shidou::v1::MotionSummary)> callback, std::size_t queue_size) {
  return client_->on_motion_summary(std::move(callback), queue_size);
}

std::shared_ptr<Subscription<shidou::v1::ActuatorFeedback>> Robot::on_motion_feedback(
    std::function<void(shidou::v1::ActuatorFeedback)> callback, std::size_t queue_size) {
  return client_->on_motion_feedback(std::move(callback), queue_size);
}

std::shared_ptr<Subscription<shidou::v1::NavPoseState>> Robot::on_nav_pose(
    std::function<void(shidou::v1::NavPoseState)> callback, std::size_t queue_size) {
  return client_->on_nav_pose(std::move(callback), queue_size);
}

std::shared_ptr<Subscription<Json>> Robot::on_fault(
    std::function<void(Json)> callback, std::size_t queue_size) {
  return client_->on_fault(std::move(callback), queue_size);
}

AssetSyncResult Robot::sync_assets(std::optional<std::uint16_t> https_port,
                                      double timeout_s) {
  return client_->sync_assets(https_port, timeout_s);
}

void Robot::release_control(const std::string& group) {
  std::vector<std::shared_ptr<LeaseGuard>> to_release;
  {
    std::lock_guard<std::mutex> lock(lease_mutex_);
    if (group.empty()) {
      to_release.reserve(leases_.size());
      for (auto& entry : leases_) {
        if (entry.second) {
          to_release.push_back(std::move(entry.second));
        }
      }
      leases_.clear();
    } else {
      const std::string name = normalize_group(group);
      auto it = leases_.find(name);
      if (it != leases_.end()) {
        if (it->second) {
          to_release.push_back(std::move(it->second));
        }
        leases_.erase(it);
      }
    }
  }
  for (const auto& lease : to_release) {
    try {
      lease->release();
    } catch (...) {
    }
  }
}

void Robot::close() {
  if (closed_) {
    return;
  }
  closed_ = true;
  disable_state_cache();
  release_control();
  if (owned_client_) {
    try {
      owned_client_->close();
    } catch (...) {
    }
  }
}

}  // namespace shidou::sdk
