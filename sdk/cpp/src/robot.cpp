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
  for (const auto& entry : global.motion->groups) {
    if (normalize_group(entry.group_name) == group_) {
      out.state = group_state_name(entry.state);
      out.active_mode = control_mode_name(entry.active_mode);
      out.fault_code = entry.active_fault_code;
      out.fault_short = entry.active_fault_short;
      out.enabled = entry.state == shidou::v1::GroupState::GROUP_STATE_ENABLING ||
                    entry.state == shidou::v1::GroupState::GROUP_STATE_HOLD ||
                    entry.state == shidou::v1::GroupState::GROUP_STATE_RUNNING ||
                    entry.state == shidou::v1::GroupState::GROUP_STATE_STOPPING;
      out.faulted = entry.state == shidou::v1::GroupState::GROUP_STATE_GROUP_FAULT ||
                    entry.active_fault_code != 0;
      return out;
    }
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
  return owner_.run([this, &positions, &effective] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    shidou::v1::JointAngleTarget target = make_joint_target(group_, positions, effective);
    return owner_.client().set_joint_angles(*lease, target, group_, effective.timeout_s);
  });
}

CommandResult ArmController::set_joint_target(const std::vector<double>& positions,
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
    return owner_.client().set_joint_target(*lease, target, group_, effective.timeout_s);
  });
}

CommandResult ArmController::stream_joints(const std::vector<double>& positions,
                                           const JointMoveOptions& options) {
  return set_joint_target(positions, options);
}

CommandResult ArmController::move_preset(const std::string& preset, double speed,
                                         double timeout_s) {
  return owner_.run([this, &preset, speed, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().move_preset(*lease, group_, preset, speed, timeout_s);
  });
}

CommandResult ArmController::move_pose(const Pose& pose, const PoseMoveOptions& options) {
  return owner_.run([this, &pose, &options] {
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
    return owner_.client().cartesian_move_single(*lease, req, options.timeout_s);
  });
}

CommandResult ArmController::move_pose(double x, double y, double z, double qx, double qy,
                                       double qz, double qw, const PoseMoveOptions& options) {
  return move_pose(Pose{x, y, z, qx, qy, qz, qw}, options);
}

CommandResult ArmController::move_waypoints(const std::vector<Waypoint>& waypoints,
                                            const WaypointMoveOptions& options) {
  return owner_.run([this, &waypoints, &options] {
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
    return owner_.client().cartesian_move_multi(*lease, req, options.timeout_s);
  });
}

CommandResult ArmController::set_cartesian_target(const Pose& pose, const std::string& base_frame,
                                                  const std::string& ee_frame, double speed,
                                                  double timeout_s) {
  return owner_.run([this, &pose, &base_frame, &ee_frame, speed, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    shidou::v1::CartesianTarget target;
    target.planning_group = group_;
    target.base_frame = base_frame;
    target.ee_frame = ee_frame;
    target.target_pose = pose.to_proto();
    target.velocity_scale = speed;
    return owner_.client().set_cartesian_target(*lease, target, group_, timeout_s);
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
  return owner_.run([this, &ee_frame, max_linear_vel, max_angular_vel, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().enter_cartesian_servo(*lease, group_, ee_frame, max_linear_vel,
                                                 max_angular_vel, timeout_s);
  });
}

CommandResult ArmController::exit_servo(const std::string& ee_frame, double timeout_s) {
  return owner_.run([this, &ee_frame, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().exit_cartesian_servo(*lease, group_, ee_frame, timeout_s);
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

CommandResult ArmController::activate_policy(const std::string& app_id, double timeout_s) {
  return owner_.run([this, &app_id, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().activate_policy(*lease, group_, app_id, timeout_s);
  });
}

CommandResult ArmController::deactivate_policy(const std::string& app_id, double timeout_s) {
  return owner_.run([this, &app_id, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().deactivate_policy(*lease, group_, app_id, timeout_s);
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
    return activate_policy(options.app_id, options.timeout_s);
  }
  SdkError err("unsupported arm mode: " + mode);
  if (owner_.options_.throw_on_error) {
    throw err;
  }
  return CommandResult::from_error(err);
}

// ---------------------------------------------------------------------------
// GripperController / LiftController / ChassisController
// ---------------------------------------------------------------------------

GripperController::GripperController(Robot& robot) : GroupController(robot, "grippers") {}

CommandResult GripperController::set_position(double position, const GripperOptions& options) {
  return owner_.run([this, position, &options] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    shidou::v1::SetGripperRequest req;
    req.side = options.side;
    req.position = position;
    req.max_effort = options.max_effort;
    req.max_vel = options.max_vel;
    return owner_.client().set_gripper(*lease, req, options.timeout_s);
  });
}

CommandResult GripperController::open(const GripperOptions& options) {
  return set_position(1.0, options);
}

CommandResult GripperController::close(const GripperOptions& options) {
  return set_position(0.0, options);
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

CommandResult LiftController::move_to(double height_m, double max_vel, double timeout_s) {
  return owner_.run([this, height_m, max_vel, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().set_lift(*lease, height_m, max_vel, timeout_s);
  });
}

ChassisController::ChassisController(Robot& robot) : GroupController(robot, "chassis") {}

CommandResult ChassisController::set_velocity(double vx, double wz, std::uint32_t hold_ms,
                                              double timeout_s) {
  return owner_.run([this, vx, wz, hold_ms, timeout_s] {
    std::shared_ptr<LeaseGuard> lease = owner_.ensure_lease(group_);
    return owner_.client().set_chassis_velocity(*lease, vx, wz, hold_ms, timeout_s);
  });
}

CommandResult ChassisController::stop(double timeout_s) {
  return set_velocity(0.0, 0.0, 0, timeout_s);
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
      gripper_(*this),
      lift_(*this),
      chassis_(*this) {
  if (client_ == nullptr) {
    throw SdkError("Robot requires a non-null RobotClient");
  }
}

Robot::Robot(RobotClient& client, const RobotOptions& options)
    : client_(&client),
      options_(options),
      left_arm_(*this, "left_arm"),
      right_arm_(*this, "right_arm"),
      gripper_(*this),
      lift_(*this),
      chassis_(*this) {}

Robot::~Robot() {
  try {
    close();
  } catch (...) {
  }
}

bool Robot::connected() const { return !closed_ && client_ != nullptr && client_->connected(); }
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
  (void)mapping::group_mask_from_name(name);
  return ArmController(*this, name);
}

std::shared_ptr<LeaseGuard> Robot::ensure_lease(const std::string& group,
                                                const std::string& mode) {
  const std::string name = normalize_group(group);
  const std::uint32_t mask = mapping::group_mask_from_name(name);
  {
    std::lock_guard<std::mutex> lock(lease_mutex_);
    auto it = leases_.find(name);
    if (it != leases_.end() && it->second && it->second->active() && !it->second->released()) {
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
    if (it != leases_.end() && it->second && it->second->active() && !it->second->released()) {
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
        if (entry.second && entry.second->active() && !entry.second->released()) {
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

CommandResult Robot::cancel_action(const std::string& action_id, double timeout_s) {
  return run([this, &action_id, timeout_s] {
    return client_->cancel_action(action_id, timeout_s);
  });
}

CommandResult Robot::list_active_actions(double timeout_s) {
  return run([this, timeout_s] { return client_->list_active_actions(timeout_s); });
}

shidou::v1::RobotGlobalState Robot::state(double timeout_s) {
  return client_->get_global_state(timeout_s);
}

RobotClient::Capabilities Robot::capabilities(double timeout_s) {
  return client_->get_capabilities(timeout_s);
}

Json Robot::snapshot(double timeout_s) { return client_->get_snapshot(timeout_s); }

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

AssetSyncResult Robot::fetch_model_assets_cached(std::optional<std::uint16_t> https_port,
                                                 double timeout_s) {
  return client_->fetch_model_assets_cached(https_port, timeout_s);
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
  release_control();
  if (owned_client_) {
    try {
      owned_client_->close();
    } catch (...) {
    }
  }
}

}  // namespace shidou::sdk
