#pragma once

#include <concepts>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "shidou/spec/messages.hpp"
#include "shidou_sdk/assets.hpp"
#include "shidou_sdk/client.hpp"
#include "shidou_sdk/json.hpp"
#include "shidou_sdk/subscription.hpp"

namespace shidou::sdk {

struct Pose {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double qx = 0.0;
  double qy = 0.0;
  double qz = 0.0;
  double qw = 1.0;

  shidou::v1::Pose to_proto() const;
};

struct CommandResult {
  bool ok = true;
  std::int32_t code = 0;
  std::string message;
  std::string action_id;
  Json data = Json::object();

  explicit operator bool() const noexcept { return ok; }

  static CommandResult from_payload(const Json& payload);
  static CommandResult from_error(const SdkError& err);
};

struct RobotOptions {
  ConnectOptions connect;
  std::uint64_t lease_ttl_ms = 3000;
  std::string default_mode = "CSP";
  bool delegated = true;
  bool stop_before_release = false;
  double renew_interval_s = 0.3;
  bool throw_on_error = true;
};

namespace opt {

inline auto host(std::string value) {
  return [v = std::move(value)](RobotOptions& o) { o.connect.host = v; };
}
inline auto port(std::uint16_t value) {
  return [value](RobotOptions& o) { o.connect.port = value; };
}
inline auto https_port(std::uint16_t value) {
  return [value](RobotOptions& o) { o.connect.https_port = value; };
}
inline auto read_only(bool value) {
  return [value](RobotOptions& o) { o.connect.read_only = value; };
}
inline auto cache_dir(std::string value) {
  return [v = std::move(value)](RobotOptions& o) { o.connect.cache_dir = v; };
}
inline auto cert_path(std::string value) {
  return [v = std::move(value)](RobotOptions& o) { o.connect.cert_path = v; };
}
inline auto cert_fingerprint(std::string value) {
  return [v = std::move(value)](RobotOptions& o) { o.connect.cert_fingerprint = v; };
}
inline auto device_ca(std::string value) {
  return [v = std::move(value)](RobotOptions& o) { o.connect.device_ca = v; };
}
inline auto tofu(bool value) {
  return [value](RobotOptions& o) { o.connect.tofu = value; };
}
inline auto tofu_store(std::string value) {
  return [v = std::move(value)](RobotOptions& o) { o.connect.tofu_store = v; };
}
inline auto allow_dev_tofu(bool value) {
  return [value](RobotOptions& o) { o.connect.allow_dev_tofu = value; };
}
inline auto timeout_s(double value) {
  return [value](RobotOptions& o) { o.connect.timeout_s = value; };
}
inline auto queue_size(std::size_t value) {
  return [value](RobotOptions& o) { o.connect.queue_size = value; };
}
inline auto client_name(std::string value) {
  return [v = std::move(value)](RobotOptions& o) { o.connect.client_name = v; };
}
inline auto lease_ttl_ms(std::uint64_t value) {
  return [value](RobotOptions& o) { o.lease_ttl_ms = value; };
}
inline auto default_mode(std::string value) {
  return [v = std::move(value)](RobotOptions& o) { o.default_mode = v; };
}
inline auto delegated(bool value) {
  return [value](RobotOptions& o) { o.delegated = value; };
}
inline auto stop_before_release(bool value) {
  return [value](RobotOptions& o) { o.stop_before_release = value; };
}
inline auto renew_interval_s(double value) {
  return [value](RobotOptions& o) { o.renew_interval_s = value; };
}
inline auto throw_on_error(bool value) {
  return [value](RobotOptions& o) { o.throw_on_error = value; };
}

}  // namespace opt

template <typename... Opts>
  requires(std::invocable<Opts&, RobotOptions&> && ...)
RobotOptions make_robot_options(RobotOptions base, Opts&&... opts) {
  (opts(base), ...);
  return base;
}

struct JointMoveOptions {
  std::vector<std::string> joint_names;
  std::vector<double> max_vel;
  std::vector<double> max_accel;
  double duration_s = 0.0;
  std::vector<double> velocities;
  std::vector<double> effort_ff;
  std::vector<double> kp;
  std::vector<double> kd;
  std::vector<double> max_torque;
  std::optional<bool> gravity_comp;
  double timeout_s = 5.0;
};

struct ArmImpedance {
  std::vector<double> kp;
  std::vector<double> kd;
  std::optional<bool> gravity_comp;
};

struct PoseMoveOptions {
  std::string base_frame = "base_link";
  std::string ee_frame;
  std::string motion_type = "move_l";
  double speed = 0.5;
  double accel = 0.5;
  bool check_env_collision = true;
  double timeout_s = 5.0;
};

struct Waypoint {
  Pose pose;
  double blend_radius_m = 0.0;
  double velocity_scale = 0.0;
};

struct WaypointMoveOptions {
  std::string base_frame = "base_link";
  std::string ee_frame;
  double accel = 0.5;
  double jerk = 0.5;
  bool check_env_collision = true;
  double timeout_s = 5.0;
};

struct GripperOptions {
  std::string side = "both";
  double max_effort = 20.0;
  double max_vel = 1.0;
  double timeout_s = 5.0;
};

struct GroupStatus {
  std::string group;
  std::string state = "UNSPECIFIED";
  std::string active_mode = "UNSPECIFIED";
  std::uint32_t fault_code = 0;
  std::string fault_short;
  bool enabled = false;
  bool faulted = false;
};

struct ModeSwitchOptions {
  double damping_scale = 1.0;
  double kd = 2.5;
  std::string ee_frame;
  double max_linear_vel = 0.0;
  double max_angular_vel = 0.0;
  std::string app_id;
  double timeout_s = 5.0;
};

class Robot;

class GroupController {
 public:
  const std::string& group() const noexcept { return group_; }

  CommandResult enable(const std::string& mode = "", double timeout_s = 5.0);
  CommandResult disable(bool immediate = false, double timeout_s = 5.0);
  CommandResult stop(double timeout_s = 5.0);
  CommandResult switch_mode(const std::string& mode, double timeout_s = 5.0);
  GroupStatus status(double timeout_s = 5.0);
  std::optional<RobotClient::GroupCapability> capabilities(double timeout_s = 5.0);
  CommandResult clear_fault(const std::string& reason = "", double timeout_s = 5.0);
  void release_control();

 protected:
  GroupController(Robot& robot, std::string group);

  Robot& owner_;
  std::string group_;
};

class ArmController : public GroupController {
 public:
  ArmController(Robot& robot, std::string group);

  CommandResult move_joints(const std::vector<double>& positions,
                            const JointMoveOptions& options = {});
  CommandResult set_joint_target(const std::vector<double>& positions,
                                 const JointMoveOptions& options = {});
  CommandResult stream_joints(const std::vector<double>& positions,
                              const JointMoveOptions& options = {});
  void set_impedance(const ArmImpedance& impedance);
  void clear_impedance();
  CommandResult move_preset(const std::string& preset, double speed = 0.5,
                            double timeout_s = 5.0);
  CommandResult move_pose(const Pose& pose, const PoseMoveOptions& options = {});
  CommandResult move_pose(double x, double y, double z, double qx = 0.0, double qy = 0.0,
                          double qz = 0.0, double qw = 1.0,
                          const PoseMoveOptions& options = {});
  CommandResult move_waypoints(const std::vector<Waypoint>& waypoints,
                               const WaypointMoveOptions& options = {});
  CommandResult set_cartesian_target(const Pose& pose, const std::string& base_frame = "base_link",
                                     const std::string& ee_frame = "", double speed = 0.5,
                                     double timeout_s = 5.0);
  CommandResult enter_teach(double damping_scale = 1.0, double timeout_s = 5.0);
  CommandResult exit_teach(double timeout_s = 5.0);
  CommandResult enter_servo(const std::string& ee_frame = "", double max_linear_vel = 0.0,
                            double max_angular_vel = 0.0, double timeout_s = 5.0);
  CommandResult exit_servo(const std::string& ee_frame = "", double timeout_s = 5.0);
  CommandResult enter_damping(double kd = 2.5, double timeout_s = 5.0);
  CommandResult exit_damping(double timeout_s = 5.0);
  CommandResult safe_disable(double damping_s = 1.5, double kd = 3.0, double timeout_s = 5.0);
  CommandResult activate_policy(const std::string& app_id, double timeout_s = 5.0);
  CommandResult deactivate_policy(const std::string& app_id, double timeout_s = 5.0);
  CommandResult set_mode(const std::string& mode, const ModeSwitchOptions& options = {});

 private:
  ArmImpedance impedance_;
};

class GripperController : public GroupController {
 public:
  explicit GripperController(Robot& robot);

  CommandResult set_position(double position, const GripperOptions& options = {});
  CommandResult open(const GripperOptions& options = {});
  CommandResult close(const GripperOptions& options = {});
  CommandResult enter_damping(double kd = 2.5, double timeout_s = 5.0);
  CommandResult exit_damping(double timeout_s = 5.0);
  CommandResult safe_disable(double damping_s = 1.5, double kd = 3.0, double timeout_s = 5.0);
};

class LiftController : public GroupController {
 public:
  explicit LiftController(Robot& robot);

  CommandResult move_to(double height_m, double max_vel = 0.05, double timeout_s = 5.0);
};

class ChassisController : public GroupController {
 public:
  explicit ChassisController(Robot& robot);

  CommandResult set_velocity(double vx, double wz, std::uint32_t hold_ms = 250,
                             double timeout_s = 5.0);
  CommandResult stop(double timeout_s = 5.0);
};

class Robot {
 public:
  static std::unique_ptr<Robot> connect();
  static std::unique_ptr<Robot> connect(const std::string& host);
  static std::unique_ptr<Robot> connect(const std::string& host, std::uint16_t port);
  static std::unique_ptr<Robot> connect(const ConnectOptions& options);
  static std::unique_ptr<Robot> connect(const RobotOptions& options);

  template <typename... Opts>
    requires(sizeof...(Opts) > 0 && (std::invocable<Opts&, RobotOptions&> && ...))
  static std::unique_ptr<Robot> connect(Opts&&... opts) {
    return connect(make_robot_options(RobotOptions{}, std::forward<Opts>(opts)...));
  }

  template <typename... Opts>
    requires(sizeof...(Opts) > 0 && (std::invocable<Opts&, RobotOptions&> && ...))
  static std::unique_ptr<Robot> connect(const std::string& host, Opts&&... opts) {
    RobotOptions base;
    base.connect.host = host;
    return connect(make_robot_options(std::move(base), std::forward<Opts>(opts)...));
  }

  template <typename... Opts>
    requires(sizeof...(Opts) > 0 && (std::invocable<Opts&, RobotOptions&> && ...))
  static std::unique_ptr<Robot> connect(const std::string& host, std::uint16_t port,
                                        Opts&&... opts) {
    RobotOptions base;
    base.connect.host = host;
    base.connect.port = port;
    return connect(make_robot_options(std::move(base), std::forward<Opts>(opts)...));
  }

  template <typename... Opts>
    requires(sizeof...(Opts) > 0 && (std::invocable<Opts&, RobotOptions&> && ...))
  static std::unique_ptr<Robot> connect(const ConnectOptions& base_connect, Opts&&... opts) {
    RobotOptions base;
    base.connect = base_connect;
    return connect(make_robot_options(std::move(base), std::forward<Opts>(opts)...));
  }

  template <typename... Opts>
    requires(sizeof...(Opts) > 0 && (std::invocable<Opts&, RobotOptions&> && ...))
  static std::unique_ptr<Robot> connect(RobotOptions base, Opts&&... opts) {
    return connect(make_robot_options(std::move(base), std::forward<Opts>(opts)...));
  }

  explicit Robot(std::unique_ptr<RobotClient> client,
                 const RobotOptions& options = {});
  explicit Robot(RobotClient& client, const RobotOptions& options = {});

  Robot(const Robot&) = delete;
  Robot& operator=(const Robot&) = delete;
  ~Robot();

  RobotClient& client() noexcept { return *client_; }
  const RobotClient& client() const noexcept { return *client_; }

  bool connected() const;
  std::string sn() const;
  std::string role() const;
  std::string session_id() const;
  std::uint32_t protocol_major() const;
  std::string schema_hash() const;
  std::string spec_semver() const;

  ArmController& left_arm() noexcept { return left_arm_; }
  ArmController& right_arm() noexcept { return right_arm_; }
  ArmController arm(const std::string& group);
  GripperController& gripper() noexcept { return gripper_; }
  LiftController& lift() noexcept { return lift_; }
  ChassisController& chassis() noexcept { return chassis_; }

  CommandResult estop(const std::string& reason = "sdk_estop", double timeout_s = 5.0);
  CommandResult clear_fault(const std::string& reason = "", double timeout_s = 5.0);
  CommandResult disable_all(bool immediate = false, double timeout_s = 5.0);
  CommandResult stop_all(double timeout_s = 5.0);
  CommandResult enter_maintenance(const std::string& submode, const std::string& reason = "",
                                  double timeout_s = 5.0);
  CommandResult exit_maintenance(double timeout_s = 5.0);
  bool is_estopped(double timeout_s = 5.0);
  bool is_ready(double timeout_s = 5.0);
  CommandResult action_status(const std::string& action_id, double timeout_s = 5.0);
  CommandResult cancel_action(const std::string& action_id, double timeout_s = 5.0);
  CommandResult list_active_actions(double timeout_s = 5.0);

  shidou::v1::RobotGlobalState state(double timeout_s = 5.0);
  RobotClient::Capabilities capabilities(double timeout_s = 5.0);
  Json snapshot(double timeout_s = 5.0);

  std::shared_ptr<Subscription<shidou::v1::RobotGlobalState>> on_global_state(
      std::function<void(shidou::v1::RobotGlobalState)> callback = nullptr,
      std::size_t queue_size = 0);
  std::shared_ptr<Subscription<shidou::v1::MotionSummary>> on_motion_summary(
      std::function<void(shidou::v1::MotionSummary)> callback = nullptr,
      std::size_t queue_size = 0);
  std::shared_ptr<Subscription<shidou::v1::ActuatorFeedback>> on_motion_feedback(
      std::function<void(shidou::v1::ActuatorFeedback)> callback = nullptr,
      std::size_t queue_size = 0);
  std::shared_ptr<Subscription<shidou::v1::NavPoseState>> on_nav_pose(
      std::function<void(shidou::v1::NavPoseState)> callback = nullptr,
      std::size_t queue_size = 0);

  AssetSyncResult fetch_model_assets_cached(std::optional<std::uint16_t> https_port = std::nullopt,
                                            double timeout_s = 20.0);

  void release_control(const std::string& group = "");
  void close();

 private:
  friend class GroupController;
  friend class ArmController;
  friend class GripperController;
  friend class LiftController;
  friend class ChassisController;

  std::shared_ptr<LeaseGuard> ensure_lease(const std::string& group,
                                           const std::string& mode = "");
  CommandResult run(const std::function<Json()>& fn);

  std::unique_ptr<RobotClient> owned_client_;
  RobotClient* client_ = nullptr;
  RobotOptions options_;
  bool closed_ = false;
  std::mutex lease_mutex_;
  std::map<std::string, std::shared_ptr<LeaseGuard>> leases_;

  ArmController left_arm_;
  ArmController right_arm_;
  GripperController gripper_;
  LiftController lift_;
  ChassisController chassis_;
};

}  // namespace shidou::sdk
