#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "shidou/spec/messages.hpp"
#include "shidou_sdk/assets.hpp"
#include "shidou_sdk/errors.hpp"
#include "shidou_sdk/json.hpp"
#include "shidou_sdk/subscription.hpp"

namespace shidou::sdk {

inline constexpr std::uint16_t kDefaultGatewayPort = 7443;
inline constexpr std::uint16_t kDefaultHttpsPort = 8443;
inline constexpr std::uint32_t kGroupWholeBody = 31;
inline constexpr std::uint32_t kGroupGrippers = 4;
inline constexpr std::uint32_t kGroupLift = 8;
inline constexpr std::uint32_t kGroupChassis = 16;

std::string system_health_name(shidou::v1::SystemHealth value);
std::string system_mode_name(shidou::v1::SystemMode value);
std::string group_state_name(shidou::v1::GroupState value);
std::string control_mode_name(shidou::v1::ControlMode value);
std::string default_device_ca_pem();

struct ConnectOptions {
  std::string host = "127.0.0.1";
  std::uint16_t port = kDefaultGatewayPort;
  bool read_only = false;
  std::optional<std::string> cache_dir;
  std::uint16_t https_port = kDefaultHttpsPort;
  std::optional<std::string> cert_path;
  std::string cert_fingerprint;
  std::optional<std::string> device_ca;
  std::optional<std::string> ca_cert;
  bool tofu = false;
  bool trust_on_first_use = false;
  std::optional<std::string> tofu_store;
  bool allow_dev_tofu = false;
  double timeout_s = 5.0;
  std::optional<std::uint32_t> protocol_major;
  std::optional<std::string> schema_hash;
  std::size_t queue_size = 1024;
  std::string client_name = "shidou_sdk_cpp";
};

struct LeaseOptions {
  std::uint32_t group_mask = 0;
  std::vector<std::string> groups;
  std::string mode = "CSP";
  bool delegated = true;
  std::optional<std::string> delegate_to;
  std::uint64_t ttl_ms = 1000;
  std::optional<std::string> display_name;
  bool stop_before_release = false;
  double renew_interval_s = 0.3;
};

class LeaseGuard;
struct LeaseState;

class RobotClient {
 public:
  static std::unique_ptr<RobotClient> connect(const ConnectOptions& options = {});
  static std::unique_ptr<RobotClient> connect(const std::string& host);
  static std::vector<Json> discover(int timeout_ms = 1500);

  RobotClient(const RobotClient&) = delete;
  RobotClient& operator=(const RobotClient&) = delete;
  ~RobotClient();

  bool connected() const;
  std::string role() const;
  std::string sn() const;
  std::string session_id() const;
  std::uint32_t protocol_major() const;
  std::string schema_hash() const;
  std::string spec_semver() const;
  const Json& hello_ack() const;
  const ConnectOptions& options() const;

  void close();
  Json ping(double timeout_s = 5.0);
  Json call_rpc(const std::string& method, const Json& params = Json::object(),
                const LeaseGuard* lease = nullptr, double timeout_s = 5.0);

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
  std::shared_ptr<Subscription<Json>> on_topic(const std::string& key_expr,
                                               std::function<void(Json)> callback = nullptr,
                                               std::size_t queue_size = 0);

  std::unique_ptr<LeaseGuard> acquire_control(const LeaseOptions& options);
  std::unique_ptr<LeaseGuard> acquire_control_group(const std::string& group,
                                                    std::uint64_t ttl_ms = 1000);
  std::unique_ptr<LeaseGuard> acquire_control_mask(std::uint32_t group_mask,
                                                   std::uint64_t ttl_ms = 1000);

  Json enable_motion(const LeaseGuard& lease, double timeout_s = 5.0);
  Json enable_motion(const LeaseGuard& lease, const std::string& mode, double timeout_s = 5.0);
  Json disable_motion(double timeout_s = 5.0);
  Json disable_motion_group(const std::string& group, bool immediate = false,
                            double timeout_s = 5.0);
  Json disable_motion_mask(std::uint32_t group_mask, bool immediate = false,
                           double timeout_s = 5.0);
  Json clear_fault(const std::string& reason = "", double timeout_s = 5.0);
  Json clear_group_fault(const std::string& group, const std::string& reason = "",
                         double timeout_s = 5.0);
  Json clear_group_fault_mask(std::uint32_t group_mask, const std::string& reason = "",
                              double timeout_s = 5.0);
  Json switch_mode(const LeaseGuard& lease, const std::string& group, const std::string& mode,
                   double timeout_s = 5.0);
  Json switch_mode_mask(const LeaseGuard& lease, std::uint32_t group_mask,
                        const std::string& mode, double timeout_s = 5.0);
  Json stop_group(const LeaseGuard& lease, const std::string& group = "", double timeout_s = 5.0);
  Json enter_damping(const LeaseGuard& lease, const std::string& group, double kd = 2.5,
                     double timeout_s = 5.0);
  Json exit_damping(const LeaseGuard& lease, const std::string& group, double timeout_s = 5.0);
  Json activate_policy(const LeaseGuard& lease, const std::string& group,
                       const std::string& app_id, double timeout_s = 5.0);
  Json deactivate_policy(const LeaseGuard& lease, const std::string& group,
                         const std::string& app_id, double timeout_s = 5.0);
  Json enter_maintenance(const std::string& submode, const std::string& reason = "",
                         double timeout_s = 5.0);
  Json exit_maintenance(double timeout_s = 5.0);
  struct MotionLimits {
    std::optional<double> max_vel;
    std::optional<double> max_accel;
    std::optional<double> max_decel;
    std::optional<double> max_jerk;
    std::optional<double> max_torque;
  };
  struct ActuatorTarget {
    std::uint32_t motor_id = 0;
    std::string mode = "MIT";
    double target_pos = 0.0;
    double target_vel = 0.0;
    double target_tau = 0.0;
    double kp = 0.0;
    double kd = 0.0;
    std::optional<MotionLimits> limits;

    static ActuatorTarget mit(std::uint32_t motor_id, double pos, double kp, double kd,
                              double vel = 0.0, double tau_ff = 0.0,
                              std::optional<MotionLimits> limits = std::nullopt);
    static ActuatorTarget csp(std::uint32_t motor_id, double pos, double vel_ff = 0.0,
                              double tau_ff = 0.0,
                              std::optional<MotionLimits> limits = std::nullopt);
    static ActuatorTarget pp(std::uint32_t motor_id, double pos,
                             std::optional<MotionLimits> limits = std::nullopt);
    static ActuatorTarget vel(std::uint32_t motor_id, double vel, double tau_ff = 0.0,
                              std::optional<MotionLimits> limits = std::nullopt);
    static ActuatorTarget torque(std::uint32_t motor_id, double tau,
                                 std::optional<MotionLimits> limits = std::nullopt);
    static ActuatorTarget damping(std::uint32_t motor_id, double kd,
                                  std::optional<MotionLimits> limits = std::nullopt);
    static ActuatorTarget zero_torque(std::uint32_t motor_id,
                                      std::optional<MotionLimits> limits = std::nullopt);
  };
  struct JointCapability {
    std::uint32_t motor_id = 0;
    std::string joint_name;
    std::string group_name;
    std::string driver;
    bool has_brake = false;
    bool continuous = false;
    double soft_lower = 0.0;
    double soft_upper = 0.0;
    double max_vel = 0.0;
    double max_torque = 0.0;
    double default_accel = 0.0;
    double default_mit_kp = 0.0;
    double default_mit_kd = 0.0;
    double mit_kp_max = 0.0;
    double mit_kd_max = 0.0;
  };
  struct GroupCapability {
    std::uint32_t group_bit = 0;
    std::string group_name;
    std::string default_mode = "UNSPECIFIED";
    std::vector<std::string> supported_modes;
    std::vector<std::string> bumpless_modes;
    bool has_brake = false;
    std::vector<JointCapability> joints;
  };
  struct Capabilities {
    std::string model_code;
    std::string variant;
    std::vector<GroupCapability> groups;
    std::optional<GroupCapability> group(const std::string& name) const;
  };
  Capabilities get_capabilities(double timeout_s = 5.0);
  Json send_actuators(const LeaseGuard& lease, const std::string& group,
                      const std::vector<ActuatorTarget>& items, std::uint64_t sequence = 0,
                      double timeout_s = 5.0);
  Json set_joint_target(const LeaseGuard& lease, const shidou::v1::JointAngleTarget& target,
                        const std::string& group = "", double timeout_s = 5.0);
  Json publish_joint_target(const LeaseGuard& lease,
                            const shidou::v1::JointAngleTarget& target,
                            const std::string& group = "", double timeout_s = 5.0);
  Json set_joint_angles(const LeaseGuard& lease, const shidou::v1::JointAngleTarget& target,
                        const std::string& group = "", double timeout_s = 5.0);
  Json set_cartesian_target(const LeaseGuard& lease, const shidou::v1::CartesianTarget& target,
                            const std::string& group = "", double timeout_s = 5.0);
  Json publish_cartesian_target(const LeaseGuard& lease,
                                const shidou::v1::CartesianTarget& target,
                                const std::string& group = "", double timeout_s = 5.0);
  Json enter_teach(const LeaseGuard& lease, const std::string& group, double damping_scale = 1.0,
                   double timeout_s = 5.0);
  Json exit_teach(const LeaseGuard& lease, const std::string& group, double timeout_s = 5.0);
  Json enter_cartesian_servo(const LeaseGuard& lease, const std::string& group,
                             const std::string& ee_frame = "", double max_linear_vel = 0.0,
                             double max_angular_vel = 0.0, double timeout_s = 5.0);
  Json exit_cartesian_servo(const LeaseGuard& lease, const std::string& group,
                            const std::string& ee_frame = "", double timeout_s = 5.0);
  Json get_action_status(const std::string& action_id, double timeout_s = 5.0);
  Json cancel_action(const std::string& action_id, double timeout_s = 5.0);
  Json list_active_actions(double timeout_s = 5.0);
  Json move_preset(const LeaseGuard& lease, const std::string& group, const std::string& preset,
                   double vel_scale = 0.5, double timeout_s = 5.0);
  Json set_gripper(const LeaseGuard& lease, const shidou::v1::SetGripperRequest& request,
                   double timeout_s = 5.0);
  Json set_lift(const LeaseGuard& lease, double height_m, double max_vel_mps = 0.05,
                double timeout_s = 5.0);
  Json set_chassis_velocity(const LeaseGuard& lease, double vx, double wz,
                            std::uint32_t hold_ms = 0, double timeout_s = 5.0);
  Json cartesian_move_single(const LeaseGuard& lease,
                             const shidou::v1::CartesianMoveSingleRequest& request,
                             double timeout_s = 5.0);
  Json cartesian_move_multi(const LeaseGuard& lease,
                            const shidou::v1::CartesianMoveMultiRequest& request,
                            double timeout_s = 5.0);
  Json estop(const std::string& reason = "sdk_estop", double timeout_s = 5.0);

  Json get_snapshot(double timeout_s = 5.0);
  shidou::v1::RobotGlobalState get_global_state(double timeout_s = 5.0);
  Json get_fault_history(std::uint32_t limit = 0, double timeout_s = 5.0);
  Json get_diagnostics(double timeout_s = 5.0);
  Json list_sensors(double timeout_s = 5.0);
  Json list_controllers(double timeout_s = 5.0);
  Json get_identity(double timeout_s = 5.0);
  Json get_ownership(double timeout_s = 5.0);
  Json get_gateway_status(double timeout_s = 5.0);
  Json get_forwarded_commands(std::uint32_t limit = 16, double timeout_s = 5.0);
  AssetSyncResult fetch_model_assets_cached(std::optional<std::uint16_t> https_port = std::nullopt,
                                            double timeout_s = 20.0);

  struct Impl;

 private:
  explicit RobotClient(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};

class LeaseGuard {
 public:
  LeaseGuard(LeaseGuard&&) noexcept = default;
  LeaseGuard& operator=(LeaseGuard&&) noexcept = default;
  LeaseGuard(const LeaseGuard&) = delete;
  LeaseGuard& operator=(const LeaseGuard&) = delete;
  ~LeaseGuard();

  std::string lease_id() const;
  std::uint64_t epoch() const;
  std::uint32_t group_mask() const;
  std::uint64_t requested_ttl_ms() const;
  std::uint64_t granted_ttl_ms() const;
  bool released() const;
  bool active() const;
  Json token() const;
  std::uint64_t renewals() const;
  std::uint64_t renew_errors() const;
  std::uint64_t reacquisitions() const;
  std::uint64_t last_remaining_ms() const;
  std::string last_renew_error() const;
  std::uint64_t refresh();
  void release();

 private:
  friend class RobotClient;
  friend struct LeaseAccess;
  explicit LeaseGuard(std::shared_ptr<LeaseState> state);
  std::shared_ptr<LeaseState> state_;
};

}  // namespace shidou::sdk
