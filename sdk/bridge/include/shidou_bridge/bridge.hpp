#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "shidou_bridge/config.hpp"
#include "shidou_sdk/json.hpp"

namespace shidou::sdk {
class RobotClient;
}

namespace shidou::bridge {

class BridgeError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

// Raised by an adapter when an external frame cannot be accepted; carries a
// stable machine readable code for the external error response.
class AdapterError : public std::runtime_error {
 public:
  AdapterError(std::string code, const std::string& message)
      : std::runtime_error(message), code_(std::move(code)) {}
  const std::string& code() const { return code_; }

 private:
  std::string code_;
};

struct JointStateSnapshot {
  std::uint64_t stamp_ns = 0;
  std::vector<std::string> names;
  std::vector<double> positions;
  std::vector<double> velocities;
  std::vector<double> efforts;
};

struct OdomSnapshot {
  std::uint64_t stamp_ns = 0;
  std::string frame_id = "map";
  std::string child_frame_id = "base_link";
  double px = 0.0;
  double py = 0.0;
  double pz = 0.0;
  double qx = 0.0;
  double qy = 0.0;
  double qz = 0.0;
  double qw = 1.0;
  double linear_x = 0.0;
  double linear_y = 0.0;
  double linear_z = 0.0;
  double angular_x = 0.0;
  double angular_y = 0.0;
  double angular_z = 0.0;
};

struct SystemStateSnapshot {
  std::uint64_t stamp_ns = 0;
  std::string sn;
  std::string hardware_sku;
  std::string system_mode = "UNSPECIFIED";
  std::string system_health = "UNSPECIFIED";
  bool estop_latched = false;
  std::size_t joint_count = 0;
  std::size_t group_count = 0;
  std::size_t fault_count = 0;
};

enum class ActionEventKind {
  Status,
  Feedback,
  Result,
};

struct ActionUpdate {
  ActionEventKind kind = ActionEventKind::Status;
  std::string goal_id;
  std::string action_id;
  std::string status;
  double progress_pct = 0.0;
  std::string detail;
  sdk::Json result = sdk::Json::object();
};

struct ModelAssetsSnapshot {
  std::string assets_sha256;
  std::string model_code;
  std::string variant;
  std::string cache_path;
  std::string urdf_path;
  std::string urdf_xml;
  std::string srdf_path;
  std::string srdf_xml;
};

struct TrajectoryPoint {
  double time_from_start_s = 0.0;
  std::vector<double> positions;
  std::vector<double> velocities;
};

struct JointTrajectoryGoal {
  std::string group;
  std::vector<std::string> joint_names;
  std::vector<TrajectoryPoint> points;
  double goal_tolerance_rad = 0.0;
  double path_tolerance_rad = 0.0;
};

struct TrajectoryFeedback {
  double elapsed_s = 0.0;
  double total_s = 0.0;
  std::vector<std::string> joint_names;
  std::vector<double> desired_positions;
  std::vector<double> actual_positions;
  std::vector<double> error_positions;
};

struct TrajectoryResult {
  bool succeeded = false;
  bool canceled = false;
  std::int32_t error_code = 0;
  std::string message;
};

struct GripperGoal {
  std::string side = "both";
  double position = 0.0;
  double max_effort = 20.0;
  double max_vel = 1.0;
};

// Commands accepted from external protocols. Implemented by BridgeRuntime so
// every write goes through shidou_sdk leases and RPC/publish paths.
class ICommandSink {
 public:
  virtual ~ICommandSink() = default;
  virtual sdk::Json publish_joint_target(const std::string& group, const sdk::Json& message) = 0;
  virtual sdk::Json publish_cartesian_target(const std::string& group,
                                            const sdk::Json& message) = 0;
  virtual sdk::Json command_chassis_velocity(const sdk::Json& twist,
                                             std::uint32_t watchdog_ms) = 0;
  virtual sdk::Json send_follow_cartesian(const std::string& goal_id,
                                          const sdk::Json& goal) = 0;
  virtual sdk::Json cancel_follow_cartesian(const std::string& goal_id) = 0;
  virtual sdk::Json enable_group(const std::string& group, const std::string& mode = "") = 0;
  virtual sdk::Json disable_group(const std::string& group, bool immediate = false) = 0;
  virtual sdk::Json safe_disable_group(const std::string& group, double damping_s = 1.5,
                                       double kd = 3.0) = 0;
  virtual sdk::Json stop_group(const std::string& group = "") = 0;
  virtual sdk::Json estop(const std::string& reason = "bridge_estop") = 0;
  virtual sdk::Json clear_fault(const std::string& group = "",
                                const std::string& reason = "bridge_clear_fault") = 0;
  virtual sdk::Json switch_mode(const std::string& group, const std::string& mode) = 0;
  virtual sdk::Json command_gripper(const GripperGoal& goal) = 0;
  virtual sdk::Json command_lift(double height_m, double max_vel_mps = 0.05) = 0;
  virtual TrajectoryResult execute_joint_trajectory(
      const JointTrajectoryGoal& goal,
      const std::function<bool()>& is_canceled,
      const std::function<void(const TrajectoryFeedback&)>& on_feedback) = 0;
  virtual std::optional<JointStateSnapshot> latest_joint_state() const = 0;
  virtual std::optional<ModelAssetsSnapshot> synced_assets() const = 0;
  virtual sdk::Json bridge_stats() const = 0;
  virtual void request_shutdown() = 0;
};

// Pluggable external protocol adapter. Namespace prefix and external encoding
// are adapter concerns; telemetry fan-out and command routing are shared.
class IBridgeAdapter {
 public:
  virtual ~IBridgeAdapter() = default;

  virtual std::string name() const = 0;
  virtual std::string namespace_prefix() const = 0;
  virtual std::string transport_kind() const = 0;

  virtual void init(const BridgeConfig& config, sdk::RobotClient& client) = 0;
  virtual void start() = 0;
  virtual void stop() = 0;

  virtual void publish_joint_states(const JointStateSnapshot& state) = 0;
  virtual void publish_odom(const OdomSnapshot& odom) = 0;
  virtual void publish_lidar_points(const sdk::Json& payload) = 0;
  virtual void publish_system_state(const SystemStateSnapshot& state) = 0;
  virtual void publish_action_update(const ActionUpdate& update) = 0;
  virtual void publish_model_assets(const ModelAssetsSnapshot& /*assets*/) {}

  virtual sdk::Json stats() const = 0;
  virtual std::uint16_t sim_port() const { return 0; }

  void bind_commands(ICommandSink* sink) { commands_ = sink; }

 protected:
  ICommandSink* commands_ = nullptr;
};

std::unique_ptr<IBridgeAdapter> create_adapter(const std::string& name);

class BridgeRuntime : public ICommandSink {
 public:
  explicit BridgeRuntime(BridgeConfig config);
  ~BridgeRuntime() override;

  BridgeRuntime(const BridgeRuntime&) = delete;
  BridgeRuntime& operator=(const BridgeRuntime&) = delete;

  void add_adapter(std::unique_ptr<IBridgeAdapter> adapter);
  void start();
  void stop();
  bool running() const;
  bool shutdown_requested() const;

  const std::string& canonical_sn() const;
  const std::string& ros2_namespace() const;
  const std::string& zenoh_namespace() const;

  sdk::Json ready_json() const;
  sdk::Json stats_json() const;

  // ICommandSink
  sdk::Json publish_joint_target(const std::string& group,
                                 const sdk::Json& message) override;
  sdk::Json publish_cartesian_target(const std::string& group,
                                     const sdk::Json& message) override;
  sdk::Json command_chassis_velocity(const sdk::Json& twist,
                                     std::uint32_t watchdog_ms) override;
  sdk::Json send_follow_cartesian(const std::string& goal_id,
                                  const sdk::Json& goal) override;
  sdk::Json cancel_follow_cartesian(const std::string& goal_id) override;
  sdk::Json enable_group(const std::string& group, const std::string& mode = "") override;
  sdk::Json disable_group(const std::string& group, bool immediate = false) override;
  sdk::Json safe_disable_group(const std::string& group, double damping_s = 1.5,
                               double kd = 3.0) override;
  sdk::Json stop_group(const std::string& group = "") override;
  sdk::Json estop(const std::string& reason = "bridge_estop") override;
  sdk::Json clear_fault(const std::string& group = "",
                        const std::string& reason = "bridge_clear_fault") override;
  sdk::Json switch_mode(const std::string& group, const std::string& mode) override;
  sdk::Json command_gripper(const GripperGoal& goal) override;
  sdk::Json command_lift(double height_m, double max_vel_mps = 0.05) override;
  TrajectoryResult execute_joint_trajectory(
      const JointTrajectoryGoal& goal,
      const std::function<bool()>& is_canceled,
      const std::function<void(const TrajectoryFeedback&)>& on_feedback) override;
  std::optional<JointStateSnapshot> latest_joint_state() const override;
  std::optional<ModelAssetsSnapshot> synced_assets() const override;
  sdk::Json bridge_stats() const override;
  void request_shutdown() override;

  struct Impl;

 private:
  std::unique_ptr<Impl> impl_;
};

}  // namespace shidou::bridge
