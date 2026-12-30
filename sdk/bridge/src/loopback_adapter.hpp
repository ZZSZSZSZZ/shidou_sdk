#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>

#include "shidou_bridge/bridge.hpp"
#include "shidou_bridge/codec.hpp"
#include "shidou_bridge/sim_loopback.hpp"

namespace shidou::bridge {

// Deterministic external transport shared by the simulator backend of
// Ros2Adapter and ZenohExtAdapter. External clients speak JSON-lines to the
// LoopbackServer; every robot write is delegated to ICommandSink so it passes
// through shidou_sdk leases, publishes, and RPCs.
class LoopbackAdapter {
 public:
  LoopbackAdapter(std::string adapter_name, codec::Style style);
  ~LoopbackAdapter();

  LoopbackAdapter(const LoopbackAdapter&) = delete;
  LoopbackAdapter& operator=(const LoopbackAdapter&) = delete;

  const std::string& name() const { return name_; }
  std::string namespace_prefix() const { return namespace_; }
  std::string transport_kind() const { return "sim"; }

  void init(const BridgeConfig& config, sdk::RobotClient& client, ICommandSink* commands);
  void start();
  void stop();

  void publish_joint_states(const JointStateSnapshot& state);
  void publish_odom(const OdomSnapshot& odom);
  void publish_lidar_points(const sdk::Json& payload);
  void publish_system_state(const SystemStateSnapshot& state);
  void publish_action_update(const ActionUpdate& update);

  sdk::Json topics_json() const;
  sdk::Json stats() const;
  std::uint16_t sim_port() const;

 private:
  sdk::Json handle_request(const LoopbackRequest& request);
  std::string topic(const std::string& relative) const;
  void require_in_namespace(const std::string& value, const std::string& what,
                            bool allow_wildcards) const;
  std::string relative_path(const std::string& value) const;
  sdk::Json subscribe_topic(const LoopbackRequest& request, bool subscribe);
  sdk::Json publish_topic(const LoopbackRequest& request);
  sdk::Json action_send_goal(const LoopbackRequest& request);
  sdk::Json action_cancel(const LoopbackRequest& request);
  sdk::Json service_call(const LoopbackRequest& request);
  sdk::Json shutdown_request();

  std::string name_;
  codec::Style style_;
  std::string sn_;
  std::string namespace_;
  std::string host_;
  std::uint16_t configured_port_ = 0;
  std::uint32_t watchdog_ms_ = 250;
  ICommandSink* commands_ = nullptr;
  std::unique_ptr<LoopbackServer> server_;
  std::atomic<bool> initialized_{false};
  std::atomic<bool> started_{false};
  std::atomic<std::uint64_t> goal_sequence_{0};
  std::atomic<std::uint64_t> subscriptions_total_{0};
  std::atomic<std::uint64_t> commands_received_{0};
  std::atomic<std::uint64_t> commands_rejected_{0};
  std::atomic<std::uint64_t> published_joint_states_{0};
  std::atomic<std::uint64_t> published_odom_{0};
  std::atomic<std::uint64_t> published_tf_{0};
  std::atomic<std::uint64_t> published_lidar_{0};
  std::atomic<std::uint64_t> published_system_state_{0};
  std::atomic<std::uint64_t> published_action_events_{0};
};

}  // namespace shidou::bridge
