#include "adapter_internal.hpp"

#if defined(SHIDOU_BRIDGE_WITH_ZENOH_C) && SHIDOU_BRIDGE_WITH_ZENOH_C

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#if defined(__has_include)
#if __has_include(<zenoh.h>)
#include <zenoh.h>
#elif __has_include(<zenoh/zenoh.h>)
#include <zenoh/zenoh.h>
#else
#error "SHIDOU_BRIDGE_WITH_ZENOH_C=ON requires the zenoh-c header <zenoh.h>"
#endif
#else
#include <zenoh.h>
#endif

#include "shidou_bridge/bridge.hpp"
#include "shidou_bridge/codec.hpp"
#include "shidou_bridge/sn.hpp"
#include "shidou_sdk/client.hpp"
#include "shidou_sdk/json.hpp"

namespace shidou::bridge {
namespace {

using sdk::Json;

std::string resolve_sn(const BridgeConfig& config, sdk::RobotClient& client) {
  try {
    if (!config.sn.empty()) {
      const std::string sn = normalize_sn(config.sn);
      const std::string gateway_sn = client.sn();
      if (!gateway_sn.empty() && normalize_sn(gateway_sn) != sn) {
        throw BridgeError("configured sn does not match gateway serial '" + gateway_sn + "'");
      }
      return sn;
    }
    return normalize_sn(client.sn());
  } catch (const SnError& exc) {
    throw BridgeError(std::string("invalid serial for adapter 'zenoh_ext': ") + exc.what());
  }
}

std::string view_string_to_std(const char* data, std::size_t length) {
  if (data == nullptr || length == 0) {
    return std::string();
  }
  return std::string(data, length);
}

class ZenohRealAdapter : public IBridgeAdapter {
 public:
  ~ZenohRealAdapter() override { stop(); }

  std::string name() const override { return "zenoh_ext"; }
  std::string namespace_prefix() const override { return prefix_; }
  std::string transport_kind() const override { return "zenoh_ext"; }

  void init(const BridgeConfig& config, sdk::RobotClient& client) override {
    if (initialized_.load()) {
      throw BridgeError("adapter 'zenoh_ext' is already initialized");
    }
    if (commands_ == nullptr) {
      throw BridgeError("adapter 'zenoh_ext' requires a bound command sink");
    }
    const std::string sn = resolve_sn(config, client);
    std::string prefix;
    try {
      prefix = config.zenoh_prefix.empty() ? default_zenoh_prefix(sn)
                                           : normalize_zenoh_prefix(config.zenoh_prefix);
    } catch (const SnError& exc) {
      throw BridgeError(std::string("invalid namespace for adapter 'zenoh_ext': ") + exc.what());
    }

    try {
      z_owned_config_t zenoh_config;
      z_config_default(&zenoh_config);
      if (zc_config_insert_json5(z_loan_mut(zenoh_config), "scouting/multicast/enabled",
                                 "false") < 0) {
        z_drop(z_move(zenoh_config));
        throw BridgeError("failed to disable Zenoh multicast scouting");
      }
      if (z_open(&session_, z_move(zenoh_config), NULL) < 0) {
        throw BridgeError("failed to open Zenoh session for adapter 'zenoh_ext'");
      }
      session_open_ = true;

      const std::string base = prefix + "/";
      declare_publisher(kJointStates, base + "joint_states");
      declare_publisher(kOdom, base + "odom");
      declare_publisher(kTf, base + "tf");
      declare_publisher(kLidar, base + "lidar/points");
      declare_publisher(kSystemState, base + "system_state");
      declare_publisher(kActionStatus, base + "follow_cartesian/_action/status");
      declare_publisher(kActionFeedback, base + "follow_cartesian/_action/feedback");
      declare_publisher(kActionResult, base + "follow_cartesian/_action/result");

      declare_subscriber(kCmd, base + "cmd/**");
      declare_subscriber(kActionGoal, base + "follow_cartesian/_action/send_goal");
      declare_subscriber(kActionCancel, base + "follow_cartesian/_action/cancel");

      sn_ = sn;
      prefix_ = prefix;
      watchdog_ms_ = config.cmd_vel_deadman_ms;
      subscriptions_total_.store(kSubscriberCount, std::memory_order_relaxed);
      initialized_.store(true);
    } catch (const BridgeError&) {
      cleanup_zenoh();
      throw;
    } catch (const std::exception& exc) {
      cleanup_zenoh();
      throw BridgeError(std::string("failed to initialize Zenoh adapter: ") + exc.what());
    }
  }

  void start() override {
    if (!initialized_.load() || !session_open_) {
      throw BridgeError("adapter 'zenoh_ext' must be initialized before start");
    }
    started_.store(true);
  }

  void stop() override {
    started_.store(false);
    {
      std::lock_guard<std::mutex> lock(publish_mutex_);
      cleanup_zenoh();
    }
    initialized_.store(false);
  }

  void publish_joint_states(const JointStateSnapshot& state) override {
    publish_json(kJointStates,
                 codec::joint_state_payload(codec::Style::ZenohExt, state, sn_),
                 published_joint_states_);
  }

  void publish_odom(const OdomSnapshot& odom) override {
    publish_json(kOdom, codec::odom_payload(codec::Style::ZenohExt, odom, sn_), published_odom_);
    publish_json(kTf, codec::tf_payload(codec::Style::ZenohExt, odom, sn_), published_tf_);
  }

  void publish_lidar_points(const sdk::Json& payload) override {
    publish_json(kLidar, codec::lidar_payload(codec::Style::ZenohExt, payload, sn_),
                 published_lidar_);
  }

  void publish_system_state(const SystemStateSnapshot& state) override {
    publish_json(kSystemState, codec::system_state_payload(codec::Style::ZenohExt, state),
                 published_system_state_);
  }

  void publish_action_update(const ActionUpdate& update) override {
    PublisherIndex index = kActionStatus;
    if (update.kind == ActionEventKind::Feedback) {
      index = kActionFeedback;
    } else if (update.kind == ActionEventKind::Result) {
      index = kActionResult;
    }
    publish_json(index, codec::action_payload(codec::Style::ZenohExt, update, sn_),
                 published_action_events_);
  }

  sdk::Json stats() const override {
    Json result = Json::object();
    result["adapter"] = name();
    result["style"] = "zenoh_ext";
    result["transport"] = transport_kind();
    result["sn"] = sn_;
    result["namespace"] = prefix_;
    result["prefix"] = prefix_;
    result["host"] = "";
    result["port"] = static_cast<std::int64_t>(0);
    result["initialized"] = initialized_.load();
    result["started"] = started_.load();
    result["connections_total"] = static_cast<std::int64_t>(0);
    result["connections_active"] = static_cast<std::int64_t>(0);
    result["frames_received"] = static_cast<std::int64_t>(commands_received_.load());
    result["broadcasts"] = static_cast<std::int64_t>(
        published_joint_states_.load() + published_odom_.load() +
        published_lidar_.load() + published_system_state_.load() +
        published_action_events_.load());
    result["dropped"] = static_cast<std::int64_t>(0);
    result["subscriptions_total"] = static_cast<std::int64_t>(subscriptions_total_.load());
    result["commands_received"] = static_cast<std::int64_t>(commands_received_.load());
    result["commands_rejected"] = static_cast<std::int64_t>(commands_rejected_.load());
    result["published_joint_states"] =
        static_cast<std::int64_t>(published_joint_states_.load());
    result["published_odom"] = static_cast<std::int64_t>(published_odom_.load());
    result["published_tf"] = static_cast<std::int64_t>(published_tf_.load());
    result["published_lidar"] = static_cast<std::int64_t>(published_lidar_.load());
    result["published_system_state"] =
        static_cast<std::int64_t>(published_system_state_.load());
    result["published_action_events"] =
        static_cast<std::int64_t>(published_action_events_.load());
    return result;
  }

 private:
  enum PublisherIndex : std::size_t {
    kJointStates = 0,
    kOdom,
    kTf,
    kLidar,
    kSystemState,
    kActionStatus,
    kActionFeedback,
    kActionResult,
    kPublisherCount,
  };

  enum SubscriberIndex : std::size_t {
    kCmd = 0,
    kActionGoal,
    kActionCancel,
    kSubscriberCount,
  };

  static void sample_handler(z_loaned_sample_t* sample, void* context) {
    if (sample == nullptr || context == nullptr) {
      return;
    }
    static_cast<ZenohRealAdapter*>(context)->handle_sample(sample);
  }

  void declare_publisher(PublisherIndex index, const std::string& key) {
    z_view_keyexpr_t keyexpr;
    z_view_keyexpr_from_str(&keyexpr, key.c_str());
    if (z_declare_publisher(z_loan(session_), &publishers_[index], z_loan(keyexpr), NULL) < 0) {
      throw BridgeError("failed to declare Zenoh publisher for key '" + key + "'");
    }
    publisher_declared_[index] = true;
  }

  void declare_subscriber(SubscriberIndex index, const std::string& key) {
    z_view_keyexpr_t keyexpr;
    z_view_keyexpr_from_str(&keyexpr, key.c_str());
    z_owned_closure_sample_t closure;
    z_closure(&closure, &ZenohRealAdapter::sample_handler, nullptr, this);
    if (z_declare_subscriber(z_loan(session_), &subscribers_[index], z_loan(keyexpr),
                             z_move(closure), NULL) < 0) {
      throw BridgeError("failed to declare Zenoh subscriber for key '" + key + "'");
    }
    subscriber_declared_[index] = true;
  }

  void cleanup_zenoh() {
    for (std::size_t i = 0; i < kSubscriberCount; ++i) {
      if (subscriber_declared_[i]) {
        z_drop(z_move(subscribers_[i]));
        subscriber_declared_[i] = false;
      }
    }
    for (std::size_t i = 0; i < kPublisherCount; ++i) {
      if (publisher_declared_[i]) {
        z_drop(z_move(publishers_[i]));
        publisher_declared_[i] = false;
      }
    }
    if (session_open_) {
      z_close(z_loan_mut(session_), NULL);
      z_drop(z_move(session_));
      session_open_ = false;
    }
  }

  void publish_json(PublisherIndex index, const sdk::Json& payload,
                    std::atomic<std::uint64_t>& counter) {
    std::lock_guard<std::mutex> lock(publish_mutex_);
    if (!started_.load(std::memory_order_relaxed) || !session_open_ ||
        !publisher_declared_[index]) {
      return;
    }
    const std::string text = payload.dump();
    z_owned_bytes_t bytes{};
    z_bytes_copy_from_buf(&bytes, reinterpret_cast<const std::uint8_t*>(text.data()),
                          text.size());
    z_publisher_put(z_loan(publishers_[index]), z_move(bytes), NULL);
    counter.fetch_add(1, std::memory_order_relaxed);
  }

  void reject(const char* what, const std::string& message) {
    commands_rejected_.fetch_add(1, std::memory_order_relaxed);
    std::fprintf(stderr, "shidou_bridge zenoh_ext %s rejected: %s\n", what, message.c_str());
  }

  void handle_sample(z_loaned_sample_t* sample) {
    if (!started_.load(std::memory_order_relaxed)) {
      return;
    }
    try {
      z_view_string_t key_view;
      z_keyexpr_as_view_string(z_sample_keyexpr(sample), &key_view);
      const std::string key = view_string_to_std(z_string_data(z_loan(key_view)),
                                                 z_string_len(z_loan(key_view)));
      z_owned_string_t payload_string;
      z_bytes_to_string(z_sample_payload(sample), &payload_string);
      const std::string text = view_string_to_std(z_string_data(z_loan(payload_string)),
                                                  z_string_len(z_loan(payload_string)));
      z_drop(z_move(payload_string));

      if (commands_ == nullptr) {
        reject("sample", "command sink is not bound");
        return;
      }
      const std::string prefix_with_slash = prefix_ + "/";
      if (key.size() <= prefix_with_slash.size() ||
          key.compare(0, prefix_with_slash.size(), prefix_with_slash) != 0) {
        throw AdapterError("namespace_mismatch",
                           "key expression '" + key + "' is outside prefix '" + prefix_ + "'");
      }
      const std::string relative = key.substr(prefix_with_slash.size());
      const Json payload = Json::parse(text);

      if (relative == "cmd_vel") {
        commands_->command_chassis_velocity(payload, watchdog_ms_);
        commands_received_.fetch_add(1, std::memory_order_relaxed);
        return;
      }
      std::string group;
      if (extract_group(relative, "cmd/joint_target/", &group)) {
        commands_->publish_joint_target(group, payload);
        commands_received_.fetch_add(1, std::memory_order_relaxed);
        return;
      }
      if (extract_group(relative, "cmd/cartesian_target/", &group)) {
        commands_->publish_cartesian_target(group, payload);
        commands_received_.fetch_add(1, std::memory_order_relaxed);
        return;
      }
      if (relative == "follow_cartesian/_action/send_goal") {
        handle_send_goal(payload);
        return;
      }
      if (relative == "follow_cartesian/_action/cancel") {
        handle_cancel(payload);
        return;
      }
      throw AdapterError("unknown_topic", "unknown command key '" + key + "'");
    } catch (const AdapterError& exc) {
      reject("command", exc.what());
    } catch (const std::exception& exc) {
      reject("command", exc.what());
    }
  }

  static bool extract_group(const std::string& relative, const std::string& marker,
                            std::string* group) {
    if (relative.size() <= marker.size() ||
        relative.compare(0, marker.size(), marker) != 0) {
      return false;
    }
    const std::string candidate = relative.substr(marker.size());
    if (candidate.empty() || candidate.find('/') != std::string::npos) {
      return false;
    }
    *group = candidate;
    return true;
  }

  void handle_send_goal(const Json& parsed) {
    if (!parsed.is_object()) {
      throw AdapterError("invalid_payload", "send_goal requires a JSON object");
    }
    std::string goal_id;
    Json goal = parsed;
    if (parsed.contains("goal")) {
      if (!parsed.at("goal").is_object()) {
        throw AdapterError("invalid_payload", "send_goal 'goal' must be an object");
      }
      goal = parsed.at("goal");
    }
    if (parsed.contains("goal_id") && !parsed.at("goal_id").is_null()) {
      if (!parsed.at("goal_id").is_string()) {
        throw AdapterError("invalid_request", "goal_id must be a string");
      }
      goal_id = parsed.at("goal_id").as_string();
    }
    if (goal_id.empty()) {
      const std::uint64_t sequence = goal_sequence_.fetch_add(1) + 1;
      goal_id = "goal-zenoh_ext-" + std::to_string(sequence);
    }
    commands_->send_follow_cartesian(goal_id, goal);
    commands_received_.fetch_add(1, std::memory_order_relaxed);
  }

  void handle_cancel(const Json& parsed) {
    if (!parsed.is_object() || !parsed.contains("goal_id") ||
        !parsed.at("goal_id").is_string() || parsed.at("goal_id").as_string().empty()) {
      throw AdapterError("invalid_request",
                         "follow_cartesian cancel requires a non-empty string 'goal_id'");
    }
    commands_->cancel_follow_cartesian(parsed.at("goal_id").as_string());
    commands_received_.fetch_add(1, std::memory_order_relaxed);
  }

  std::string sn_;
  std::string prefix_;
  std::uint32_t watchdog_ms_ = 250;

  std::atomic<bool> initialized_{false};
  std::atomic<bool> started_{false};

  mutable std::mutex publish_mutex_;
  z_owned_session_t session_{};
  bool session_open_ = false;
  std::array<z_owned_publisher_t, kPublisherCount> publishers_{};
  std::array<bool, kPublisherCount> publisher_declared_{};
  std::array<z_owned_subscriber_t, kSubscriberCount> subscribers_{};
  std::array<bool, kSubscriberCount> subscriber_declared_{};

  std::atomic<std::uint64_t> subscriptions_total_{0};
  std::atomic<std::uint64_t> goal_sequence_{0};
  std::atomic<std::uint64_t> commands_received_{0};
  std::atomic<std::uint64_t> commands_rejected_{0};
  std::atomic<std::uint64_t> published_joint_states_{0};
  std::atomic<std::uint64_t> published_odom_{0};
  std::atomic<std::uint64_t> published_tf_{0};
  std::atomic<std::uint64_t> published_lidar_{0};
  std::atomic<std::uint64_t> published_system_state_{0};
  std::atomic<std::uint64_t> published_action_events_{0};
};

}  // namespace

std::unique_ptr<IBridgeAdapter> make_real_zenoh_adapter() {
  return std::make_unique<ZenohRealAdapter>();
}

}  // namespace shidou::bridge

#endif
