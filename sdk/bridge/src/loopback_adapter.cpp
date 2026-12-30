#include "loopback_adapter.hpp"

#include <functional>
#include <string>
#include <utility>

#include "adapter_internal.hpp"
#include "shidou_bridge/sn.hpp"
#include "shidou_sdk/client.hpp"

namespace shidou::bridge {
namespace {

using sdk::Json;

std::string to_lower_ascii(std::string text) {
  for (char& c : text) {
    if (c >= 'A' && c <= 'Z') {
      c = static_cast<char>(c - 'A' + 'a');
    }
  }
  return text;
}

// Returns the offset of the first malformed segment, or npos when every
// segment is a plain name or an allowed wildcard token.
std::size_t find_malformed_segment(const std::string& rel, bool allow_wildcards) {
  std::size_t start = 0;
  while (start <= rel.size()) {
    const std::size_t slash = rel.find('/', start);
    const bool is_last = slash == std::string::npos;
    const std::string segment =
        is_last ? rel.substr(start) : rel.substr(start, slash - start);
    const std::size_t star = segment.find('*');
    if (star != std::string::npos) {
      if (!allow_wildcards) {
        return start + star;
      }
      const bool exact_single = segment == "*";
      const bool trailing_glob = segment == "**" && is_last;
      if (!exact_single && !trailing_glob) {
        return start + star;
      }
    }
    if (is_last) {
      break;
    }
    start = slash + 1;
  }
  return std::string::npos;
}

using RealFactory = std::unique_ptr<IBridgeAdapter> (*)();

}  // namespace

LoopbackAdapter::LoopbackAdapter(std::string adapter_name, codec::Style style)
    : name_(std::move(adapter_name)), style_(style) {}

LoopbackAdapter::~LoopbackAdapter() { stop(); }

void LoopbackAdapter::init(const BridgeConfig& config, sdk::RobotClient& client,
                           ICommandSink* commands) {
  if (initialized_.load()) {
    throw BridgeError("adapter '" + name_ + "' is already initialized");
  }
  if (!config.sim_transport) {
    throw BridgeError("adapter '" + name_ + "' requires the simulator loopback transport");
  }
  if (commands == nullptr) {
    throw BridgeError("adapter '" + name_ + "' requires a bound command sink");
  }
  std::string sn;
  try {
    if (!config.sn.empty()) {
      sn = normalize_sn(config.sn);
      const std::string gateway_sn = client.sn();
      if (!gateway_sn.empty() && normalize_sn(gateway_sn) != sn) {
        throw BridgeError("configured sn does not match gateway serial '" + gateway_sn + "'");
      }
    } else {
      sn = normalize_sn(client.sn());
    }
  } catch (const SnError& exc) {
    throw BridgeError(std::string("invalid serial for adapter '") + name_ + "': " + exc.what());
  }
  std::string ns;
  try {
    if (style_ == codec::Style::Ros2) {
      ns = ros2_namespace(sn);
    } else if (config.zenoh_prefix.empty()) {
      ns = default_zenoh_prefix(sn);
    } else {
      ns = normalize_zenoh_prefix(config.zenoh_prefix);
    }
  } catch (const SnError& exc) {
    throw BridgeError(std::string("invalid namespace for adapter '") + name_ + "': " +
                      exc.what());
  }
  sn_ = std::move(sn);
  namespace_ = std::move(ns);
  host_ = config.sim_host;
  configured_port_ = config.sim_port;
  watchdog_ms_ = config.cmd_vel_deadman_ms;
  commands_ = commands;
  server_ = std::make_unique<LoopbackServer>(host_, configured_port_);
  server_->set_handler([this](const LoopbackRequest& request) { return handle_request(request); });
  initialized_.store(true);
}

void LoopbackAdapter::start() {
  if (!initialized_.load() || !server_) {
    throw BridgeError("adapter '" + name_ + "' must be initialized before start");
  }
  server_->start();
  started_.store(true);
}

void LoopbackAdapter::stop() {
  if (server_) {
    server_->stop();
  }
  started_.store(false);
}

std::string LoopbackAdapter::topic(const std::string& relative) const {
  return namespace_ + "/" + relative;
}

void LoopbackAdapter::require_in_namespace(const std::string& value, const std::string& what,
                                           bool allow_wildcards) const {
  const std::string prefix = namespace_ + "/";
  if (value.size() <= prefix.size() || value.compare(0, prefix.size(), prefix) != 0) {
    throw AdapterError("namespace_mismatch",
                       what + " '" + value + "' is outside namespace '" + namespace_ + "'");
  }
  const std::string rel = value.substr(prefix.size());
  if (rel.empty() || rel.front() == '/' || rel.back() == '/' ||
      rel.find("//") != std::string::npos) {
    throw AdapterError("invalid_topic", what + " '" + value + "' has malformed segments");
  }
  if (find_malformed_segment(rel, allow_wildcards) != std::string::npos) {
    if (!allow_wildcards && rel.find('*') != std::string::npos) {
      throw AdapterError("wildcard_not_allowed",
                         what + " '" + value + "' must not contain wildcard characters");
    }
    throw AdapterError("invalid_topic", what + " '" + value + "' has an invalid wildcard");
  }
}

std::string LoopbackAdapter::relative_path(const std::string& value) const {
  return value.substr(namespace_.size() + 1);
}

sdk::Json LoopbackAdapter::handle_request(const LoopbackRequest& request) {
  if (request.op == "ping") {
    Json result = Json::object();
    result["pong"] = true;
    result["adapter"] = name_;
    result["namespace"] = namespace_;
    return result;
  }
  if (request.op == "subscribe") {
    return subscribe_topic(request, true);
  }
  if (request.op == "unsubscribe") {
    return subscribe_topic(request, false);
  }
  if (request.op == "publish") {
    return publish_topic(request);
  }
  if (request.op == "action_send_goal") {
    return action_send_goal(request);
  }
  if (request.op == "action_cancel") {
    return action_cancel(request);
  }
  if (request.op == "service") {
    return service_call(request);
  }
  if (request.op == "stats") {
    Json result = Json::object();
    result["adapter"] = stats();
    result["bridge"] = commands_ != nullptr ? commands_->bridge_stats() : Json::object();
    return result;
  }
  if (request.op == "shutdown") {
    if (commands_ == nullptr) {
      throw AdapterError("internal_error", "command sink is not bound");
    }
    commands_->request_shutdown();
    Json result = Json::object();
    result["shutting_down"] = true;
    result["adapter"] = name_;
    return result;
  }
  throw AdapterError("unsupported_op", "unsupported loopback op '" + request.op + "'");
}

sdk::Json LoopbackAdapter::subscribe_topic(const LoopbackRequest& request, bool subscribe) {
  const Json& body = request.body;
  if (!body.contains("topic") || !body.at("topic").is_string()) {
    throw AdapterError("invalid_request", "subscribe requires a string 'topic'");
  }
  const std::string pattern = body.at("topic").as_string();
  require_in_namespace(pattern, "topic", true);
  if (!server_) {
    throw AdapterError("internal_error", "loopback server is not initialized");
  }
  if (subscribe) {
    server_->subscribe(request.connection_id, pattern);
    subscriptions_total_.fetch_add(1, std::memory_order_relaxed);
  } else {
    server_->unsubscribe(request.connection_id, pattern);
  }
  Json result = Json::object();
  result["topic"] = pattern;
  result["subscribed"] = subscribe;
  return result;
}

sdk::Json LoopbackAdapter::publish_topic(const LoopbackRequest& request) {
  const Json& body = request.body;
  if (!body.contains("topic") || !body.at("topic").is_string()) {
    throw AdapterError("invalid_request", "publish requires a string 'topic'");
  }
  if (!body.contains("payload") || !body.at("payload").is_object()) {
    throw AdapterError("invalid_payload", "publish requires an object 'payload'");
  }
  const std::string target = body.at("topic").as_string();
  require_in_namespace(target, "topic", false);
  const std::string rel = relative_path(target);
  const Json& payload = body.at("payload");
  auto dispatch = [this](const std::function<Json()>& action) -> Json {
    if (commands_ == nullptr) {
      throw AdapterError("internal_error", "command sink is not bound");
    }
    try {
      Json result = action();
      commands_received_.fetch_add(1, std::memory_order_relaxed);
      return result;
    } catch (const AdapterError&) {
      commands_rejected_.fetch_add(1, std::memory_order_relaxed);
      throw;
    } catch (const std::exception& exc) {
      commands_rejected_.fetch_add(1, std::memory_order_relaxed);
      throw AdapterError("forward_failed", exc.what());
    }
  };
  if (rel == "cmd_vel") {
    return dispatch([this, &payload] {
      return commands_->command_chassis_velocity(payload, watchdog_ms_);
    });
  }
  const std::string joint_prefix = "cmd/joint_target/";
  if (rel.size() > joint_prefix.size() &&
      rel.compare(0, joint_prefix.size(), joint_prefix) == 0) {
    const std::string group = rel.substr(joint_prefix.size());
    if (group.find('/') != std::string::npos) {
      throw AdapterError("invalid_topic", "topic '" + target + "' has an invalid target group");
    }
    return dispatch([this, &group, &payload] {
      return commands_->publish_joint_target(group, payload);
    });
  }
  const std::string cartesian_prefix = "cmd/cartesian_target/";
  if (rel.size() > cartesian_prefix.size() &&
      rel.compare(0, cartesian_prefix.size(), cartesian_prefix) == 0) {
    const std::string group = rel.substr(cartesian_prefix.size());
    if (group.find('/') != std::string::npos) {
      throw AdapterError("invalid_topic", "topic '" + target + "' has an invalid target group");
    }
    return dispatch([this, &group, &payload] {
      return commands_->publish_cartesian_target(group, payload);
    });
  }
  const bool read_only =
      rel == "joint_states" || rel == "odom" || rel == "tf" || rel == "lidar/points" ||
      rel == "system_state" || rel == "follow_cartesian" ||
      rel.compare(0, std::string("follow_cartesian/").size(), "follow_cartesian/") == 0;
  if (read_only) {
    throw AdapterError("read_only_topic",
                       "topic '" + target + "' is published by the bridge only");
  }
  throw AdapterError("unknown_topic", "unknown topic '" + target + "'");
}

sdk::Json LoopbackAdapter::action_send_goal(const LoopbackRequest& request) {
  const Json& body = request.body;
  const std::string endpoint = topic("follow_cartesian");
  if (body.contains("action")) {
    if (!body.at("action").is_string()) {
      throw AdapterError("invalid_request", "action must be a string");
    }
    const std::string requested = body.at("action").as_string();
    require_in_namespace(requested, "action", false);
    if (requested != endpoint) {
      throw AdapterError("unknown_action", "unknown action '" + requested + "'");
    }
  }
  if (!body.contains("goal") || !body.at("goal").is_object()) {
    throw AdapterError("invalid_payload", "action_send_goal requires an object 'goal'");
  }
  std::string goal_id;
  if (body.contains("goal_id") && !body.at("goal_id").is_null()) {
    if (!body.at("goal_id").is_string()) {
      throw AdapterError("invalid_request", "goal_id must be a string");
    }
    goal_id = body.at("goal_id").as_string();
  }
  if (goal_id.empty()) {
    const std::uint64_t sequence = goal_sequence_.fetch_add(1) + 1;
    goal_id = "goal-" + name_ + "-" + std::to_string(sequence);
  }
  if (commands_ == nullptr) {
    throw AdapterError("internal_error", "command sink is not bound");
  }
  const Json& goal = body.at("goal");
  try {
    Json result = commands_->send_follow_cartesian(goal_id, goal);
    commands_received_.fetch_add(1, std::memory_order_relaxed);
    if (!result.is_object()) {
      result = Json::object();
    }
    if (!result.contains("goal_id")) {
      result["goal_id"] = goal_id;
    }
    return result;
  } catch (const AdapterError&) {
    commands_rejected_.fetch_add(1, std::memory_order_relaxed);
    throw;
  } catch (const std::exception& exc) {
    commands_rejected_.fetch_add(1, std::memory_order_relaxed);
    throw AdapterError("forward_failed", exc.what());
  }
}

sdk::Json LoopbackAdapter::action_cancel(const LoopbackRequest& request) {
  const Json& body = request.body;
  const std::string endpoint = topic("follow_cartesian");
  if (body.contains("action")) {
    if (!body.at("action").is_string()) {
      throw AdapterError("invalid_request", "action must be a string");
    }
    const std::string requested = body.at("action").as_string();
    require_in_namespace(requested, "action", false);
    if (requested != endpoint) {
      throw AdapterError("unknown_action", "unknown action '" + requested + "'");
    }
  }
  if (!body.contains("goal_id") || !body.at("goal_id").is_string()) {
    throw AdapterError("invalid_request", "action_cancel requires a string 'goal_id'");
  }
  const std::string goal_id = body.at("goal_id").as_string();
  if (goal_id.empty()) {
    throw AdapterError("invalid_request", "goal_id must not be empty");
  }
  if (commands_ == nullptr) {
    throw AdapterError("internal_error", "command sink is not bound");
  }
  try {
    Json result = commands_->cancel_follow_cartesian(goal_id);
    commands_received_.fetch_add(1, std::memory_order_relaxed);
    return result;
  } catch (const AdapterError&) {
    commands_rejected_.fetch_add(1, std::memory_order_relaxed);
    throw;
  } catch (const std::exception& exc) {
    commands_rejected_.fetch_add(1, std::memory_order_relaxed);
    throw AdapterError("forward_failed", exc.what());
  }
}

sdk::Json LoopbackAdapter::service_call(const LoopbackRequest& request) {
  const Json& body = request.body;
  if (!body.contains("name") || !body.at("name").is_string() ||
      body.at("name").as_string().empty()) {
    throw AdapterError("invalid_request", "service requires a non-empty string 'name'");
  }
  const std::string service_name = body.at("name").as_string();
  const Json empty = Json::object();
  const Json& params = (body.contains("params") && body.at("params").is_object())
                           ? body.at("params")
                           : empty;
  if (commands_ == nullptr) {
    throw AdapterError("internal_error", "command sink is not bound");
  }
  auto get_str = [&](const char* key, const std::string& fallback = "") {
    if (!params.contains(key)) {
      return fallback;
    }
    if (!params.at(key).is_string()) {
      throw AdapterError("invalid_payload", std::string(key) + " must be a string");
    }
    return params.at(key).as_string();
  };
  auto get_num = [&](const char* key, double fallback) {
    if (!params.contains(key)) {
      return fallback;
    }
    if (!params.at(key).is_number()) {
      throw AdapterError("invalid_payload", std::string(key) + " must be a number");
    }
    return params.at(key).as_double();
  };
  auto get_bool = [&](const char* key, bool fallback) {
    if (!params.contains(key)) {
      return fallback;
    }
    if (!params.at(key).is_bool()) {
      throw AdapterError("invalid_payload", std::string(key) + " must be a boolean");
    }
    return params.at(key).as_bool();
  };

  auto dispatch = [this](const std::function<Json()>& fn) -> Json {
    try {
      Json out = fn();
      commands_received_.fetch_add(1, std::memory_order_relaxed);
      return out;
    } catch (const AdapterError&) {
      commands_rejected_.fetch_add(1, std::memory_order_relaxed);
      throw;
    } catch (const std::exception& exc) {
      commands_rejected_.fetch_add(1, std::memory_order_relaxed);
      throw AdapterError("forward_failed", exc.what());
    }
  };

  if (service_name == "enable") {
    return dispatch([&] { return commands_->enable_group(get_str("group"), get_str("mode")); });
  }
  if (service_name == "disable") {
    return dispatch([&] {
      return commands_->disable_group(get_str("group"), get_bool("immediate", false));
    });
  }
  if (service_name == "safe_disable") {
    return dispatch([&] {
      return commands_->safe_disable_group(get_str("group"), get_num("damping_s", 1.5),
                                           get_num("kd", 3.0));
    });
  }
  if (service_name == "stop") {
    return dispatch([&] { return commands_->stop_group(get_str("group")); });
  }
  if (service_name == "estop") {
    return dispatch([&] { return commands_->estop(get_str("reason", "bridge_estop")); });
  }
  if (service_name == "clear_fault") {
    return dispatch([&] {
      return commands_->clear_fault(get_str("group"), get_str("reason", "bridge_clear_fault"));
    });
  }
  if (service_name == "switch_mode") {
    return dispatch([&] { return commands_->switch_mode(get_str("group"), get_str("mode")); });
  }
  if (service_name == "set_gripper") {
    return dispatch([&] {
      GripperGoal goal;
      goal.side = get_str("side", "both");
      goal.position = get_num("position", 0.0);
      goal.max_effort = get_num("max_effort", 20.0);
      goal.max_vel = get_num("max_vel", 1.0);
      return commands_->command_gripper(goal);
    });
  }
  if (service_name == "set_lift") {
    return dispatch([&] {
      return commands_->command_lift(get_num("height_m", 0.0), get_num("max_vel_mps", 0.05));
    });
  }
  if (service_name == "execute_trajectory") {
    JointTrajectoryGoal goal;
    goal.group = get_str("group");
    goal.goal_tolerance_rad = get_num("goal_tolerance_rad", 0.0);
    goal.path_tolerance_rad = get_num("path_tolerance_rad", 0.0);
    if (!params.contains("joint_names") || !params.at("joint_names").is_array()) {
      commands_rejected_.fetch_add(1, std::memory_order_relaxed);
      throw AdapterError("invalid_payload", "execute_trajectory requires array 'joint_names'");
    }
    for (const Json& item : params.at("joint_names").as_array()) {
      if (!item.is_string()) {
        commands_rejected_.fetch_add(1, std::memory_order_relaxed);
        throw AdapterError("invalid_payload", "joint_names entries must be strings");
      }
      goal.joint_names.push_back(item.as_string());
    }
    if (!params.contains("points") || !params.at("points").is_array()) {
      commands_rejected_.fetch_add(1, std::memory_order_relaxed);
      throw AdapterError("invalid_payload", "execute_trajectory requires array 'points'");
    }
    for (const Json& item : params.at("points").as_array()) {
      if (!item.is_object() || !item.contains("positions") ||
          !item.at("positions").is_array()) {
        commands_rejected_.fetch_add(1, std::memory_order_relaxed);
        throw AdapterError("invalid_payload",
                           "each trajectory point requires array 'positions'");
      }
      TrajectoryPoint pt;
      if (item.contains("time_from_start_s") && item.at("time_from_start_s").is_number()) {
        pt.time_from_start_s = item.at("time_from_start_s").as_double();
      }
      for (const Json& v : item.at("positions").as_array()) {
        if (!v.is_number()) {
          commands_rejected_.fetch_add(1, std::memory_order_relaxed);
          throw AdapterError("invalid_payload", "trajectory positions must be numbers");
        }
        pt.positions.push_back(v.as_double());
      }
      if (item.contains("velocities") && item.at("velocities").is_array()) {
        for (const Json& v : item.at("velocities").as_array()) {
          if (!v.is_number()) {
            commands_rejected_.fetch_add(1, std::memory_order_relaxed);
            throw AdapterError("invalid_payload", "trajectory velocities must be numbers");
          }
          pt.velocities.push_back(v.as_double());
        }
      }
      goal.points.push_back(std::move(pt));
    }
    std::uint64_t feedback_count = 0;
    const TrajectoryResult res = commands_->execute_joint_trajectory(
        goal, [] { return false; },
        [&feedback_count](const TrajectoryFeedback&) { ++feedback_count; });
    commands_received_.fetch_add(1, std::memory_order_relaxed);
    Json out = Json::object();
    out["succeeded"] = res.succeeded;
    out["canceled"] = res.canceled;
    out["error_code"] = static_cast<std::int64_t>(res.error_code);
    out["message"] = res.message;
    out["feedback_count"] = static_cast<std::int64_t>(feedback_count);
    if (!res.succeeded) {
      commands_rejected_.fetch_add(1, std::memory_order_relaxed);
    }
    return out;
  }
  throw AdapterError("unknown_service", "unknown service '" + service_name + "'");
}

void LoopbackAdapter::publish_joint_states(const JointStateSnapshot& state) {
  if (!started_.load() || !server_) {
    return;
  }
  server_->broadcast(topic("joint_states"), codec::joint_state_payload(style_, state, sn_));
  published_joint_states_.fetch_add(1, std::memory_order_relaxed);
}

void LoopbackAdapter::publish_odom(const OdomSnapshot& odom) {
  if (!started_.load() || !server_) {
    return;
  }
  server_->broadcast(topic("odom"), codec::odom_payload(style_, odom, sn_));
  published_odom_.fetch_add(1, std::memory_order_relaxed);
  server_->broadcast(topic("tf"), codec::tf_payload(style_, odom, sn_));
  published_tf_.fetch_add(1, std::memory_order_relaxed);
}

void LoopbackAdapter::publish_lidar_points(const sdk::Json& payload) {
  if (!started_.load() || !server_) {
    return;
  }
  server_->broadcast(topic("lidar/points"), codec::lidar_payload(style_, payload, sn_));
  published_lidar_.fetch_add(1, std::memory_order_relaxed);
}

void LoopbackAdapter::publish_system_state(const SystemStateSnapshot& state) {
  if (!started_.load() || !server_) {
    return;
  }
  server_->broadcast(topic("system_state"), codec::system_state_payload(style_, state));
  published_system_state_.fetch_add(1, std::memory_order_relaxed);
}

void LoopbackAdapter::publish_action_update(const ActionUpdate& update) {
  if (!started_.load() || !server_) {
    return;
  }
  const char* relative = "follow_cartesian/_action/status";
  if (update.kind == ActionEventKind::Feedback) {
    relative = "follow_cartesian/_action/feedback";
  } else if (update.kind == ActionEventKind::Result) {
    relative = "follow_cartesian/_action/result";
  }
  server_->broadcast(topic(relative), codec::action_payload(style_, update, sn_));
  published_action_events_.fetch_add(1, std::memory_order_relaxed);
}

sdk::Json LoopbackAdapter::topics_json() const {
  Json topics = Json::object();
  topics["joint_states"] = topic("joint_states");
  topics["odom"] = topic("odom");
  topics["tf"] = topic("tf");
  topics["lidar_points"] = topic("lidar/points");
  topics["system_state"] = topic("system_state");
  topics["cmd_joint_target_prefix"] = topic("cmd/joint_target/");
  topics["cmd_cartesian_target_prefix"] = topic("cmd/cartesian_target/");
  topics["cmd_vel"] = topic("cmd_vel");
  topics["follow_cartesian"] = topic("follow_cartesian");
  topics["action_status"] = topic("follow_cartesian/_action/status");
  topics["action_feedback"] = topic("follow_cartesian/_action/feedback");
  topics["action_result"] = topic("follow_cartesian/_action/result");
  return topics;
}

sdk::Json LoopbackAdapter::stats() const {
  Json result = Json::object();
  result["adapter"] = name_;
  result["style"] = style_ == codec::Style::Ros2 ? "ros2" : "zenoh_ext";
  result["transport"] = transport_kind();
  result["sn"] = sn_;
  result["namespace"] = namespace_;
  result["host"] = host_;
  result["port"] = server_ ? server_->port() : configured_port_;
  result["initialized"] = initialized_.load();
  result["started"] = started_.load();
  LoopbackServer::Stats server_stats;
  if (server_) {
    server_stats = server_->stats();
  }
  result["connections_total"] = server_stats.connections_total;
  result["connections_active"] = server_stats.connections_active;
  result["frames_received"] = server_stats.frames_received;
  result["broadcasts"] = server_stats.broadcasts;
  result["dropped"] = server_stats.dropped;
  result["subscriptions_total"] = subscriptions_total_.load();
  result["commands_received"] = commands_received_.load();
  result["commands_rejected"] = commands_rejected_.load();
  result["published_joint_states"] = published_joint_states_.load();
  result["published_odom"] = published_odom_.load();
  result["published_tf"] = published_tf_.load();
  result["published_lidar"] = published_lidar_.load();
  result["published_system_state"] = published_system_state_.load();
  result["published_action_events"] = published_action_events_.load();
  return result;
}

std::uint16_t LoopbackAdapter::sim_port() const {
  return server_ ? server_->port() : configured_port_;
}

namespace {

class AdapterFacade : public IBridgeAdapter {
 public:
  AdapterFacade(std::string name, codec::Style style, RealFactory factory)
      : name_(std::move(name)), sim_(name_, style), factory_(factory) {}

  std::string name() const override { return name_; }

  std::string namespace_prefix() const override {
    return real_ ? real_->namespace_prefix() : sim_.namespace_prefix();
  }

  std::string transport_kind() const override {
    return real_ ? real_->transport_kind() : sim_.transport_kind();
  }

  void init(const BridgeConfig& config, sdk::RobotClient& client) override {
    const std::string backend = to_lower_ascii(config.backend);
    if (backend == name_) {
      real_ = factory_ ? factory_() : nullptr;
      if (!real_) {
        throw BridgeError("backend '" + name_ +
                          "' requires building shidou_bridge with the matching real transport "
                          "option and source file; see sdk/bridge/README.md");
      }
      real_->bind_commands(commands_);
      real_->init(config, client);
      return;
    }
    if (backend != "sim") {
      throw BridgeError("adapter '" + name_ + "' does not support backend '" + config.backend +
                        "'");
    }
    sim_.init(config, client, commands_);
  }

  void start() override {
    if (real_) {
      real_->start();
    } else {
      sim_.start();
    }
  }

  void stop() override {
    if (real_) {
      real_->stop();
    } else {
      sim_.stop();
    }
  }

  void publish_joint_states(const JointStateSnapshot& state) override {
    if (real_) {
      real_->publish_joint_states(state);
    } else {
      sim_.publish_joint_states(state);
    }
  }

  void publish_odom(const OdomSnapshot& odom) override {
    if (real_) {
      real_->publish_odom(odom);
    } else {
      sim_.publish_odom(odom);
    }
  }

  void publish_lidar_points(const sdk::Json& payload) override {
    if (real_) {
      real_->publish_lidar_points(payload);
    } else {
      sim_.publish_lidar_points(payload);
    }
  }

  void publish_system_state(const SystemStateSnapshot& state) override {
    if (real_) {
      real_->publish_system_state(state);
    } else {
      sim_.publish_system_state(state);
    }
  }

  void publish_action_update(const ActionUpdate& update) override {
    if (real_) {
      real_->publish_action_update(update);
    } else {
      sim_.publish_action_update(update);
    }
  }

  void publish_model_assets(const ModelAssetsSnapshot& assets) override {
    if (real_) {
      real_->publish_model_assets(assets);
    }
  }

  sdk::Json stats() const override { return real_ ? real_->stats() : sim_.stats(); }

  std::uint16_t sim_port() const override {
    return real_ ? real_->sim_port() : sim_.sim_port();
  }

 private:
  std::string name_;
  LoopbackAdapter sim_;
  RealFactory factory_;
  std::unique_ptr<IBridgeAdapter> real_;
};

}  // namespace

std::unique_ptr<IBridgeAdapter> create_adapter(const std::string& name) {
  const std::string normalized = to_lower_ascii(name);
  if (normalized == "ros2") {
    return make_ros2_adapter();
  }
  if (normalized == "zenoh_ext") {
    return make_zenoh_ext_adapter();
  }
  throw BridgeError("unknown bridge adapter '" + name + "'");
}

std::unique_ptr<IBridgeAdapter> make_ros2_adapter() {
  return std::make_unique<AdapterFacade>("ros2", codec::Style::Ros2, make_real_ros2_adapter);
}

std::unique_ptr<IBridgeAdapter> make_zenoh_ext_adapter() {
  return std::make_unique<AdapterFacade>("zenoh_ext", codec::Style::ZenohExt,
                                         make_real_zenoh_adapter);
}

}  // namespace shidou::bridge
