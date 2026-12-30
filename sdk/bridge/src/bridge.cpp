#include "shidou_bridge/bridge.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "shidou_bridge/codec.hpp"
#include "shidou_bridge/sn.hpp"
#include "shidou_sdk/client.hpp"
#include "shidou_sdk/errors.hpp"
#include "shidou_sdk/pacer.hpp"

namespace shidou::bridge {
namespace {

using sdk::Json;

std::uint64_t monotonic_now_ns() {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

std::string to_lower_ascii(std::string text) {
  for (char& c : text) {
    if (c >= 'A' && c <= 'Z') {
      c = static_cast<char>(c - 'A' + 'a');
    }
  }
  return text;
}

std::string to_upper_ascii(std::string text) {
  for (char& c : text) {
    if (c >= 'a' && c <= 'z') {
      c = static_cast<char>(c - 'a' + 'A');
    }
  }
  return text;
}

bool is_known_group(const std::string& group) {
  return group == "left_arm" || group == "right_arm" || group == "dual_arm" ||
         group == "grippers" || group == "lift" || group == "chassis";
}

bool is_whole_body_group(const std::string& group) {
  return group.empty() || group == "all" || group == "whole_body";
}

bool is_trajectory_group(const std::string& group) {
  return group == "left_arm" || group == "right_arm" || group == "dual_arm" ||
         group == "lift";
}

std::string read_text_file(const std::filesystem::path& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) {
    return "";
  }
  std::ostringstream buffer;
  buffer << input.rdbuf();
  return buffer.str();
}

void write_text_file(const std::filesystem::path& path, const std::string& content) {
  if (path.has_parent_path()) {
    std::filesystem::create_directories(path.parent_path());
  }
  std::ofstream output(path, std::ios::binary | std::ios::trunc);
  if (!output) {
    throw BridgeError("failed to write file '" + path.string() + "'");
  }
  output.write(content.data(), static_cast<std::streamsize>(content.size()));
  output.close();
}

// Rewrites relative mesh filename="..." URIs inside URDF XML to absolute
// file:// URIs rooted at cache_root when the referenced file exists on disk.
std::string rewrite_urdf_mesh_uris(const std::string& urdf_xml,
                                   const std::filesystem::path& cache_root) {
  std::string out;
  out.reserve(urdf_xml.size() + 256);
  const std::string marker = "filename=\"";
  std::size_t pos = 0;
  while (pos < urdf_xml.size()) {
    const std::size_t found = urdf_xml.find(marker, pos);
    if (found == std::string::npos) {
      out.append(urdf_xml, pos, std::string::npos);
      break;
    }
    const std::size_t value_start = found + marker.size();
    const std::size_t value_end = urdf_xml.find('"', value_start);
    if (value_end == std::string::npos) {
      out.append(urdf_xml, pos, std::string::npos);
      break;
    }
    out.append(urdf_xml, pos, value_start - pos);
    const std::string raw = urdf_xml.substr(value_start, value_end - value_start);
    if (raw.rfind("file://", 0) == 0 || raw.rfind("package://", 0) == 0 ||
        (!raw.empty() && raw[0] == '/')) {
      out.append(raw);
    } else {
      const std::filesystem::path candidate = cache_root / std::filesystem::path(raw);
      std::error_code ec;
      if (!raw.empty() && std::filesystem::is_regular_file(candidate, ec)) {
        const std::string posix = std::filesystem::weakly_canonical(candidate, ec).generic_string();
        if (!posix.empty() && posix[0] == '/') {
          out.append("file://");
        } else {
          out.append("file:///");
        }
        out.append(posix);
      } else {
        out.append(raw);
      }
    }
    out.push_back('"');
    pos = value_end + 1;
  }
  return out;
}

double interpolate_value(double p0, double p1, double v0, double v1, double dt, double t,
                         bool cubic) {
  if (dt <= 1e-9) {
    return p1;
  }
  const double u = std::clamp(t / dt, 0.0, 1.0);
  if (!cubic) {
    return p0 + (p1 - p0) * u;
  }
  const double u2 = u * u;
  const double u3 = u2 * u;
  const double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
  const double h10 = u3 - 2.0 * u2 + u;
  const double h01 = -2.0 * u3 + 3.0 * u2;
  const double h11 = u3 - u2;
  return h00 * p0 + h10 * dt * v0 + h01 * p1 + h11 * dt * v1;
}

double interpolate_velocity(double p0, double p1, double v0, double v1, double dt, double t,
                            bool cubic) {
  if (dt <= 1e-9) {
    return v1;
  }
  if (!cubic) {
    return (p1 - p0) / dt;
  }
  const double u = std::clamp(t / dt, 0.0, 1.0);
  const double u2 = u * u;
  const double dh00 = (6.0 * u2 - 6.0 * u) / dt;
  const double dh10 = 3.0 * u2 - 4.0 * u + 1.0;
  const double dh01 = (-6.0 * u2 + 6.0 * u) / dt;
  const double dh11 = 3.0 * u2 - 2.0 * u;
  return dh00 * p0 + dh10 * v0 + dh01 * p1 + dh11 * v1;
}

}  // namespace

struct BridgeRuntime::Impl {
  struct ActionRecord {
    std::string goal_id;
    std::string action_id;
    std::string planning_group;
    std::string base_frame;
    std::string ee_frame;
    std::size_t waypoint_count = 0;
    std::string status;
    double progress_pct = 0.0;
    std::uint64_t start_ns = 0;
    std::uint64_t duration_ms = 0;
    std::uint64_t interval_ms = 0;
    std::uint64_t next_feedback_ns = 0;
    bool upstream = false;
    bool terminal = false;
    std::shared_ptr<sdk::Subscription<Json>> upstream_sub;
  };

  explicit Impl(BridgeConfig in_config) : config(std::move(in_config)) {}

  BridgeConfig config;
  std::string sn;
  std::string snake;
  std::string ros2_ns;
  std::string zenoh_ns;

  std::mutex lifecycle_mutex;
  bool start_attempted = false;
  bool needs_cleanup = false;
  std::atomic<bool> running{false};
  std::atomic<bool> shutdown_requested{false};

  std::unique_ptr<sdk::RobotClient> client;
  std::vector<std::unique_ptr<IBridgeAdapter>> adapters;

  std::shared_ptr<sdk::Subscription<shidou::v1::MotionSummary>> motion_sub;
  std::shared_ptr<sdk::Subscription<shidou::v1::RobotGlobalState>> state_sub;
  std::shared_ptr<sdk::Subscription<shidou::v1::NavPoseState>> pose_sub;
  std::shared_ptr<sdk::Subscription<Json>> lidar_sub;

  mutable std::mutex lidar_mutex;
  std::uint64_t lidar_next_ns = 0;

  mutable std::mutex lease_mutex;
  std::map<std::string, std::shared_ptr<sdk::LeaseGuard>> leases;

  mutable std::mutex joint_state_mutex;
  std::optional<JointStateSnapshot> latest_joints;

  mutable std::mutex assets_mutex;
  std::optional<ModelAssetsSnapshot> assets;

  mutable std::mutex trajectory_mutex;
  std::map<std::string, std::shared_ptr<std::atomic<bool>>> trajectory_cancels;
  std::atomic<std::uint64_t> trajectory_sequence{0};

  mutable std::mutex chassis_mutex;
  bool chassis_moving = false;
  std::uint64_t chassis_last_cmd_ns = 0;
  std::uint32_t chassis_watchdog_ms = 250;

  mutable std::mutex action_mutex;
  std::map<std::string, ActionRecord> actions;

  std::atomic<bool> worker_stop{false};
  std::thread worker;

  std::atomic<std::uint64_t> joint_targets_forwarded{0};
  std::atomic<std::uint64_t> cartesian_targets_forwarded{0};
  std::atomic<std::uint64_t> chassis_commands_forwarded{0};
  std::atomic<std::uint64_t> watchdog_stops{0};
  std::atomic<std::uint64_t> action_goals{0};
  std::atomic<std::uint64_t> action_cancels{0};
  std::atomic<std::uint64_t> action_terminal{0};
  std::atomic<std::uint64_t> trajectories_executed{0};
  std::atomic<std::uint64_t> trajectories_canceled{0};
  std::atomic<std::uint64_t> services_called{0};
  std::atomic<std::uint64_t> joint_states_published{0};
  std::atomic<std::uint64_t> odom_published{0};
  std::atomic<std::uint64_t> lidar_published{0};
  std::atomic<std::uint64_t> lidar_dropped{0};
  std::atomic<std::uint64_t> system_states_published{0};
  std::atomic<std::uint64_t> leases_acquired{0};
  std::atomic<std::uint64_t> leases_released{0};
  std::atomic<std::uint64_t> errors{0};

  static ActionUpdate make_status(const ActionRecord& record, const std::string& status,
                                  const std::string& detail) {
    ActionUpdate update;
    update.kind = ActionEventKind::Status;
    update.goal_id = record.goal_id;
    update.action_id = record.action_id;
    update.status = status;
    update.progress_pct = record.progress_pct;
    update.detail = detail;
    return update;
  }

  static ActionUpdate make_feedback(const ActionRecord& record, const std::string& status,
                                    const std::string& detail) {
    ActionUpdate update;
    update.kind = ActionEventKind::Feedback;
    update.goal_id = record.goal_id;
    update.action_id = record.action_id;
    update.status = status;
    update.progress_pct = record.progress_pct;
    update.detail = detail;
    return update;
  }

  static ActionUpdate make_result(const ActionRecord& record, const std::string& status,
                                  Json result) {
    ActionUpdate update;
    update.kind = ActionEventKind::Result;
    update.goal_id = record.goal_id;
    update.action_id = record.action_id;
    update.status = status;
    update.progress_pct = record.progress_pct;
    update.detail = "action result";
    update.result = std::move(result);
    return update;
  }

  static Json finish_result(const ActionRecord& record, const std::string& state) {
    Json result = Json::object();
    result["completed"] = state == "SUCCEEDED";
    result["canceled"] = state == "CANCELED";
    result["goal_id"] = record.goal_id;
    result["action_id"] = record.action_id;
    result["planning_group"] = record.planning_group;
    result["waypoint_count"] = static_cast<std::int64_t>(record.waypoint_count);
    result["state"] = state;
    return result;
  }

  void emit_action(const ActionUpdate& update) {
    for (auto& adapter : adapters) {
      try {
        adapter->publish_action_update(update);
      } catch (...) {
      }
    }
  }

  std::shared_ptr<sdk::LeaseGuard> lease_for(const std::string& group,
                                             const std::string& mode = "") {
    std::lock_guard<std::mutex> lock(lease_mutex);
    auto existing = leases.find(group);
    if (existing != leases.end() && existing->second && !existing->second->is_released()) {
      return existing->second;
    }
    if (!client) {
      throw AdapterError("not_connected", "bridge is not connected to the gateway");
    }
    sdk::LeaseOptions options;
    if (group == "whole_body") {
      options.group_mask = sdk::kGroupWholeBody;
    } else if (group == "dual_arm") {
      options.group_mask = sdk::kGroupDualArm;
      options.groups = {"left_arm", "right_arm"};
    } else {
      options.groups = {group};
    }
    options.mode = mode.empty() ? config.default_mode : to_upper_ascii(mode);
    options.delegated = true;
    options.ttl_ms = config.lease_ttl_ms;
    options.display_name = "shidou_bridge";
    options.renew_interval_s = config.lease_renew_interval_s;
    options.stop_before_release = false;
    std::shared_ptr<sdk::LeaseGuard> guard;
    try {
      guard = std::shared_ptr<sdk::LeaseGuard>(client->acquire_control(options));
    } catch (const std::exception& exc) {
      throw AdapterError("lease_denied", std::string("failed to acquire lease for group '") +
                                             group + "': " + exc.what());
    }
    if (existing != leases.end()) {
      leases.erase(existing);
    }
    auto inserted = leases.emplace(group, guard);
    leases_acquired.fetch_add(1, std::memory_order_relaxed);
    return inserted.first->second;
  }

  void on_motion(const shidou::v1::MotionSummary& summary) {
    JointStateSnapshot snapshot;
    snapshot.stamp_ns = summary.mono_time_ns;
    snapshot.names.reserve(summary.joints.size());
    snapshot.positions.reserve(summary.joints.size());
    snapshot.velocities.reserve(summary.joints.size());
    snapshot.efforts.reserve(summary.joints.size());
    for (const auto& joint : summary.joints) {
      snapshot.names.push_back(joint.joint_name);
      snapshot.positions.push_back(joint.position);
      snapshot.velocities.push_back(joint.velocity);
      snapshot.efforts.push_back(joint.torque);
    }
    {
      std::lock_guard<std::mutex> lock(joint_state_mutex);
      latest_joints = snapshot;
    }
    for (auto& adapter : adapters) {
      adapter->publish_joint_states(snapshot);
    }
    joint_states_published.fetch_add(1, std::memory_order_relaxed);
  }

  void on_state(const shidou::v1::RobotGlobalState& state) {
    SystemStateSnapshot snapshot;
    snapshot.stamp_ns = state.mono_time_ns;
    snapshot.sn = sn;
    snapshot.hardware_sku = state.hardware_sku;
    snapshot.system_health = codec::system_health_name(state.system_health);
    snapshot.estop_latched =
        state.system_health == shidou::v1::SystemHealth::SYSTEM_HEALTH_ESTOP;
    if (state.motion.has_value()) {
      snapshot.system_mode = codec::system_mode_name(state.motion->system_mode);
      snapshot.joint_count = state.motion->joints.size();
      snapshot.group_count = state.motion->groups.size();
      if (state.motion->system_mode == shidou::v1::SystemMode::SYSTEM_MODE_ESTOP) {
        snapshot.estop_latched = true;
      }
    } else {
      snapshot.system_mode = "UNSPECIFIED";
    }
    snapshot.fault_count = state.active_faults.size();
    for (auto& adapter : adapters) {
      adapter->publish_system_state(snapshot);
    }
    system_states_published.fetch_add(1, std::memory_order_relaxed);
  }

  void on_pose(const shidou::v1::NavPoseState& pose) {
    OdomSnapshot snapshot;
    snapshot.stamp_ns = pose.mono_time_ns;
    snapshot.frame_id = pose.map_frame.empty() ? "map" : pose.map_frame;
    snapshot.child_frame_id = "base_link";
    if (pose.pose_3d.has_value()) {
      if (pose.pose_3d->position.has_value()) {
        snapshot.px = pose.pose_3d->position->x;
        snapshot.py = pose.pose_3d->position->y;
        snapshot.pz = pose.pose_3d->position->z;
      }
      if (pose.pose_3d->orientation.has_value()) {
        snapshot.qx = pose.pose_3d->orientation->x;
        snapshot.qy = pose.pose_3d->orientation->y;
        snapshot.qz = pose.pose_3d->orientation->z;
        snapshot.qw = pose.pose_3d->orientation->w;
      }
    }
    if (pose.velocity_body.has_value()) {
      if (pose.velocity_body->linear.has_value()) {
        snapshot.linear_x = pose.velocity_body->linear->x;
        snapshot.linear_y = pose.velocity_body->linear->y;
        snapshot.linear_z = pose.velocity_body->linear->z;
      }
      if (pose.velocity_body->angular.has_value()) {
        snapshot.angular_x = pose.velocity_body->angular->x;
        snapshot.angular_y = pose.velocity_body->angular->y;
        snapshot.angular_z = pose.velocity_body->angular->z;
      }
    }
    for (auto& adapter : adapters) {
      adapter->publish_odom(snapshot);
    }
    odom_published.fetch_add(1, std::memory_order_relaxed);
  }

  void on_lidar(const Json& payload) {
    {
      std::lock_guard<std::mutex> lock(lidar_mutex);
      const std::uint64_t now = monotonic_now_ns();
      if (now < lidar_next_ns) {
        lidar_dropped.fetch_add(1, std::memory_order_relaxed);
        return;
      }
      const double rate = config.lidar_rate_hz > 0.0 ? config.lidar_rate_hz : 5.0;
      const std::uint64_t period_ns =
          std::max<std::uint64_t>(1, static_cast<std::uint64_t>(1000000000.0 / rate));
      lidar_next_ns = now + period_ns;
    }
    for (auto& adapter : adapters) {
      adapter->publish_lidar_points(payload);
    }
    lidar_published.fetch_add(1, std::memory_order_relaxed);
  }

  void run_watchdog_tick() {
    std::lock_guard<std::mutex> lock(chassis_mutex);
    if (!chassis_moving || !client) {
      return;
    }
    const std::uint64_t now = monotonic_now_ns();
    const std::uint64_t timeout_ns =
        static_cast<std::uint64_t>(chassis_watchdog_ms) * 1000000ULL;
    if (now < chassis_last_cmd_ns || now - chassis_last_cmd_ns < timeout_ns) {
      return;
    }
    try {
      std::shared_ptr<sdk::LeaseGuard> lease = lease_for("chassis");
      client->stream_chassis_velocity(*lease, 0.0, 0.0, chassis_watchdog_ms);
      chassis_moving = false;
      watchdog_stops.fetch_add(1, std::memory_order_relaxed);
    } catch (...) {
      errors.fetch_add(1, std::memory_order_relaxed);
      chassis_last_cmd_ns = now;
    }
  }

  void handle_upstream_action(const std::string& goal_id, const std::string& action_id,
                              const Json& payload) {
    std::lock_guard<std::mutex> lock(action_mutex);
    auto found = actions.find(goal_id);
    if (found == actions.end()) {
      return;
    }
    ActionRecord& record = found->second;
    if (record.terminal || !record.upstream || record.action_id != action_id) {
      return;
    }
    std::string state = "RUNNING";
    double progress = record.progress_pct;
    std::string detail;
    if (payload.is_object()) {
      if (payload.contains("state") && payload.at("state").is_string()) {
        state = payload.at("state").as_string();
      }
      if (payload.contains("progress_pct") && payload.at("progress_pct").is_number()) {
        progress = payload.at("progress_pct").as_double();
      }
      if (payload.contains("detail") && payload.at("detail").is_string()) {
        detail = payload.at("detail").as_string();
      }
    }
    record.progress_pct = progress;
    if (state == "SUCCEEDED" || state == "CANCELED" || state == "FAILED") {
      if (state == "SUCCEEDED") {
        record.progress_pct = 100.0;
      }
      record.status = state;
      record.terminal = true;
      emit_action(make_status(record, state, detail.empty() ? "action completed" : detail));
      emit_action(make_result(record, state, finish_result(record, state)));
      action_terminal.fetch_add(1, std::memory_order_relaxed);
    } else if (state == "RUNNING") {
      const bool transition = record.status != "RUNNING";
      record.status = "RUNNING";
      if (transition) {
        emit_action(make_status(record, "RUNNING", detail));
      }
      emit_action(make_feedback(record, "RUNNING", detail));
    }
  }

  void run_action_tick() {
    std::vector<std::shared_ptr<sdk::Subscription<Json>>> to_close;
    const std::uint64_t now = monotonic_now_ns();
    {
      std::lock_guard<std::mutex> lock(action_mutex);
      std::uint64_t terminal_count = 0;
      for (auto& entry : actions) {
        ActionRecord& record = entry.second;
        if (record.terminal) {
          if (record.upstream_sub) {
            to_close.push_back(record.upstream_sub);
            record.upstream_sub.reset();
          }
          continue;
        }
        if (record.upstream || record.status == "PENDING") {
          continue;
        }
        const std::uint64_t elapsed_ns = now > record.start_ns ? now - record.start_ns : 0;
        const std::uint64_t duration_ns = record.duration_ms * 1000000ULL;
        if (duration_ns == 0 || elapsed_ns >= duration_ns) {
          record.status = "SUCCEEDED";
          record.terminal = true;
          record.progress_pct = 100.0;
          emit_action(make_status(record, "SUCCEEDED", "action completed"));
          emit_action(make_result(record, "SUCCEEDED", finish_result(record, "SUCCEEDED")));
          ++terminal_count;
          if (record.upstream_sub) {
            to_close.push_back(record.upstream_sub);
            record.upstream_sub.reset();
          }
          continue;
        }
        const double pct =
            static_cast<double>(elapsed_ns) / static_cast<double>(duration_ns) * 100.0;
        const double clamped = pct > 99.0 ? 99.0 : (pct < 0.0 ? 0.0 : pct);
        record.progress_pct = clamped;
        if (record.status == "ACCEPTED") {
          record.status = "RUNNING";
          emit_action(make_status(record, "RUNNING", "action executing"));
          emit_action(make_feedback(record, "RUNNING", "action executing"));
          const std::uint64_t interval =
              record.interval_ms == 0 ? 1 : record.interval_ms;
          record.next_feedback_ns = now + interval * 1000000ULL;
        } else if (record.interval_ms == 0 || now >= record.next_feedback_ns) {
          emit_action(make_feedback(record, "RUNNING", "action executing"));
          const std::uint64_t interval =
              record.interval_ms == 0 ? 1 : record.interval_ms;
          record.next_feedback_ns = now + interval * 1000000ULL;
        }
      }
      if (terminal_count > 0) {
        action_terminal.fetch_add(terminal_count, std::memory_order_relaxed);
      }
      if (actions.size() > 256) {
        for (auto it = actions.begin(); it != actions.end() && actions.size() > 128;) {
          if (it->second.terminal) {
            it = actions.erase(it);
          } else {
            ++it;
          }
        }
      }
    }
    for (auto& subscription : to_close) {
      try {
        subscription->close();
      } catch (...) {
      }
    }
  }

  void worker_loop() {
    while (!worker_stop.load()) {
      run_action_tick();
      run_watchdog_tick();
      for (int i = 0; i < 5 && !worker_stop.load(); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }
  }

  Json do_publish_joint_target(const std::string& group, const Json& message) {
    const shidou::v1::JointAngleTarget target =
        codec::parse_joint_target(group, message, codec::Style::Ros2);
    if (!client) {
      throw AdapterError("not_connected", "bridge is not connected to the gateway");
    }
    std::shared_ptr<sdk::LeaseGuard> lease = lease_for(target.planning_group);
    Json response = client->stream_joints(*lease, target, target.planning_group);
    joint_targets_forwarded.fetch_add(1, std::memory_order_relaxed);
    Json out = response.is_object() ? response : Json::object();
    out["lease_id"] = lease->lease_id();
    out["planning_group"] = target.planning_group;
    return out;
  }

  Json do_publish_cartesian_target(const std::string& group, const Json& message) {
    const shidou::v1::CartesianTarget target =
        codec::parse_cartesian_target(group, message, codec::Style::Ros2);
    if (!client) {
      throw AdapterError("not_connected", "bridge is not connected to the gateway");
    }
    std::shared_ptr<sdk::LeaseGuard> lease = lease_for(target.planning_group);
    Json response = client->stream_pose(*lease, target, target.planning_group);
    cartesian_targets_forwarded.fetch_add(1, std::memory_order_relaxed);
    Json out = response.is_object() ? response : Json::object();
    out["lease_id"] = lease->lease_id();
    out["planning_group"] = target.planning_group;
    return out;
  }

  Json do_command_chassis_velocity(const Json& twist, std::uint32_t watchdog_ms) {
    const codec::ChassisCommand command = codec::parse_twist(twist);
    if (!client) {
      throw AdapterError("not_connected", "bridge is not connected to the gateway");
    }
    std::shared_ptr<sdk::LeaseGuard> lease = lease_for("chassis");
    Json response;
    {
      std::lock_guard<std::mutex> lock(chassis_mutex);
      response = client->stream_chassis_velocity(*lease, command.vx, command.wz, watchdog_ms);
      chassis_moving = command.vx != 0.0 || command.wz != 0.0;
      chassis_last_cmd_ns = monotonic_now_ns();
      chassis_watchdog_ms = watchdog_ms;
    }
    chassis_commands_forwarded.fetch_add(1, std::memory_order_relaxed);
    Json out = response.is_object() ? response : Json::object();
    out["forwarded"] = true;
    out["linear_x_mps"] = command.vx;
    out["angular_z_rps"] = command.wz;
    out["hold_ms"] = watchdog_ms;
    out["watchdog_ms"] = watchdog_ms;
    out["deadman_ms"] = watchdog_ms;
    out["lease_id"] = lease->lease_id();
    return out;
  }

  Json do_send_follow_cartesian(const std::string& goal_id, const Json& goal) {
    const shidou::v1::CartesianMoveMultiRequest request =
        codec::parse_follow_goal(goal, codec::Style::Ros2);
    if (!client) {
      throw AdapterError("not_connected", "bridge is not connected to the gateway");
    }
    {
      std::lock_guard<std::mutex> lock(action_mutex);
      auto existing = actions.find(goal_id);
      if (existing != actions.end() && !existing->second.terminal) {
        throw AdapterError("duplicate_goal", "goal '" + goal_id + "' is already active");
      }
      ActionRecord record;
      record.goal_id = goal_id;
      record.planning_group = request.planning_group;
      record.base_frame = request.base_frame;
      record.ee_frame = request.ee_frame;
      record.waypoint_count = request.waypoints.size();
      record.status = "PENDING";
      actions[goal_id] = std::move(record);
    }
    auto clear_pending = [this, &goal_id] {
      std::lock_guard<std::mutex> lock(action_mutex);
      auto found = actions.find(goal_id);
      if (found != actions.end() && found->second.status == "PENDING") {
        actions.erase(found);
      }
    };
    std::shared_ptr<sdk::LeaseGuard> lease;
    std::string lease_id;
    Json response;
    try {
      lease = lease_for(request.planning_group);
      response = client->move_waypoints(*lease, request);
      lease_id = lease->lease_id();
    } catch (...) {
      clear_pending();
      throw;
    }
    std::string action_id;
    bool upstream_requested = false;
    if (response.is_object() && response.contains("action_id") &&
        response.at("action_id").is_string()) {
      action_id = response.at("action_id").as_string();
      upstream_requested = !action_id.empty();
    }
    if (action_id.empty()) {
      action_id = "sim-" + goal_id;
    }
    const std::uint64_t now = monotonic_now_ns();
    {
      std::lock_guard<std::mutex> lock(action_mutex);
      auto found = actions.find(goal_id);
      if (found == actions.end()) {
        found = actions.emplace(goal_id, ActionRecord{}).first;
        found->second.goal_id = goal_id;
        found->second.planning_group = request.planning_group;
        found->second.base_frame = request.base_frame;
        found->second.ee_frame = request.ee_frame;
        found->second.waypoint_count = request.waypoints.size();
      }
      ActionRecord& record = found->second;
      record.action_id = action_id;
      record.status = "PENDING";
      record.progress_pct = 0.0;
      record.start_ns = now;
      record.duration_ms = config.action_sim_duration_ms;
      record.interval_ms = config.action_sim_interval_ms;
      record.next_feedback_ns = now + record.interval_ms * 1000000ULL;
      record.upstream = upstream_requested;
      record.terminal = false;
      const ActionUpdate accepted_update = make_status(record, "ACCEPTED", "goal accepted");
      // Keep the record in PENDING until the accepted status is sent so the
      // worker thread cannot publish progress ahead of it.
      emit_action(accepted_update);
      record.status = "ACCEPTED";
      action_goals.fetch_add(1, std::memory_order_relaxed);
    }
    if (upstream_requested) {
      try {
        auto subscription = client->on_topic(
            "shidou/telemetry/action/" + action_id,
            [this, goal_id, action_id](Json payload) {
              handle_upstream_action(goal_id, action_id, payload);
            });
        bool attached = false;
        {
          std::lock_guard<std::mutex> lock(action_mutex);
          auto found = actions.find(goal_id);
          if (found != actions.end() && !found->second.terminal) {
            found->second.upstream_sub = subscription;
            attached = true;
          }
        }
        if (!attached && subscription) {
          subscription->close();
        }
      } catch (...) {
        std::lock_guard<std::mutex> lock(action_mutex);
        auto found = actions.find(goal_id);
        if (found != actions.end() && !found->second.terminal) {
          found->second.upstream = false;
        }
      }
    }
    Json out = response.is_object() ? response : Json::object();
    out["accepted"] = true;
    out["goal_id"] = goal_id;
    out["action_id"] = action_id;
    out["status"] = "ACCEPTED";
    out["planning_group"] = request.planning_group;
    out["lease_id"] = lease_id;
    return out;
  }

  Json do_cancel_follow_cartesian(const std::string& goal_id) {
    std::string action_id;
    std::string planning_group;
    std::shared_ptr<sdk::Subscription<Json>> upstream_sub;
    {
      std::lock_guard<std::mutex> lock(action_mutex);
      auto found = actions.find(goal_id);
      if (found == actions.end() || found->second.terminal ||
          found->second.status == "PENDING") {
        throw AdapterError("unknown_goal", "goal '" + goal_id + "' is not active");
      }
      ActionRecord& record = found->second;
      action_id = record.action_id;
      planning_group = record.planning_group;
      record.status = "CANCELED";
      record.terminal = true;
      upstream_sub = record.upstream_sub;
      record.upstream_sub.reset();
      emit_action(make_status(record, "CANCELED", "goal canceled by external client"));
      emit_action(make_result(record, "CANCELED", finish_result(record, "CANCELED")));
      action_cancels.fetch_add(1, std::memory_order_relaxed);
      action_terminal.fetch_add(1, std::memory_order_relaxed);
    }
    if (upstream_sub) {
      try {
        upstream_sub->close();
      } catch (...) {
      }
    }
    if (client) {
      Json params = Json::object();
      params["action_id"] = action_id;
      params["goal_id"] = goal_id;
      params["reason"] = "bridge_cancel";
      try {
        (void)client->call_rpc("shidou/rpc/action/cancel", params);
      } catch (...) {
      }
    }
    Json out = Json::object();
    out["goal_id"] = goal_id;
    out["action_id"] = action_id;
    out["planning_group"] = planning_group;
    out["canceled"] = true;
    out["status"] = "CANCELED";
    return out;
  }

  void close_subscription_holder() {
    auto close_sub = [](auto& subscription) {
      if (subscription) {
        try {
          subscription->close();
        } catch (...) {
        }
        subscription.reset();
      }
    };
    close_sub(motion_sub);
    close_sub(state_sub);
    close_sub(pose_sub);
    close_sub(lidar_sub);
    std::vector<std::shared_ptr<sdk::Subscription<Json>>> action_subs;
    {
      std::lock_guard<std::mutex> lock(action_mutex);
      for (auto& entry : actions) {
        if (entry.second.upstream_sub) {
          action_subs.push_back(entry.second.upstream_sub);
          entry.second.upstream_sub.reset();
        }
      }
      actions.clear();
    }
    for (auto& subscription : action_subs) {
      try {
        subscription->close();
      } catch (...) {
      }
    }
  }

  Json do_enable_group(const std::string& raw_group, const std::string& mode) {
    if (!client) {
      throw AdapterError("not_connected", "bridge is not connected to the gateway");
    }
    const std::string group = to_lower_ascii(raw_group);
    const std::string effective_mode = mode.empty() ? config.default_mode : to_upper_ascii(mode);
    const std::string lease_key = is_whole_body_group(group) ? "whole_body" : group;
    if (!is_whole_body_group(group) && !is_known_group(group)) {
      throw AdapterError("unknown_group", "unknown actuator group '" + raw_group + "'");
    }
    std::shared_ptr<sdk::LeaseGuard> lease = lease_for(lease_key, effective_mode);
    Json response = client->enable_motion(*lease, effective_mode);
    services_called.fetch_add(1, std::memory_order_relaxed);
    Json out = response.is_object() ? response : Json::object();
    out["group"] = lease_key;
    out["mode"] = effective_mode;
    out["lease_id"] = lease->lease_id();
    return out;
  }

  Json do_disable_group(const std::string& raw_group, bool immediate) {
    if (!client) {
      throw AdapterError("not_connected", "bridge is not connected to the gateway");
    }
    const std::string group = to_lower_ascii(raw_group);
    if (!is_whole_body_group(group) && !is_known_group(group)) {
      throw AdapterError("unknown_group", "unknown actuator group '" + raw_group + "'");
    }
    Json response = is_whole_body_group(group)
                        ? client->disable_motion()
                        : client->disable_motion_group(group, immediate);
    services_called.fetch_add(1, std::memory_order_relaxed);
    Json out = response.is_object() ? response : Json::object();
    out["group"] = is_whole_body_group(group) ? "whole_body" : group;
    return out;
  }

  Json do_safe_disable_group(const std::string& raw_group, double damping_s, double kd) {
    if (!client) {
      throw AdapterError("not_connected", "bridge is not connected to the gateway");
    }
    const std::string group = to_lower_ascii(raw_group);
    if (!is_known_group(group)) {
      throw AdapterError("unknown_group", "unknown actuator group '" + raw_group + "'");
    }
    bool use_damping = false;
    try {
      const sdk::RobotClient::Capabilities caps = client->get_capabilities();
      const auto info = caps.group(group);
      if (info.has_value() && !info->has_brake) {
        for (const std::string& supported : info->supported_modes) {
          if (to_upper_ascii(supported) == "DAMPING") {
            use_damping = true;
            break;
          }
        }
      }
    } catch (...) {
      use_damping = false;
    }
    if (use_damping) {
      const double clamped_s = std::clamp(std::isfinite(damping_s) ? damping_s : 1.5, 0.1, 5.0);
      const double clamped_kd = std::isfinite(kd) && kd > 0.0 ? kd : 3.0;
      std::shared_ptr<sdk::LeaseGuard> lease = lease_for(group);
      try {
        (void)client->enter_damping(*lease, group, clamped_kd);
      } catch (...) {
      }
      const auto deadline = std::chrono::steady_clock::now() +
                            std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::duration<double>(clamped_s));
      while (!worker_stop.load() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    }
    Json response = client->disable_motion_group(group, false);
    services_called.fetch_add(1, std::memory_order_relaxed);
    Json out = response.is_object() ? response : Json::object();
    out["group"] = group;
    out["used_damping"] = use_damping;
    return out;
  }

  Json do_stop_group(const std::string& raw_group) {
    if (!client) {
      throw AdapterError("not_connected", "bridge is not connected to the gateway");
    }
    const std::string group = to_lower_ascii(raw_group);
    if (!is_whole_body_group(group) && !is_known_group(group)) {
      throw AdapterError("unknown_group", "unknown actuator group '" + raw_group + "'");
    }
    const std::string lease_key = is_whole_body_group(group) ? "whole_body" : group;
    std::shared_ptr<sdk::LeaseGuard> lease = lease_for(lease_key);
    Json response = client->stop_group(*lease, is_whole_body_group(group) ? "" : group);
    services_called.fetch_add(1, std::memory_order_relaxed);
    Json out = response.is_object() ? response : Json::object();
    out["group"] = lease_key;
    out["lease_id"] = lease->lease_id();
    return out;
  }

  Json do_estop(const std::string& reason) {
    if (!client) {
      throw AdapterError("not_connected", "bridge is not connected to the gateway");
    }
    {
      std::lock_guard<std::mutex> lock(trajectory_mutex);
      for (auto& entry : trajectory_cancels) {
        if (entry.second) {
          entry.second->store(true);
        }
      }
    }
    const std::string text = reason.empty() ? "bridge_estop" : reason;
    Json response = client->estop(text);
    services_called.fetch_add(1, std::memory_order_relaxed);
    Json out = response.is_object() ? response : Json::object();
    out["reason"] = text;
    return out;
  }

  Json do_clear_fault(const std::string& raw_group, const std::string& reason) {
    if (!client) {
      throw AdapterError("not_connected", "bridge is not connected to the gateway");
    }
    const std::string group = to_lower_ascii(raw_group);
    if (!is_whole_body_group(group) && !is_known_group(group)) {
      throw AdapterError("unknown_group", "unknown actuator group '" + raw_group + "'");
    }
    const std::string text = reason.empty() ? "bridge_clear_fault" : reason;
    Json response = is_whole_body_group(group) ? client->clear_fault(text)
                                               : client->clear_group_fault(group, text);
    services_called.fetch_add(1, std::memory_order_relaxed);
    Json out = response.is_object() ? response : Json::object();
    out["group"] = is_whole_body_group(group) ? "whole_body" : group;
    out["reason"] = text;
    return out;
  }

  Json do_switch_mode(const std::string& raw_group, const std::string& mode) {
    if (!client) {
      throw AdapterError("not_connected", "bridge is not connected to the gateway");
    }
    const std::string group = to_lower_ascii(raw_group);
    if (!is_known_group(group)) {
      throw AdapterError("unknown_group", "unknown actuator group '" + raw_group + "'");
    }
    const std::string mode_upper = to_upper_ascii(mode);
    if (mode_upper.empty()) {
      throw AdapterError("invalid_payload", "mode must not be empty");
    }
    std::shared_ptr<sdk::LeaseGuard> lease = lease_for(group);
    Json response = client->switch_mode(*lease, group, mode_upper);
    services_called.fetch_add(1, std::memory_order_relaxed);
    Json out = response.is_object() ? response : Json::object();
    out["group"] = group;
    out["mode"] = mode_upper;
    out["lease_id"] = lease->lease_id();
    return out;
  }

  Json do_command_gripper(const GripperGoal& goal) {
    if (!client) {
      throw AdapterError("not_connected", "bridge is not connected to the gateway");
    }
    const std::string side = to_lower_ascii(goal.side.empty() ? "both" : goal.side);
    if (side != "left" && side != "right" && side != "both") {
      throw AdapterError("invalid_payload", "gripper side must be left, right, or both");
    }
    if (!std::isfinite(goal.position) || !std::isfinite(goal.max_effort) ||
        !std::isfinite(goal.max_vel)) {
      throw AdapterError("invalid_payload", "gripper goal values must be finite");
    }
    std::shared_ptr<sdk::LeaseGuard> lease = lease_for("grippers");
    shidou::v1::SetGripperRequest req;
    req.side = side;
    req.position = std::clamp(goal.position, 0.0, 1.0);
    req.max_effort = goal.max_effort > 0.0 ? goal.max_effort : 20.0;
    req.max_vel = goal.max_vel > 0.0 ? goal.max_vel : 1.0;
    Json response = client->set_gripper(*lease, req);
    services_called.fetch_add(1, std::memory_order_relaxed);
    Json out = response.is_object() ? response : Json::object();
    out["side"] = side;
    out["position"] = req.position;
    out["lease_id"] = lease->lease_id();
    return out;
  }

  Json do_command_lift(double height_m, double max_vel_mps) {
    if (!client) {
      throw AdapterError("not_connected", "bridge is not connected to the gateway");
    }
    if (!std::isfinite(height_m) || !std::isfinite(max_vel_mps) || max_vel_mps <= 0.0) {
      throw AdapterError("invalid_payload",
                         "lift height_m must be finite and max_vel_mps must be positive");
    }
    std::shared_ptr<sdk::LeaseGuard> lease = lease_for("lift");
    Json response = client->set_lift(*lease, height_m, max_vel_mps);
    services_called.fetch_add(1, std::memory_order_relaxed);
    Json out = response.is_object() ? response : Json::object();
    out["height_m"] = height_m;
    out["max_vel_mps"] = max_vel_mps;
    out["lease_id"] = lease->lease_id();
    return out;
  }

  std::optional<JointStateSnapshot> get_latest_joint_state() const {
    std::lock_guard<std::mutex> lock(joint_state_mutex);
    return latest_joints;
  }

  std::optional<ModelAssetsSnapshot> get_synced_assets() const {
    std::lock_guard<std::mutex> lock(assets_mutex);
    return assets;
  }

  TrajectoryResult do_execute_joint_trajectory(
      const JointTrajectoryGoal& goal,
      const std::function<bool()>& is_canceled,
      const std::function<void(const TrajectoryFeedback&)>& on_feedback) {
    const std::string group = to_lower_ascii(goal.group);
    if (!is_trajectory_group(group)) {
      return {false, false, -2, "unsupported trajectory group '" + goal.group + "'"};
    }
    if (goal.joint_names.empty()) {
      return {false, false, -2, "trajectory joint_names must not be empty"};
    }
    if (goal.points.empty()) {
      return {false, false, -1, "trajectory points must not be empty"};
    }
    const std::size_t n = goal.joint_names.size();
    double prev_t = -1.0;
    for (std::size_t i = 0; i < goal.points.size(); ++i) {
      const auto& pt = goal.points[i];
      if (pt.positions.size() != n) {
        return {false, false, -2, "trajectory point position length does not match joint_names"};
      }
      if (!pt.velocities.empty() && pt.velocities.size() != n) {
        return {false, false, -2, "trajectory point velocity length does not match joint_names"};
      }
      if (!std::isfinite(pt.time_from_start_s) || pt.time_from_start_s < 0.0 ||
          (i > 0 && pt.time_from_start_s < prev_t)) {
        return {false, false, -1, "trajectory time_from_start_s must be non-negative and non-decreasing"};
      }
      for (double pos : pt.positions) {
        if (!std::isfinite(pos)) {
          return {false, false, -1, "trajectory position contains non-finite value"};
        }
      }
      for (double vel : pt.velocities) {
        if (!std::isfinite(vel)) {
          return {false, false, -1, "trajectory velocity contains non-finite value"};
        }
      }
      prev_t = pt.time_from_start_s;
    }
    if (!client) {
      return {false, false, -1, "bridge is not connected to the gateway"};
    }

    // Install cancellation token and preempt any conflicting active trajectory.
    auto cancel_token = std::make_shared<std::atomic<bool>>(false);
    {
      std::lock_guard<std::mutex> lock(trajectory_mutex);
      auto preempt = [this](const std::string& key) {
        auto it = trajectory_cancels.find(key);
        if (it != trajectory_cancels.end() && it->second) {
          it->second->store(true);
        }
      };
      preempt(group);
      if (group == "dual_arm") {
        preempt("left_arm");
        preempt("right_arm");
      } else if (group == "left_arm" || group == "right_arm") {
        preempt("dual_arm");
      }
      trajectory_cancels[group] = cancel_token;
    }
    struct TokenGuard {
      Impl* impl;
      std::string group;
      std::shared_ptr<std::atomic<bool>> token;
      ~TokenGuard() {
        std::lock_guard<std::mutex> lock(impl->trajectory_mutex);
        auto it = impl->trajectory_cancels.find(group);
        if (it != impl->trajectory_cancels.end() && it->second == token) {
          impl->trajectory_cancels.erase(it);
        }
      }
    } token_guard{this, group, cancel_token};

    std::shared_ptr<sdk::LeaseGuard> lease;
    try {
      lease = lease_for(group);
    } catch (const std::exception& exc) {
      return {false, false, -1, exc.what()};
    }

    // Build timeline; prepend an anchor from current joint telemetry if first
    // point starts in the future.
    std::vector<TrajectoryPoint> timeline;
    timeline.reserve(goal.points.size() + 1);
    const std::optional<JointStateSnapshot> initial_joints = get_latest_joint_state();
    if (goal.points.front().time_from_start_s > 1e-6) {
      TrajectoryPoint start_pt;
      start_pt.time_from_start_s = 0.0;
      start_pt.positions = goal.points.front().positions;
      start_pt.velocities.assign(n, 0.0);
      if (initial_joints.has_value()) {
        std::map<std::string, double> by_name;
        for (std::size_t j = 0; j < initial_joints->names.size() &&
                                j < initial_joints->positions.size();
             ++j) {
          by_name[initial_joints->names[j]] = initial_joints->positions[j];
        }
        for (std::size_t j = 0; j < n; ++j) {
          auto it = by_name.find(goal.joint_names[j]);
          if (it != by_name.end()) {
            start_pt.positions[j] = it->second;
          }
        }
      }
      timeline.push_back(std::move(start_pt));
    }
    for (const auto& pt : goal.points) {
      timeline.push_back(pt);
    }

    const double total_s = timeline.back().time_from_start_s;
    const double rate_hz = config.trajectory_rate_hz > 0.0 ? config.trajectory_rate_hz : 50.0;
    sdk::LoopPacer pacer(rate_hz);
    pacer.init_period();
    const auto started_at = std::chrono::steady_clock::now();
    std::size_t seg_idx = 0;

    auto send_command = [&](const std::vector<double>& pos, const std::vector<double>& vel,
                            bool final_point) {
      if (group == "lift") {
        const double lift_vel =
            (!vel.empty() && std::isfinite(vel[0]) && std::fabs(vel[0]) > 0.02)
                ? std::fabs(vel[0])
                : 0.05;
        client->set_lift(*lease, pos[0], lift_vel);
        services_called.fetch_add(1, std::memory_order_relaxed);
        return;
      }
      shidou::v1::JointAngleTarget target;
      target.planning_group = group;
      target.joint_names = goal.joint_names;
      target.positions = pos;
      target.sequence = trajectory_sequence.fetch_add(1, std::memory_order_relaxed) + 1;
      if (final_point) {
        client->stream_joints(*lease, target, group);
      } else {
        client->stream_joints_nowait(*lease, target, group);
      }
      joint_targets_forwarded.fetch_add(1, std::memory_order_relaxed);
    };

    auto make_feedback = [&](double elapsed_s, const std::vector<double>& desired,
                             bool* matched_any) {
      TrajectoryFeedback fb;
      fb.elapsed_s = std::min(elapsed_s, total_s);
      fb.total_s = total_s;
      fb.joint_names = goal.joint_names;
      fb.desired_positions = desired;
      fb.actual_positions.assign(n, 0.0);
      fb.error_positions.assign(n, 0.0);
      bool matched = false;
      const std::optional<JointStateSnapshot> actual = get_latest_joint_state();
      if (actual.has_value()) {
        std::map<std::string, double> by_name;
        for (std::size_t j = 0; j < actual->names.size() && j < actual->positions.size(); ++j) {
          by_name[actual->names[j]] = actual->positions[j];
        }
        std::size_t match_count = 0;
        for (std::size_t j = 0; j < n; ++j) {
          auto it = by_name.find(goal.joint_names[j]);
          if (it != by_name.end()) {
            fb.actual_positions[j] = it->second;
            fb.error_positions[j] = desired[j] - it->second;
            ++match_count;
          }
        }
        matched = match_count == n;
      }
      if (matched_any != nullptr) {
        *matched_any = matched;
      }
      return fb;
    };

    while (true) {
      if (cancel_token->load() || worker_stop.load() || (is_canceled && is_canceled())) {
        try {
          if (group != "lift") {
            (void)client->stop_group(*lease, group);
          }
        } catch (...) {
        }
        trajectories_canceled.fetch_add(1, std::memory_order_relaxed);
        return {false, true, -100, "trajectory canceled"};
      }
      const double elapsed_s =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - started_at).count();
      const bool done = elapsed_s >= total_s;
      const double sample_t = done ? total_s : elapsed_s;

      while (seg_idx + 1 < timeline.size() && timeline[seg_idx + 1].time_from_start_s < sample_t) {
        ++seg_idx;
      }
      std::vector<double> desired_pos(n, 0.0);
      std::vector<double> desired_vel(n, 0.0);
      if (done || timeline.size() == 1 || seg_idx + 1 >= timeline.size()) {
        desired_pos = timeline.back().positions;
        if (timeline.back().velocities.size() == n) {
          desired_vel = timeline.back().velocities;
        }
      } else {
        const auto& p0 = timeline[seg_idx];
        const auto& p1 = timeline[seg_idx + 1];
        const double dt = p1.time_from_start_s - p0.time_from_start_s;
        const double local_t = sample_t - p0.time_from_start_s;
        const bool cubic = p0.velocities.size() == n && p1.velocities.size() == n;
        for (std::size_t j = 0; j < n; ++j) {
          const double v0 = cubic ? p0.velocities[j] : 0.0;
          const double v1 = cubic ? p1.velocities[j] : 0.0;
          desired_pos[j] =
              interpolate_value(p0.positions[j], p1.positions[j], v0, v1, dt, local_t, cubic);
          desired_vel[j] =
              interpolate_velocity(p0.positions[j], p1.positions[j], v0, v1, dt, local_t, cubic);
        }
      }

      try {
        send_command(desired_pos, desired_vel, done);
      } catch (const std::exception& exc) {
        return {false, false, -1, std::string("failed to stream trajectory frame: ") + exc.what()};
      }

      bool matched_all = false;
      const TrajectoryFeedback fb = make_feedback(elapsed_s, desired_pos, &matched_all);
      if (on_feedback) {
        try {
          on_feedback(fb);
        } catch (...) {
        }
      }

      if (!done && goal.path_tolerance_rad > 0.0 && matched_all) {
        for (std::size_t j = 0; j < n; ++j) {
          if (std::fabs(fb.error_positions[j]) > goal.path_tolerance_rad) {
            try {
              if (group != "lift") {
                (void)client->stop_group(*lease, group);
              }
            } catch (...) {
            }
            return {false, false, -4, "path tolerance violated on joint '" + goal.joint_names[j] + "'"};
          }
        }
      }

      if (done) {
        if (goal.goal_tolerance_rad > 0.0 && matched_all) {
          for (std::size_t j = 0; j < n; ++j) {
            if (std::fabs(fb.error_positions[j]) > goal.goal_tolerance_rad) {
              return {false, false, -5,
                      "goal tolerance violated on joint '" + goal.joint_names[j] + "'"};
            }
          }
        }
        break;
      }
      pacer.wait_period();
    }

    trajectories_executed.fetch_add(1, std::memory_order_relaxed);
    return {true, false, 0, "trajectory succeeded"};
  }

  void sync_model_assets_if_enabled() {
    if (!config.sync_assets && config.urdf_output_path.empty() && config.srdf_output_path.empty()) {
      return;
    }
    if (!client) {
      return;
    }
    sdk::AssetSyncResult synced;
    try {
      synced = client->sync_assets();
    } catch (const std::exception& exc) {
      if (!config.urdf_output_path.empty() || !config.srdf_output_path.empty()) {
        throw BridgeError(std::string("failed to sync model assets: ") + exc.what());
      }
      if (config.verbose) {
        std::cerr << "[shidou_bridge] warning: sync_assets failed: " << exc.what() << std::endl;
      }
      return;
    }
    ModelAssetsSnapshot snapshot;
    snapshot.assets_sha256 = synced.assets_sha256;
    snapshot.model_code = synced.model_code;
    snapshot.variant = synced.variant;
    snapshot.cache_path = synced.cache_path;

    const std::filesystem::path cache_root(synced.cache_path);
    std::string urdf_rel;
    std::string srdf_rel;
    for (const auto& [rel, digest] : synced.manifest.files) {
      (void)digest;
      const std::string lower = to_lower_ascii(rel);
      if (urdf_rel.empty() && lower.size() >= 5 &&
          lower.compare(lower.size() - 5, 5, ".urdf") == 0) {
        urdf_rel = rel;
      }
      if (srdf_rel.empty() && lower.size() >= 5 &&
          lower.compare(lower.size() - 5, 5, ".srdf") == 0) {
        srdf_rel = rel;
      }
    }
    if (!urdf_rel.empty()) {
      const std::filesystem::path urdf_src = cache_root / std::filesystem::path(urdf_rel);
      snapshot.urdf_path = urdf_src.string();
      const std::string raw_urdf = read_text_file(urdf_src);
      if (!raw_urdf.empty()) {
        snapshot.urdf_xml = rewrite_urdf_mesh_uris(raw_urdf, cache_root);
        if (!config.urdf_output_path.empty()) {
          write_text_file(config.urdf_output_path, snapshot.urdf_xml);
          snapshot.urdf_path = config.urdf_output_path;
        }
      }
    }
    if (!srdf_rel.empty()) {
      const std::filesystem::path srdf_src = cache_root / std::filesystem::path(srdf_rel);
      snapshot.srdf_path = srdf_src.string();
      snapshot.srdf_xml = read_text_file(srdf_src);
      if (!config.srdf_output_path.empty() && !snapshot.srdf_xml.empty()) {
        write_text_file(config.srdf_output_path, snapshot.srdf_xml);
        snapshot.srdf_path = config.srdf_output_path;
      }
    }
    std::lock_guard<std::mutex> lock(assets_mutex);
    assets = std::move(snapshot);
  }

  void cleanup_locked() {
    running.store(false);
    {
      std::lock_guard<std::mutex> lock(trajectory_mutex);
      for (auto& entry : trajectory_cancels) {
        if (entry.second) {
          entry.second->store(true);
        }
      }
    }
    for (auto it = adapters.rbegin(); it != adapters.rend(); ++it) {
      try {
        (*it)->stop();
      } catch (...) {
      }
    }
    worker_stop.store(true);
    if (worker.joinable()) {
      try {
        worker.join();
      } catch (...) {
      }
    }
    close_subscription_holder();
    try {
      std::lock_guard<std::mutex> lock(chassis_mutex);
      if (chassis_moving && client) {
        std::shared_ptr<sdk::LeaseGuard> lease = lease_for("chassis");
        client->stream_chassis_velocity(*lease, 0.0, 0.0, chassis_watchdog_ms);
        chassis_moving = false;
      }
    } catch (...) {
    }
    {
      std::lock_guard<std::mutex> lock(lease_mutex);
      for (auto& entry : leases) {
        if (entry.second && !entry.second->is_released()) {
          try {
            entry.second->release();
          } catch (...) {
          }
          leases_released.fetch_add(1, std::memory_order_relaxed);
        }
      }
      leases.clear();
    }
    if (client) {
      try {
        client->close();
      } catch (...) {
      }
      client.reset();
    }
  }

  Json stats_json() const {
    Json stats = Json::object();
    stats["sn"] = sn;
    stats["running"] = running.load();
    stats["shutdown_requested"] = shutdown_requested.load();
    stats["joint_targets_forwarded"] = joint_targets_forwarded.load();
    stats["cartesian_targets_forwarded"] = cartesian_targets_forwarded.load();
    stats["chassis_commands_forwarded"] = chassis_commands_forwarded.load();
    stats["watchdog_stops"] = watchdog_stops.load();
    stats["deadman_stops"] = watchdog_stops.load();
    stats["action_goals"] = action_goals.load();
    stats["action_cancels"] = action_cancels.load();
    stats["action_terminal"] = action_terminal.load();
    stats["trajectories_executed"] = trajectories_executed.load();
    stats["trajectories_canceled"] = trajectories_canceled.load();
    stats["services_called"] = services_called.load();
    stats["joint_states_published"] = joint_states_published.load();
    stats["odom_published"] = odom_published.load();
    stats["lidar_published"] = lidar_published.load();
    stats["lidar_dropped"] = lidar_dropped.load();
    stats["system_states_published"] = system_states_published.load();
    stats["leases_acquired"] = leases_acquired.load();
    stats["leases_released"] = leases_released.load();
    std::uint64_t active_leases = 0;
    {
      std::lock_guard<std::mutex> lock(lease_mutex);
      for (const auto& entry : leases) {
        if (entry.second && !entry.second->is_released()) {
          ++active_leases;
        }
      }
    }
    stats["leases_active"] = active_leases;
    stats["errors"] = errors.load();
    std::uint64_t active_actions = 0;
    {
      std::lock_guard<std::mutex> lock(action_mutex);
      for (const auto& entry : actions) {
        if (!entry.second.terminal) {
          ++active_actions;
        }
      }
    }
    stats["actions_active"] = active_actions;
    Json adapter_stats = Json::object();
    for (const auto& adapter : adapters) {
      adapter_stats[adapter->name()] = adapter->stats();
    }
    stats["adapters"] = std::move(adapter_stats);
    return stats;
  }
};

BridgeRuntime::BridgeRuntime(BridgeConfig config) : impl_(std::make_unique<Impl>(std::move(config))) {
  validate_config(impl_->config);
}

BridgeRuntime::~BridgeRuntime() {
  try {
    stop();
  } catch (...) {
  }
}

void BridgeRuntime::add_adapter(std::unique_ptr<IBridgeAdapter> adapter) {
  if (!adapter) {
    throw BridgeError("adapter must not be null");
  }
  auto& impl = *impl_;
  std::lock_guard<std::mutex> lock(impl.lifecycle_mutex);
  if (impl.start_attempted) {
    throw BridgeError("cannot add an adapter after the bridge runtime started");
  }
  impl.adapters.push_back(std::move(adapter));
}

void BridgeRuntime::start() {
  auto& impl = *impl_;
  std::lock_guard<std::mutex> lock(impl.lifecycle_mutex);
  if (impl.start_attempted) {
    throw BridgeError("bridge runtime can only be started once");
  }
  impl.start_attempted = true;
  if (impl.adapters.empty()) {
    throw BridgeError("no bridge adapters configured");
  }
  impl.needs_cleanup = true;
  impl.shutdown_requested.store(false);
  try {
    sdk::ConnectOptions options;
    options.host = impl.config.host;
    options.port = impl.config.port;
    options.https_port = impl.config.https_port;
    options.timeout_s = impl.config.connect_timeout_s;
    options.client_name = "shidou_bridge";
    if (!impl.config.cert_path.empty()) {
      options.cert_path = impl.config.cert_path;
    }
    options.cert_fingerprint = impl.config.cert_fingerprint;
    if (!impl.config.cache_dir.empty()) {
      options.cache_dir = impl.config.cache_dir;
    } else if (impl.config.sync_assets || !impl.config.urdf_output_path.empty() ||
               !impl.config.srdf_output_path.empty()) {
      options.cache_dir =
          (std::filesystem::temp_directory_path() / "shidou_bridge_assets").string();
    }
    try {
      impl.client = sdk::RobotClient::connect(options);
    } catch (const std::exception& exc) {
      throw BridgeError(std::string("failed to connect to gateway ") + impl.config.host + ":" +
                        std::to_string(impl.config.port) + ": " + exc.what());
    }
    impl.sync_model_assets_if_enabled();
    std::string gateway_sn;
    try {
      gateway_sn = normalize_sn(impl.client->sn());
    } catch (const SnError& exc) {
      throw BridgeError(std::string("gateway serial is not a valid SHIDOU-SN-v2/v1 value: ") +
                        exc.what());
    }
    if (!impl.config.sn.empty()) {
      std::string configured;
      try {
        configured = normalize_sn(impl.config.sn);
      } catch (const SnError& exc) {
        throw BridgeError(std::string("invalid configured sn: ") + exc.what());
      }
      if (configured != gateway_sn) {
        throw BridgeError("configured sn '" + configured + "' does not match gateway serial '" +
                          gateway_sn + "'");
      }
    }
    impl.sn = gateway_sn;
    impl.snake = sn_to_snake(impl.sn);
    impl.ros2_ns = shidou::bridge::ros2_namespace(impl.sn);
    try {
      impl.zenoh_ns = impl.config.zenoh_prefix.empty() ? default_zenoh_prefix(impl.sn)
                                                       : normalize_zenoh_prefix(impl.config.zenoh_prefix);
    } catch (const SnError& exc) {
      throw BridgeError(std::string("invalid zenoh prefix: ") + exc.what());
    }
    BridgeConfig adapter_config = impl.config;
    adapter_config.sn = impl.sn;
    adapter_config.zenoh_prefix = impl.zenoh_ns;
    adapter_config.sim_transport = impl.config.sim_transport;
    for (auto& adapter : impl.adapters) {
      adapter->bind_commands(this);
      adapter->init(adapter_config, *impl.client);
    }
    for (auto& adapter : impl.adapters) {
      adapter->start();
    }
    const std::optional<ModelAssetsSnapshot> synced_assets = impl.get_synced_assets();
    if (synced_assets.has_value()) {
      for (auto& adapter : impl.adapters) {
        try {
          adapter->publish_model_assets(*synced_assets);
        } catch (...) {
        }
      }
    }
    Impl* raw = impl_.get();
    impl.motion_sub = impl.client->on_motion_summary(
        [raw](shidou::v1::MotionSummary summary) { raw->on_motion(summary); });
    impl.state_sub = impl.client->on_global_state(
        [raw](shidou::v1::RobotGlobalState state) { raw->on_state(state); });
    impl.pose_sub = impl.client->on_nav_pose(
        [raw](shidou::v1::NavPoseState pose) { raw->on_pose(pose); });
    impl.lidar_sub = impl.client->on_topic(
        "shidou/sensor/lidar/points",
        [raw](Json payload) { raw->on_lidar(payload); });
    impl.worker_stop.store(false);
    impl.worker = std::thread([raw] { raw->worker_loop(); });
    impl.running.store(true);
  } catch (...) {
    try {
      impl.cleanup_locked();
    } catch (...) {
    }
    impl.needs_cleanup = false;
    throw;
  }
}

void BridgeRuntime::stop() {
  auto& impl = *impl_;
  std::lock_guard<std::mutex> lock(impl.lifecycle_mutex);
  if (!impl.needs_cleanup) {
    return;
  }
  impl.cleanup_locked();
  impl.needs_cleanup = false;
}

bool BridgeRuntime::running() const { return impl_->running.load(); }

bool BridgeRuntime::shutdown_requested() const {
  return impl_->shutdown_requested.load();
}

const std::string& BridgeRuntime::canonical_sn() const { return impl_->sn; }

const std::string& BridgeRuntime::ros2_namespace() const { return impl_->ros2_ns; }

const std::string& BridgeRuntime::zenoh_namespace() const { return impl_->zenoh_ns; }

sdk::Json BridgeRuntime::ready_json() const {
  const auto& impl = *impl_;
  Json ready = Json::object();
  ready["type"] = "ready";
  ready["ready"] = true;
  ready["backend"] = to_lower_ascii(impl.config.backend);
  ready["adapter"] = to_lower_ascii(impl.config.adapter);
  ready["sn"] = impl.sn;
  ready["snake"] = impl.snake;
  ready["namespace"] = impl.ros2_ns;
  ready["ros2_namespace"] = impl.ros2_ns;
  ready["zenoh_namespace"] = impl.zenoh_ns;
  Json gateway = Json::object();
  gateway["host"] = impl.config.host;
  gateway["port"] = impl.config.port;
  gateway["https_port"] = impl.config.https_port;
  ready["gateway"] = std::move(gateway);
  Json adapters = Json::object();
  for (const auto& adapter : impl.adapters) {
    Json entry = Json::object();
    entry["name"] = adapter->name();
    entry["transport"] = adapter->transport_kind();
    entry["host"] = impl.config.sim_host;
    entry["port"] = adapter->sim_port();
    entry["namespace"] = adapter->namespace_prefix();
    if (adapter->name() == "zenoh_ext") {
      entry["prefix"] = adapter->namespace_prefix();
    }
    entry["stats"] = adapter->stats();
    adapters[adapter->name()] = std::move(entry);
  }
  ready["adapters"] = std::move(adapters);
  const std::optional<ModelAssetsSnapshot> synced = impl.get_synced_assets();
  if (synced.has_value()) {
    Json assets_json = Json::object();
    assets_json["assets_sha256"] = synced->assets_sha256;
    assets_json["model_code"] = synced->model_code;
    assets_json["variant"] = synced->variant;
    assets_json["cache_path"] = synced->cache_path;
    assets_json["urdf_path"] = synced->urdf_path;
    assets_json["srdf_path"] = synced->srdf_path;
    ready["assets"] = std::move(assets_json);
  }
  return ready;
}

sdk::Json BridgeRuntime::stats_json() const { return impl_->stats_json(); }

sdk::Json BridgeRuntime::publish_joint_target(const std::string& group,
                                              const sdk::Json& message) {
  try {
    return impl_->do_publish_joint_target(group, message);
  } catch (const AdapterError&) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw;
  } catch (const std::exception& exc) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw AdapterError("forward_failed", exc.what());
  }
}

sdk::Json BridgeRuntime::publish_cartesian_target(const std::string& group,
                                                  const sdk::Json& message) {
  try {
    return impl_->do_publish_cartesian_target(group, message);
  } catch (const AdapterError&) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw;
  } catch (const std::exception& exc) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw AdapterError("forward_failed", exc.what());
  }
}

sdk::Json BridgeRuntime::command_chassis_velocity(const sdk::Json& twist,
                                                  std::uint32_t watchdog_ms) {
  try {
    return impl_->do_command_chassis_velocity(twist, watchdog_ms);
  } catch (const AdapterError&) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw;
  } catch (const std::exception& exc) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw AdapterError("forward_failed", exc.what());
  }
}

sdk::Json BridgeRuntime::send_follow_cartesian(const std::string& goal_id,
                                               const sdk::Json& goal) {
  try {
    return impl_->do_send_follow_cartesian(goal_id, goal);
  } catch (const AdapterError&) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw;
  } catch (const std::exception& exc) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw AdapterError("forward_failed", exc.what());
  }
}

sdk::Json BridgeRuntime::cancel_follow_cartesian(const std::string& goal_id) {
  try {
    return impl_->do_cancel_follow_cartesian(goal_id);
  } catch (const AdapterError&) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw;
  } catch (const std::exception& exc) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw AdapterError("forward_failed", exc.what());
  }
}

sdk::Json BridgeRuntime::enable_group(const std::string& group, const std::string& mode) {
  try {
    return impl_->do_enable_group(group, mode);
  } catch (const AdapterError&) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw;
  } catch (const std::exception& exc) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw AdapterError("forward_failed", exc.what());
  }
}

sdk::Json BridgeRuntime::disable_group(const std::string& group, bool immediate) {
  try {
    return impl_->do_disable_group(group, immediate);
  } catch (const AdapterError&) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw;
  } catch (const std::exception& exc) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw AdapterError("forward_failed", exc.what());
  }
}

sdk::Json BridgeRuntime::safe_disable_group(const std::string& group, double damping_s,
                                            double kd) {
  try {
    return impl_->do_safe_disable_group(group, damping_s, kd);
  } catch (const AdapterError&) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw;
  } catch (const std::exception& exc) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw AdapterError("forward_failed", exc.what());
  }
}

sdk::Json BridgeRuntime::stop_group(const std::string& group) {
  try {
    return impl_->do_stop_group(group);
  } catch (const AdapterError&) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw;
  } catch (const std::exception& exc) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw AdapterError("forward_failed", exc.what());
  }
}

sdk::Json BridgeRuntime::estop(const std::string& reason) {
  try {
    return impl_->do_estop(reason);
  } catch (const AdapterError&) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw;
  } catch (const std::exception& exc) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw AdapterError("forward_failed", exc.what());
  }
}

sdk::Json BridgeRuntime::clear_fault(const std::string& group, const std::string& reason) {
  try {
    return impl_->do_clear_fault(group, reason);
  } catch (const AdapterError&) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw;
  } catch (const std::exception& exc) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw AdapterError("forward_failed", exc.what());
  }
}

sdk::Json BridgeRuntime::switch_mode(const std::string& group, const std::string& mode) {
  try {
    return impl_->do_switch_mode(group, mode);
  } catch (const AdapterError&) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw;
  } catch (const std::exception& exc) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw AdapterError("forward_failed", exc.what());
  }
}

sdk::Json BridgeRuntime::command_gripper(const GripperGoal& goal) {
  try {
    return impl_->do_command_gripper(goal);
  } catch (const AdapterError&) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw;
  } catch (const std::exception& exc) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw AdapterError("forward_failed", exc.what());
  }
}

sdk::Json BridgeRuntime::command_lift(double height_m, double max_vel_mps) {
  try {
    return impl_->do_command_lift(height_m, max_vel_mps);
  } catch (const AdapterError&) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw;
  } catch (const std::exception& exc) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
    throw AdapterError("forward_failed", exc.what());
  }
}

TrajectoryResult BridgeRuntime::execute_joint_trajectory(
    const JointTrajectoryGoal& goal,
    const std::function<bool()>& is_canceled,
    const std::function<void(const TrajectoryFeedback&)>& on_feedback) {
  TrajectoryResult result =
      impl_->do_execute_joint_trajectory(goal, is_canceled, on_feedback);
  if (!result.succeeded && !result.canceled) {
    impl_->errors.fetch_add(1, std::memory_order_relaxed);
  }
  return result;
}

std::optional<JointStateSnapshot> BridgeRuntime::latest_joint_state() const {
  return impl_->get_latest_joint_state();
}

std::optional<ModelAssetsSnapshot> BridgeRuntime::synced_assets() const {
  return impl_->get_synced_assets();
}

sdk::Json BridgeRuntime::bridge_stats() const { return stats_json(); }

void BridgeRuntime::request_shutdown() { impl_->shutdown_requested.store(true); }

}  // namespace shidou::bridge
