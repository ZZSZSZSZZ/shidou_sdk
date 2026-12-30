#include "adapter_internal.hpp"

#if defined(SHIDOU_BRIDGE_WITH_ROS2) && SHIDOU_BRIDGE_WITH_ROS2

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#if defined(__has_include)
#if !__has_include(<rclcpp/rclcpp.hpp>) || !__has_include(<rclcpp_action/rclcpp_action.hpp>) || \
    !__has_include(<sensor_msgs/msg/joint_state.hpp>) ||                                        \
    !__has_include(<sensor_msgs/msg/point_cloud2.hpp>) ||                                       \
    !__has_include(<nav_msgs/msg/odometry.hpp>) ||                                              \
    !__has_include(<geometry_msgs/msg/twist.hpp>) ||                                            \
    !__has_include(<geometry_msgs/msg/pose_stamped.hpp>) ||                                     \
    !__has_include(<tf2_msgs/msg/tf_message.hpp>) ||                                            \
    !__has_include(<std_msgs/msg/string.hpp>) ||                                                \
    !__has_include(<std_srvs/srv/trigger.hpp>) ||                                               \
    !__has_include(<std_srvs/srv/set_bool.hpp>) ||                                              \
    !__has_include(<control_msgs/action/follow_joint_trajectory.hpp>) ||                        \
    !__has_include(<control_msgs/action/gripper_command.hpp>) ||                                \
    !__has_include(<trajectory_msgs/msg/joint_trajectory.hpp>)
#error "SHIDOU_BRIDGE_WITH_ROS2=ON requires rclcpp, rclcpp_action, sensor_msgs, nav_msgs, geometry_msgs, tf2_msgs, std_msgs, std_srvs, control_msgs, and trajectory_msgs headers"
#endif
#endif

#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <control_msgs/action/gripper_command.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "shidou_bridge/bridge.hpp"
#include "shidou_bridge/codec.hpp"
#include "shidou_bridge/sn.hpp"
#include "shidou_sdk/client.hpp"
#include "shidou_sdk/json.hpp"

namespace shidou::bridge {
namespace {

using sdk::Json;
using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
using GripperCommand = control_msgs::action::GripperCommand;
using GoalHandleFjt = rclcpp_action::ServerGoalHandle<FollowJointTrajectory>;
using GoalHandleGripper = rclcpp_action::ServerGoalHandle<GripperCommand>;
using TriggerSrv = std_srvs::srv::Trigger;
using SetBoolSrv = std_srvs::srv::SetBool;

const char* const kActuatorGroups[] = {
    "left_arm", "right_arm", "dual_arm", "grippers", "lift", "chassis",
};

const char* const kTrajectoryControllers[][2] = {
    {"left_arm_controller/follow_joint_trajectory", "left_arm"},
    {"right_arm_controller/follow_joint_trajectory", "right_arm"},
    {"dual_arm_controller/follow_joint_trajectory", "dual_arm"},
    {"lift_controller/follow_joint_trajectory", "lift"},
};

const char* const kGripperControllers[][2] = {
    {"left_gripper_controller/gripper_cmd", "left"},
    {"right_gripper_controller/gripper_cmd", "right"},
};

template <typename HeaderT>
void set_stamp(HeaderT& header, std::uint64_t stamp_ns) {
  header.stamp.sec = static_cast<std::int32_t>(stamp_ns / 1000000000ULL);
  header.stamp.nanosec = static_cast<std::uint32_t>(stamp_ns % 1000000000ULL);
}

double duration_to_seconds(const builtin_interfaces::msg::Duration& duration) {
  return static_cast<double>(duration.sec) + static_cast<double>(duration.nanosec) * 1e-9;
}

double extract_min_positive_tolerance(const std::vector<control_msgs::msg::JointTolerance>& items) {
  double best = std::numeric_limits<double>::infinity();
  for (const auto& item : items) {
    if (std::isfinite(item.position) && item.position > 0.0 && item.position < best) {
      best = item.position;
    }
  }
  return std::isfinite(best) ? best : 0.0;
}

Json string_array_json(const std::vector<std::string>& values) {
  Json array = Json::array();
  for (const std::string& value : values) {
    array.push_back(Json(value));
  }
  return array;
}

Json double_array_json(const std::vector<double>& values) {
  Json array = Json::array();
  for (double value : values) {
    array.push_back(Json(value));
  }
  return array;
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

std::uint64_t json_uint64(const Json& value, std::uint64_t fallback) {
  if (!value.is_number()) {
    return fallback;
  }
  try {
    const std::int64_t parsed = value.as_int64();
    if (parsed >= 0) {
      return static_cast<std::uint64_t>(parsed);
    }
  } catch (const std::exception&) {
  }
  try {
    return value.as_uint64();
  } catch (const std::exception&) {
    return fallback;
  }
}

void encode_float_le(std::uint8_t* destination, float value) {
  static_assert(sizeof(float) == sizeof(std::uint32_t),
                "IEEE-754 single precision is required for PointCloud2");
  std::uint32_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  destination[0] = static_cast<std::uint8_t>(bits & 0xFFU);
  destination[1] = static_cast<std::uint8_t>((bits >> 8U) & 0xFFU);
  destination[2] = static_cast<std::uint8_t>((bits >> 16U) & 0xFFU);
  destination[3] = static_cast<std::uint8_t>((bits >> 24U) & 0xFFU);
}

bool finite_number(const Json& value) {
  return value.is_number() && std::isfinite(value.as_double());
}

std::vector<std::array<float, 3>> extract_points(const Json& raw) {
  std::vector<std::array<float, 3>> points;
  if (!raw.is_object() || !raw.contains("points") || !raw.at("points").is_array()) {
    return points;
  }
  for (const Json& item : raw.at("points").as_array()) {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    if (item.is_array() && item.size() >= 3 && finite_number(item.at(0)) &&
        finite_number(item.at(1)) && finite_number(item.at(2))) {
      x = item.at(0).as_double();
      y = item.at(1).as_double();
      z = item.at(2).as_double();
    } else if (item.is_object() && item.contains("x") && item.contains("y") &&
               item.contains("z") && finite_number(item.at("x")) &&
               finite_number(item.at("y")) && finite_number(item.at("z"))) {
      x = item.at("x").as_double();
      y = item.at("y").as_double();
      z = item.at("z").as_double();
    } else {
      continue;
    }
    points.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)});
  }
  return points;
}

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
    throw BridgeError(std::string("invalid serial for adapter 'ros2': ") + exc.what());
  }
}

class Ros2RealAdapter : public IBridgeAdapter {
 public:
  ~Ros2RealAdapter() override { stop(); }

  std::string name() const override { return "ros2"; }
  std::string namespace_prefix() const override { return namespace_; }
  std::string transport_kind() const override { return "ros2"; }

  void init(const BridgeConfig& config, sdk::RobotClient& client) override {
    if (initialized_.load()) {
      throw BridgeError("adapter 'ros2' is already initialized");
    }
    if (commands_ == nullptr) {
      throw BridgeError("adapter 'ros2' requires a bound command sink");
    }
    const std::string sn = resolve_sn(config, client);
    std::string ns;
    try {
      ns = ros2_namespace(sn);
    } catch (const SnError& exc) {
      throw BridgeError(std::string("invalid namespace for adapter 'ros2': ") + exc.what());
    }

    try {
      if (!rclcpp::ok()) {
        if (!config.ros_args.empty()) {
          std::vector<std::string> argv_storage;
          argv_storage.reserve(config.ros_args.size() + 1);
          argv_storage.emplace_back("shidou_bridge");
          for (const auto& arg : config.ros_args) {
            argv_storage.push_back(arg);
          }
          std::vector<const char*> argv;
          argv.reserve(argv_storage.size());
          for (const auto& s : argv_storage) {
            argv.push_back(s.c_str());
          }
          rclcpp::init(static_cast<int>(argv.size()), argv.data());
        } else {
          rclcpp::init(0, nullptr);
        }
      }
      const std::string suffix = ns.size() > 1 ? ns.substr(1) : "robot";
      const std::string node_name = "shidou_bridge_ros2_" + suffix;
      node_ = std::make_shared<rclcpp::Node>(node_name, ns);

      default_mode_ = config.default_mode.empty() ? "CSP" : config.default_mode;
      watchdog_ms_ = config.cmd_vel_deadman_ms;

      joint_state_pub_ =
          node_->create_publisher<sensor_msgs::msg::JointState>("joint_states", rclcpp::QoS(10));
      odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("odom", rclcpp::QoS(10));
      tf_pub_ = node_->create_publisher<tf2_msgs::msg::TFMessage>("tf", rclcpp::QoS(10));
      lidar_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
          "lidar/points", rclcpp::SensorDataQoS());
      system_state_pub_ =
          node_->create_publisher<std_msgs::msg::String>("system_state", rclcpp::QoS(10));
      action_status_pub_ = node_->create_publisher<std_msgs::msg::String>(
          "follow_cartesian/_action/status", rclcpp::QoS(10));
      action_feedback_pub_ = node_->create_publisher<std_msgs::msg::String>(
          "follow_cartesian/_action/feedback", rclcpp::QoS(10));
      action_result_pub_ = node_->create_publisher<std_msgs::msg::String>(
          "follow_cartesian/_action/result", rclcpp::QoS(10));

      const rclcpp::QoS latched_qos = rclcpp::QoS(1).transient_local().reliable();
      urdf_description_pub_ =
          node_->create_publisher<std_msgs::msg::String>("robot_description", latched_qos);
      srdf_description_pub_ = node_->create_publisher<std_msgs::msg::String>(
          "robot_description_semantic", latched_qos);

      for (const char* group : kActuatorGroups) {
        const std::string group_name = group;
        subscriptions_.push_back(node_->create_subscription<sensor_msgs::msg::JointState>(
            "cmd/joint_target/" + group_name, rclcpp::QoS(10),
            [this, group_name](const sensor_msgs::msg::JointState& msg) {
              handle_joint_target(group_name, msg);
            }));
        subscriptions_.push_back(node_->create_subscription<geometry_msgs::msg::PoseStamped>(
            "cmd/cartesian_target/" + group_name, rclcpp::QoS(10),
            [this, group_name](const geometry_msgs::msg::PoseStamped& msg) {
              handle_cartesian_target(group_name, msg);
            }));
      }
      subscriptions_.push_back(node_->create_subscription<geometry_msgs::msg::Twist>(
          "cmd_vel", rclcpp::QoS(10),
          [this](const geometry_msgs::msg::Twist& msg) { handle_twist(msg); }));
      subscriptions_.push_back(node_->create_subscription<std_msgs::msg::String>(
          "follow_cartesian/_action/send_goal", rclcpp::QoS(10),
          [this](const std_msgs::msg::String& msg) { handle_send_goal(msg); }));
      subscriptions_.push_back(node_->create_subscription<std_msgs::msg::String>(
          "follow_cartesian/_action/cancel", rclcpp::QoS(10),
          [this](const std_msgs::msg::String& msg) { handle_cancel(msg); }));

      register_lifecycle_services();
      register_moveit_action_servers();

      sn_ = sn;
      namespace_ = ns;
      subscriptions_total_.store(subscriptions_.size(), std::memory_order_relaxed);
      initialized_.store(true);
    } catch (const std::exception& exc) {
      reset_handles();
      throw BridgeError(std::string("failed to initialize ROS 2 adapter: ") + exc.what());
    }
  }

  void start() override {
    if (!initialized_.load() || !node_) {
      throw BridgeError("adapter 'ros2' must be initialized before start");
    }
    if (started_.load()) {
      return;
    }
    stop_requested_.store(false);
    executor_ =
        std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 4);
    executor_->add_node(node_);
    started_.store(true);
    spin_thread_ = std::thread([this]() {
      try {
        executor_->spin();
      } catch (const std::exception&) {
      }
    });
  }

  void stop() override {
    stop_requested_.store(true);
    join_action_threads();
    if (executor_) {
      try {
        executor_->cancel();
      } catch (const std::exception&) {
      }
    }
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
    started_.store(false);
    initialized_.store(false);
    {
      std::lock_guard<std::mutex> lock(publish_mutex_);
      reset_handles();
    }
  }

  void publish_joint_states(const JointStateSnapshot& state) override {
    std::lock_guard<std::mutex> lock(publish_mutex_);
    if (!started_.load() || !joint_state_pub_) {
      return;
    }
    sensor_msgs::msg::JointState msg;
    set_stamp(msg.header, state.stamp_ns);
    msg.name = state.names;
    msg.position = state.positions;
    msg.velocity = state.velocities;
    msg.effort = state.efforts;
    joint_state_pub_->publish(msg);
    published_joint_states_.fetch_add(1, std::memory_order_relaxed);
  }

  void publish_odom(const OdomSnapshot& odom) override {
    std::lock_guard<std::mutex> lock(publish_mutex_);
    if (!started_.load()) {
      return;
    }
    if (odom_pub_) {
      nav_msgs::msg::Odometry msg;
      set_stamp(msg.header, odom.stamp_ns);
      msg.header.frame_id = odom.frame_id;
      msg.child_frame_id = odom.child_frame_id;
      msg.pose.pose.position.x = odom.px;
      msg.pose.pose.position.y = odom.py;
      msg.pose.pose.position.z = odom.pz;
      msg.pose.pose.orientation.x = odom.qx;
      msg.pose.pose.orientation.y = odom.qy;
      msg.pose.pose.orientation.z = odom.qz;
      msg.pose.pose.orientation.w = odom.qw;
      msg.pose.covariance.fill(0.0);
      msg.twist.twist.linear.x = odom.linear_x;
      msg.twist.twist.linear.y = odom.linear_y;
      msg.twist.twist.linear.z = odom.linear_z;
      msg.twist.twist.angular.x = odom.angular_x;
      msg.twist.twist.angular.y = odom.angular_y;
      msg.twist.twist.angular.z = odom.angular_z;
      msg.twist.covariance.fill(0.0);
      odom_pub_->publish(msg);
      published_odom_.fetch_add(1, std::memory_order_relaxed);
    }
    if (tf_pub_) {
      tf2_msgs::msg::TFMessage msg;
      geometry_msgs::msg::TransformStamped transform;
      set_stamp(transform.header, odom.stamp_ns);
      transform.header.frame_id = odom.frame_id;
      transform.child_frame_id = odom.child_frame_id;
      transform.transform.translation.x = odom.px;
      transform.transform.translation.y = odom.py;
      transform.transform.translation.z = odom.pz;
      transform.transform.rotation.x = odom.qx;
      transform.transform.rotation.y = odom.qy;
      transform.transform.rotation.z = odom.qz;
      transform.transform.rotation.w = odom.qw;
      msg.transforms.push_back(transform);
      tf_pub_->publish(msg);
      published_tf_.fetch_add(1, std::memory_order_relaxed);
    }
  }

  void publish_lidar_points(const sdk::Json& payload) override {
    std::lock_guard<std::mutex> lock(publish_mutex_);
    if (!started_.load() || !lidar_pub_) {
      return;
    }
    std::string frame_id = "lidar_link";
    std::uint64_t stamp_ns = 0;
    if (payload.is_object()) {
      if (payload.contains("frame_id") && payload.at("frame_id").is_string() &&
          !payload.at("frame_id").as_string().empty()) {
        frame_id = payload.at("frame_id").as_string();
      }
      if (payload.contains("stamp_mono_ns")) {
        stamp_ns = json_uint64(payload.at("stamp_mono_ns"), 0);
      } else if (payload.contains("ts_mono_ns")) {
        stamp_ns = json_uint64(payload.at("ts_mono_ns"), 0);
      }
    }
    const std::vector<std::array<float, 3>> points = extract_points(payload);
    sensor_msgs::msg::PointCloud2 msg;
    set_stamp(msg.header, stamp_ns);
    msg.header.frame_id = frame_id;
    msg.height = 1;
    msg.width = static_cast<std::uint32_t>(points.size());
    msg.is_bigendian = false;
    msg.point_step = 12;
    msg.row_step = msg.point_step * msg.width;
    msg.is_dense = true;
    const char* axes[3] = {"x", "y", "z"};
    for (int index = 0; index < 3; ++index) {
      sensor_msgs::msg::PointField field;
      field.name = axes[index];
      field.offset = static_cast<std::uint32_t>(index * 4);
      field.datatype = sensor_msgs::msg::PointField::FLOAT32;
      field.count = 1;
      msg.fields.push_back(field);
    }
    msg.data.resize(static_cast<std::size_t>(msg.row_step));
    for (std::size_t index = 0; index < points.size(); ++index) {
      std::uint8_t* destination = msg.data.data() + index * msg.point_step;
      encode_float_le(destination, points[index][0]);
      encode_float_le(destination + 4, points[index][1]);
      encode_float_le(destination + 8, points[index][2]);
    }
    lidar_pub_->publish(msg);
    published_lidar_.fetch_add(1, std::memory_order_relaxed);
  }

  void publish_system_state(const SystemStateSnapshot& state) override {
    std::lock_guard<std::mutex> lock(publish_mutex_);
    if (!started_.load() || !system_state_pub_) {
      return;
    }
    std_msgs::msg::String msg;
    msg.data = codec::system_state_payload(codec::Style::Ros2, state).dump();
    system_state_pub_->publish(msg);
    published_system_state_.fetch_add(1, std::memory_order_relaxed);
  }

  void publish_action_update(const ActionUpdate& update) override {
    std::lock_guard<std::mutex> lock(publish_mutex_);
    if (!started_.load()) {
      return;
    }
    const std::string payload = codec::action_payload(codec::Style::Ros2, update, sn_).dump();
    const rclcpp::Publisher<std_msgs::msg::String>::SharedPtr* publisher = nullptr;
    if (update.kind == ActionEventKind::Feedback) {
      publisher = &action_feedback_pub_;
    } else if (update.kind == ActionEventKind::Result) {
      publisher = &action_result_pub_;
    } else {
      publisher = &action_status_pub_;
    }
    if (publisher == nullptr || !*publisher) {
      return;
    }
    std_msgs::msg::String msg;
    msg.data = payload;
    (*publisher)->publish(msg);
    published_action_events_.fetch_add(1, std::memory_order_relaxed);
  }

  void publish_model_assets(const ModelAssetsSnapshot& assets) override {
    std::lock_guard<std::mutex> lock(publish_mutex_);
    if (!started_.load()) {
      return;
    }
    if (!assets.urdf_xml.empty() && urdf_description_pub_) {
      std_msgs::msg::String msg;
      msg.data = assets.urdf_xml;
      urdf_description_pub_->publish(msg);
    }
    if (!assets.srdf_xml.empty() && srdf_description_pub_) {
      std_msgs::msg::String msg;
      msg.data = assets.srdf_xml;
      srdf_description_pub_->publish(msg);
    }
  }

  sdk::Json stats() const override {
    Json result = Json::object();
    result["adapter"] = name();
    result["style"] = "ros2";
    result["transport"] = transport_kind();
    result["sn"] = sn_;
    result["namespace"] = namespace_;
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
  struct TrackedThread {
    std::atomic<bool> done{false};
    std::thread thread;
  };

  void spawn_action_thread(std::function<void()> task) {
    auto entry = std::make_shared<TrackedThread>();
    std::lock_guard<std::mutex> lock(action_threads_mutex_);
    // Reap completed action worker threads before appending the new one.
    auto it = action_threads_.begin();
    while (it != action_threads_.end()) {
      if ((*it)->done.load()) {
        if ((*it)->thread.joinable()) {
          (*it)->thread.join();
        }
        it = action_threads_.erase(it);
      } else {
        ++it;
      }
    }
    entry->thread = std::thread([entry, fn = std::move(task)]() {
      try {
        fn();
      } catch (...) {
      }
      entry->done.store(true);
    });
    action_threads_.push_back(std::move(entry));
  }

  void join_action_threads() {
    std::vector<std::shared_ptr<TrackedThread>> threads;
    {
      std::lock_guard<std::mutex> lock(action_threads_mutex_);
      threads.swap(action_threads_);
    }
    for (auto& entry : threads) {
      if (entry && entry->thread.joinable()) {
        entry->thread.join();
      }
    }
  }

  void register_trigger_service(const std::string& service_name,
                                std::function<Json()> action) {
    services_.push_back(node_->create_service<TriggerSrv>(
        service_name,
        [this, service_name, fn = std::move(action)](
            const std::shared_ptr<TriggerSrv::Request> /*request*/,
            std::shared_ptr<TriggerSrv::Response> response) {
          try {
            if (commands_ == nullptr) {
              throw AdapterError("internal_error", "command sink is not bound");
            }
            const Json out = fn();
            commands_received_.fetch_add(1, std::memory_order_relaxed);
            response->success = true;
            response->message = out.dump();
          } catch (const std::exception& exc) {
            commands_rejected_.fetch_add(1, std::memory_order_relaxed);
            response->success = false;
            response->message = exc.what();
            RCLCPP_ERROR(node_->get_logger(), "shidou_bridge service '%s' failed: %s",
                         service_name.c_str(), exc.what());
          }
        }));
  }

  void register_lifecycle_services() {
    register_trigger_service("enable", [this]() {
      return commands_->enable_group("whole_body", default_mode_);
    });
    register_trigger_service("disable", [this]() {
      return commands_->disable_group("whole_body", false);
    });
    register_trigger_service("stop", [this]() {
      return commands_->stop_group("");
    });
    register_trigger_service("estop", [this]() {
      return commands_->estop("ros2_service_estop");
    });
    register_trigger_service("clear_fault", [this]() {
      return commands_->clear_fault("", "ros2_service_clear_fault");
    });

    for (const char* group_c : kActuatorGroups) {
      const std::string group = group_c;
      services_.push_back(node_->create_service<SetBoolSrv>(
          group + "/set_enabled",
          [this, group](const std::shared_ptr<SetBoolSrv::Request> request,
                        std::shared_ptr<SetBoolSrv::Response> response) {
            try {
              if (commands_ == nullptr) {
                throw AdapterError("internal_error", "command sink is not bound");
              }
              const Json out = request->data ? commands_->enable_group(group, default_mode_)
                                             : commands_->disable_group(group, false);
              commands_received_.fetch_add(1, std::memory_order_relaxed);
              response->success = true;
              response->message = out.dump();
            } catch (const std::exception& exc) {
              commands_rejected_.fetch_add(1, std::memory_order_relaxed);
              response->success = false;
              response->message = exc.what();
              RCLCPP_ERROR(node_->get_logger(),
                           "shidou_bridge service '%s/set_enabled' failed: %s",
                           group.c_str(), exc.what());
            }
          }));
      register_trigger_service(group + "/safe_disable", [this, group]() {
        return commands_->safe_disable_group(group, 1.5, 3.0);
      });
      register_trigger_service(group + "/stop", [this, group]() {
        return commands_->stop_group(group);
      });
      register_trigger_service(group + "/clear_fault", [this, group]() {
        return commands_->clear_fault(group, "ros2_service_clear_fault");
      });
    }
  }

  void register_moveit_action_servers() {
    for (const auto& entry : kTrajectoryControllers) {
      const std::string action_name = entry[0];
      const std::string group = entry[1];
      auto server = rclcpp_action::create_server<FollowJointTrajectory>(
          node_, action_name,
          [this, group](const rclcpp_action::GoalUUID& /*uuid*/,
                        std::shared_ptr<const FollowJointTrajectory::Goal> goal) {
            if (stop_requested_.load() || !goal || goal->trajectory.joint_names.empty() ||
                goal->trajectory.points.empty()) {
              return rclcpp_action::GoalResponse::REJECT;
            }
            const std::size_t n = goal->trajectory.joint_names.size();
            for (const auto& pt : goal->trajectory.points) {
              if (pt.positions.size() != n) {
                return rclcpp_action::GoalResponse::REJECT;
              }
            }
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
          },
          [](const std::shared_ptr<GoalHandleFjt> /*handle*/) {
            return rclcpp_action::CancelResponse::ACCEPT;
          },
          [this, group](const std::shared_ptr<GoalHandleFjt> handle) {
            spawn_action_thread([this, group, handle]() {
              execute_follow_joint_trajectory(group, handle);
            });
          });
      fjt_servers_.push_back(std::move(server));
    }

    for (const auto& entry : kGripperControllers) {
      const std::string action_name = entry[0];
      const std::string side = entry[1];
      auto server = rclcpp_action::create_server<GripperCommand>(
          node_, action_name,
          [this](const rclcpp_action::GoalUUID& /*uuid*/,
                 std::shared_ptr<const GripperCommand::Goal> goal) {
            if (stop_requested_.load() || !goal || !std::isfinite(goal->command.position)) {
              return rclcpp_action::GoalResponse::REJECT;
            }
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
          },
          [](const std::shared_ptr<GoalHandleGripper> /*handle*/) {
            return rclcpp_action::CancelResponse::ACCEPT;
          },
          [this, side](const std::shared_ptr<GoalHandleGripper> handle) {
            spawn_action_thread([this, side, handle]() {
              execute_gripper_command(side, handle);
            });
          });
      gripper_servers_.push_back(std::move(server));
    }
  }

  void execute_follow_joint_trajectory(const std::string& group,
                                       const std::shared_ptr<GoalHandleFjt>& handle) {
    auto result = std::make_shared<FollowJointTrajectory::Result>();
    if (commands_ == nullptr || !handle) {
      result->error_code = FollowJointTrajectory::Result::INVALID_GOAL;
      result->error_string = "command sink is not bound";
      if (handle) {
        handle->abort(result);
      }
      return;
    }

    const auto ros_goal = handle->get_goal();
    JointTrajectoryGoal goal;
    goal.group = group;
    goal.joint_names = ros_goal->trajectory.joint_names;
    goal.goal_tolerance_rad = extract_min_positive_tolerance(ros_goal->goal_tolerance);
    goal.path_tolerance_rad = extract_min_positive_tolerance(ros_goal->path_tolerance);
    goal.points.reserve(ros_goal->trajectory.points.size());
    for (const auto& pt : ros_goal->trajectory.points) {
      TrajectoryPoint out_pt;
      out_pt.time_from_start_s = duration_to_seconds(pt.time_from_start);
      out_pt.positions = pt.positions;
      out_pt.velocities = pt.velocities;
      goal.points.push_back(std::move(out_pt));
    }

    const TrajectoryResult outcome = commands_->execute_joint_trajectory(
        goal,
        [this, &handle]() { return stop_requested_.load() || handle->is_canceling(); },
        [this, &handle](const TrajectoryFeedback& fb) {
          auto msg = std::make_shared<FollowJointTrajectory::Feedback>();
          if (node_) {
            msg->header.stamp = node_->now();
          }
          msg->joint_names = fb.joint_names;
          msg->desired.positions = fb.desired_positions;
          msg->actual.positions = fb.actual_positions;
          msg->error.positions = fb.error_positions;
          handle->publish_feedback(msg);
        });

    commands_received_.fetch_add(1, std::memory_order_relaxed);
    result->error_code = outcome.succeeded ? FollowJointTrajectory::Result::SUCCESSFUL
                                           : outcome.error_code;
    result->error_string = outcome.message;
    if (outcome.succeeded) {
      handle->succeed(result);
    } else if (outcome.canceled) {
      handle->canceled(result);
    } else {
      commands_rejected_.fetch_add(1, std::memory_order_relaxed);
      handle->abort(result);
    }
  }

  void execute_gripper_command(const std::string& side,
                               const std::shared_ptr<GoalHandleGripper>& handle) {
    auto result = std::make_shared<GripperCommand::Result>();
    if (commands_ == nullptr || !handle) {
      result->stalled = false;
      result->reached_goal = false;
      if (handle) {
        handle->abort(result);
      }
      return;
    }
    try {
      const auto ros_goal = handle->get_goal();
      GripperGoal goal;
      goal.side = side;
      goal.position = std::clamp(ros_goal->command.position, 0.0, 1.0);
      goal.max_effort =
          (std::isfinite(ros_goal->command.max_effort) && ros_goal->command.max_effort > 0.0)
              ? ros_goal->command.max_effort
              : 20.0;
      goal.max_vel = 1.0;
      (void)commands_->command_gripper(goal);
      commands_received_.fetch_add(1, std::memory_order_relaxed);
      result->position = goal.position;
      result->effort = goal.max_effort;
      result->stalled = false;
      result->reached_goal = true;
      handle->succeed(result);
    } catch (const std::exception& exc) {
      commands_rejected_.fetch_add(1, std::memory_order_relaxed);
      result->stalled = false;
      result->reached_goal = false;
      if (node_) {
        RCLCPP_ERROR(node_->get_logger(), "shidou_bridge gripper '%s' failed: %s",
                     side.c_str(), exc.what());
      }
      handle->abort(result);
    }
  }

  void reset_handles() {
    fjt_servers_.clear();
    gripper_servers_.clear();
    services_.clear();
    subscriptions_.clear();
    joint_state_pub_.reset();
    odom_pub_.reset();
    tf_pub_.reset();
    lidar_pub_.reset();
    system_state_pub_.reset();
    action_status_pub_.reset();
    action_feedback_pub_.reset();
    action_result_pub_.reset();
    urdf_description_pub_.reset();
    srdf_description_pub_.reset();
    executor_.reset();
    node_.reset();
  }

  void reject(const char* what, const std::string& message) {
    commands_rejected_.fetch_add(1, std::memory_order_relaxed);
    if (node_) {
      RCLCPP_ERROR(node_->get_logger(), "shidou_bridge ros2 %s rejected: %s", what,
                   message.c_str());
    }
  }

  void handle_joint_target(const std::string& group, const sensor_msgs::msg::JointState& msg) {
    try {
      if (commands_ == nullptr) {
        throw AdapterError("internal_error", "command sink is not bound");
      }
      Json payload = Json::object();
      payload["name"] = string_array_json(msg.name);
      payload["position"] = double_array_json(msg.position);
      commands_->publish_joint_target(group, payload);
      commands_received_.fetch_add(1, std::memory_order_relaxed);
    } catch (const AdapterError& exc) {
      reject("joint_target", exc.what());
    } catch (const std::exception& exc) {
      reject("joint_target", exc.what());
    }
  }

  void handle_cartesian_target(const std::string& group,
                               const geometry_msgs::msg::PoseStamped& msg) {
    try {
      if (commands_ == nullptr) {
        throw AdapterError("internal_error", "command sink is not bound");
      }
      Json payload = Json::object();
      Json pose = Json::object();
      pose["position"] = vector3_json(msg.pose.position.x, msg.pose.position.y,
                                      msg.pose.position.z);
      pose["orientation"] = quaternion_json(msg.pose.orientation.x, msg.pose.orientation.y,
                                            msg.pose.orientation.z, msg.pose.orientation.w);
      payload["target_pose"] = std::move(pose);
      if (!msg.header.frame_id.empty()) {
        payload["base_frame"] = msg.header.frame_id;
      }
      commands_->publish_cartesian_target(group, payload);
      commands_received_.fetch_add(1, std::memory_order_relaxed);
    } catch (const AdapterError& exc) {
      reject("cartesian_target", exc.what());
    } catch (const std::exception& exc) {
      reject("cartesian_target", exc.what());
    }
  }

  void handle_twist(const geometry_msgs::msg::Twist& msg) {
    try {
      if (commands_ == nullptr) {
        throw AdapterError("internal_error", "command sink is not bound");
      }
      Json payload = Json::object();
      payload["linear"] = vector3_json(msg.linear.x, msg.linear.y, msg.linear.z);
      payload["angular"] = vector3_json(msg.angular.x, msg.angular.y, msg.angular.z);
      commands_->command_chassis_velocity(payload, watchdog_ms_);
      commands_received_.fetch_add(1, std::memory_order_relaxed);
    } catch (const AdapterError& exc) {
      reject("cmd_vel", exc.what());
    } catch (const std::exception& exc) {
      reject("cmd_vel", exc.what());
    }
  }

  void handle_send_goal(const std_msgs::msg::String& msg) {
    try {
      if (commands_ == nullptr) {
        throw AdapterError("internal_error", "command sink is not bound");
      }
      const Json parsed = Json::parse(msg.data);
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
        goal_id = "goal-ros2-" + std::to_string(sequence);
      }
      commands_->send_follow_cartesian(goal_id, goal);
      commands_received_.fetch_add(1, std::memory_order_relaxed);
    } catch (const AdapterError& exc) {
      reject("follow_cartesian goal", exc.what());
    } catch (const std::exception& exc) {
      reject("follow_cartesian goal", exc.what());
    }
  }

  void handle_cancel(const std_msgs::msg::String& msg) {
    try {
      if (commands_ == nullptr) {
        throw AdapterError("internal_error", "command sink is not bound");
      }
      const Json parsed = Json::parse(msg.data);
      if (!parsed.is_object() || !parsed.contains("goal_id") ||
          !parsed.at("goal_id").is_string() || parsed.at("goal_id").as_string().empty()) {
        throw AdapterError("invalid_request",
                           "follow_cartesian cancel requires a non-empty string 'goal_id'");
      }
      commands_->cancel_follow_cartesian(parsed.at("goal_id").as_string());
      commands_received_.fetch_add(1, std::memory_order_relaxed);
    } catch (const AdapterError& exc) {
      reject("follow_cartesian cancel", exc.what());
    } catch (const std::exception& exc) {
      reject("follow_cartesian cancel", exc.what());
    }
  }

  std::string sn_;
  std::string namespace_;
  std::string default_mode_ = "CSP";
  std::uint32_t watchdog_ms_ = 250;

  std::atomic<bool> initialized_{false};
  std::atomic<bool> started_{false};
  std::atomic<bool> stop_requested_{false};

  mutable std::mutex publish_mutex_;
  std::mutex action_threads_mutex_;
  std::vector<std::shared_ptr<TrackedThread>> action_threads_;

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread spin_thread_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  std::vector<rclcpp::ServiceBase::SharedPtr> services_;
  std::vector<rclcpp_action::Server<FollowJointTrajectory>::SharedPtr> fjt_servers_;
  std::vector<rclcpp_action::Server<GripperCommand>::SharedPtr> gripper_servers_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr system_state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr action_status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr action_feedback_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr action_result_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr urdf_description_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr srdf_description_pub_;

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

std::unique_ptr<IBridgeAdapter> make_real_ros2_adapter() {
  return std::make_unique<Ros2RealAdapter>();
}

}  // namespace shidou::bridge

#endif
