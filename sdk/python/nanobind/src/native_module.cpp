// nanobind bindings around the C++20 shidou_sdk client.
//
// The bindings expose the transport, lease, streaming and asset-sync surface.
// Structured results are returned as JSON strings (matching the pure-Python
// client's JSON control plane) so Python callers can decode them with the
// standard library and the binding stays small.

#include <nanobind/nanobind.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/unique_ptr.h>
#include <nanobind/stl/vector.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "shidou/spec/schema_hash.hpp"
#include "shidou_sdk/assets.hpp"
#include "shidou_sdk/errors.hpp"
#include "shidou_sdk/json.hpp"
#include "shidou_sdk/client.hpp"
#include "shidou_sdk/subscription.hpp"

namespace nb = nanobind;
using namespace shidou::sdk;

namespace {

using WaypointTuple =
    std::tuple<double, double, double, double, double, double, double, double, double>;

std::optional<std::string> optional_path_from_py(const std::optional<nb::object>& value) {
  if (!value.has_value() || value->is_none()) {
    return std::nullopt;
  }
  nb::object fspath = nb::module_::import_("os").attr("fspath")(*value);
  return nb::cast<std::string>(fspath);
}

shidou::v1::Pose make_pose(double x, double y, double z, double qx, double qy, double qz,
                           double qw) {
  shidou::v1::Pose pose;
  shidou::v1::Vector3 position;
  position.x = x;
  position.y = y;
  position.z = z;
  shidou::v1::Quaternion orientation;
  orientation.x = qx;
  orientation.y = qy;
  orientation.z = qz;
  orientation.w = qw;
  pose.position = position;
  pose.orientation = orientation;
  return pose;
}

Json parse_params(const std::string& params_json) {
  if (params_json.empty()) {
    return Json::object();
  }
  return Json::parse(params_json);
}

class JsonSubscription {
 public:
  explicit JsonSubscription(std::shared_ptr<Subscription<Json>> subscription)
      : subscription_(std::move(subscription)) {}

  std::int64_t id() const { return subscription_->id(); }
  const std::string& key_expr() const { return subscription_->key_expr(); }
  const std::string& local_key_expr() const { return subscription_->local_key_expr(); }
  const std::string& topic() const { return subscription_->topic(); }
  bool closed() const { return subscription_->closed(); }
  std::uint64_t received() const { return subscription_->received(); }
  std::uint64_t dropped() const { return subscription_->dropped(); }
  std::uint64_t max_queue_depth() const { return subscription_->max_queue_depth(); }
  std::uint64_t callback_errors() const { return subscription_->callback_errors(); }
  std::size_t queue_depth() const { return subscription_->queue_depth(); }

  std::optional<std::string> next_json(double timeout_s) {
    std::optional<Json> message = subscription_->next_message(timeout_s);
    if (!message.has_value()) {
      return std::nullopt;
    }
    return message->dump();
  }

  void close() { subscription_->close(); }

 private:
  std::shared_ptr<Subscription<Json>> subscription_;
};

}  // namespace

NB_MODULE(_native, m) {
  m.doc() =
      "nanobind bindings for the Shidou v4 C++20 client SDK (leases, streaming control, "
      "asset cache)";

  m.attr("PROTOCOL_MAJOR") = static_cast<std::uint32_t>(shidou::v1::kProtocolMajor);
  m.attr("SCHEMA_HASH") = std::string(shidou::v1::kSchemaHash);
  m.attr("SPEC_SEMVER") = std::string(shidou::v1::kSpecSemver);
  m.attr("DEFAULT_GATEWAY_PORT") = kDefaultGatewayPort;
  m.attr("DEFAULT_HTTPS_PORT") = kDefaultHttpsPort;
  m.attr("GROUP_WHOLE_BODY") = kGroupWholeBody;
  m.attr("GROUP_GRIPPERS") = kGroupGrippers;
  m.attr("GROUP_LIFT") = kGroupLift;
  m.attr("GROUP_CHASSIS") = kGroupChassis;

  nb::exception<SdkError> sdk_error(m, "SdkError", PyExc_RuntimeError);
  nb::exception<ConnectionClosedError>(m, "ConnectionClosedError", sdk_error.ptr());
  nb::exception<TlsPinError>(m, "TlsPinError", sdk_error.ptr());
  nb::exception<TimeoutError>(m, "TimeoutError", sdk_error.ptr());
  nb::exception<AssetError>(m, "AssetError", sdk_error.ptr());
  nb::exception<HandshakeError> handshake_error(m, "HandshakeError", sdk_error.ptr());
  nb::exception<ProtocolMismatchError>(m, "ProtocolMismatchError", handshake_error.ptr());
  nb::exception<StatusError>(m, "StatusError", sdk_error.ptr());

  nb::class_<ConnectOptions>(m, "ConnectOptions")
      .def(nb::init<>())
      .def_rw("host", &ConnectOptions::host)
      .def_rw("port", &ConnectOptions::port)
      .def_rw("read_only", &ConnectOptions::read_only)
      .def_prop_rw(
          "cache_dir", [](const ConnectOptions& o) { return o.cache_dir; },
          [](ConnectOptions& o, const std::optional<nb::object>& v) {
            o.cache_dir = optional_path_from_py(v);
          })
      .def_rw("https_port", &ConnectOptions::https_port)
      .def_prop_rw(
          "cert_path", [](const ConnectOptions& o) { return o.cert_path; },
          [](ConnectOptions& o, const std::optional<nb::object>& v) {
            o.cert_path = optional_path_from_py(v);
          })
      .def_rw("cert_fingerprint", &ConnectOptions::cert_fingerprint)
      .def_prop_rw(
          "device_ca", [](const ConnectOptions& o) { return o.device_ca; },
          [](ConnectOptions& o, const std::optional<nb::object>& v) {
            o.device_ca = optional_path_from_py(v);
          })
      .def_prop_rw(
          "ca_cert", [](const ConnectOptions& o) { return o.ca_cert; },
          [](ConnectOptions& o, const std::optional<nb::object>& v) {
            o.ca_cert = optional_path_from_py(v);
          })
      .def_rw("tofu", &ConnectOptions::tofu)
      .def_rw("trust_on_first_use", &ConnectOptions::trust_on_first_use)
      .def_prop_rw(
          "tofu_store", [](const ConnectOptions& o) { return o.tofu_store; },
          [](ConnectOptions& o, const std::optional<nb::object>& v) {
            o.tofu_store = optional_path_from_py(v);
          })
      .def_rw("timeout_s", &ConnectOptions::timeout_s)
      .def_rw("protocol_major", &ConnectOptions::protocol_major)
      .def_rw("schema_hash", &ConnectOptions::schema_hash)
      .def_rw("queue_size", &ConnectOptions::queue_size)
      .def_rw("client_name", &ConnectOptions::client_name);

  nb::class_<LeaseOptions>(m, "LeaseOptions")
      .def(nb::init<>())
      .def_rw("group_mask", &LeaseOptions::group_mask)
      .def_rw("groups", &LeaseOptions::groups)
      .def_rw("mode", &LeaseOptions::mode)
      .def_rw("delegated", &LeaseOptions::delegated)
      .def_rw("delegate_to", &LeaseOptions::delegate_to)
      .def_rw("ttl_ms", &LeaseOptions::ttl_ms)
      .def_rw("display_name", &LeaseOptions::display_name)
      .def_rw("stop_before_release", &LeaseOptions::stop_before_release)
      .def_rw("renew_interval_s", &LeaseOptions::renew_interval_s);

  nb::class_<AssetManifest>(m, "AssetManifest")
      .def_ro("assets_sha256", &AssetManifest::assets_sha256)
      .def_ro("model_code", &AssetManifest::model_code)
      .def_ro("variant", &AssetManifest::variant)
      .def_ro("files", &AssetManifest::files)
      .def_ro("manifest_sha256", &AssetManifest::manifest_sha256);

  nb::class_<AssetSyncResult>(m, "AssetSyncResult")
      .def_ro("assets_sha256", &AssetSyncResult::assets_sha256)
      .def_ro("cache_hit", &AssetSyncResult::cache_hit)
      .def_ro("cache_path", &AssetSyncResult::cache_path)
      .def_ro("manifest", &AssetSyncResult::manifest)
      .def_ro("files_downloaded", &AssetSyncResult::files_downloaded)
      .def_ro("bytes_downloaded", &AssetSyncResult::bytes_downloaded)
      .def_ro("elapsed_ms", &AssetSyncResult::elapsed_ms)
      .def_ro("model_code", &AssetSyncResult::model_code)
      .def_ro("variant", &AssetSyncResult::variant);

  nb::class_<LeaseGuard>(m, "LeaseGuard")
      .def_prop_ro("lease_id", [](const LeaseGuard& guard) { return guard.lease_id(); })
      .def_prop_ro("epoch", [](const LeaseGuard& guard) { return guard.epoch(); })
      .def_prop_ro("group_mask", [](const LeaseGuard& guard) { return guard.group_mask(); })
      .def_prop_ro("requested_ttl_ms",
                   [](const LeaseGuard& guard) { return guard.requested_ttl_ms(); })
      .def_prop_ro("granted_ttl_ms",
                   [](const LeaseGuard& guard) { return guard.granted_ttl_ms(); })
      .def_prop_ro("released", [](const LeaseGuard& guard) { return guard.released(); })
      .def_prop_ro("active", [](const LeaseGuard& guard) { return guard.active(); })
      .def("token_json", [](const LeaseGuard& guard) { return guard.token().dump(); })
      .def_prop_ro("renewals", [](const LeaseGuard& guard) { return guard.renewals(); })
      .def_prop_ro("renew_errors", [](const LeaseGuard& guard) { return guard.renew_errors(); })
      .def_prop_ro("reacquisitions",
                   [](const LeaseGuard& guard) { return guard.reacquisitions(); })
      .def_prop_ro("last_remaining_ms",
                   [](const LeaseGuard& guard) { return guard.last_remaining_ms(); })
      .def_prop_ro("last_renew_error",
                   [](const LeaseGuard& guard) { return guard.last_renew_error(); })
      .def("refresh", &LeaseGuard::refresh)
      .def("release", &LeaseGuard::release)
      .def("__enter__", [](LeaseGuard& guard) -> LeaseGuard& { return guard; },
           nb::rv_policy::reference)
      .def("__exit__",
           [](LeaseGuard& guard, nb::object, nb::object, nb::object) {
             guard.release();
             return false;
           },
           nb::arg("exc_type").none(), nb::arg("exc_value").none(), nb::arg("traceback").none());

  nb::class_<JsonSubscription>(m, "JsonSubscription")
      .def_prop_ro("id", &JsonSubscription::id)
      .def_prop_ro("key_expr", &JsonSubscription::key_expr)
      .def_prop_ro("local_key_expr", &JsonSubscription::local_key_expr)
      .def_prop_ro("topic", &JsonSubscription::topic)
      .def_prop_ro("closed", &JsonSubscription::closed)
      .def_prop_ro("received", &JsonSubscription::received)
      .def_prop_ro("dropped", &JsonSubscription::dropped)
      .def_prop_ro("max_queue_depth", &JsonSubscription::max_queue_depth)
      .def_prop_ro("callback_errors", &JsonSubscription::callback_errors)
      .def_prop_ro("queue_depth", &JsonSubscription::queue_depth)
      .def("next_json", &JsonSubscription::next_json, nb::arg("timeout_s") = 0.0)
      .def("close", &JsonSubscription::close)
      .def("__enter__", [](JsonSubscription& sub) -> JsonSubscription& { return sub; },
           nb::rv_policy::reference)
      .def("__exit__",
           [](JsonSubscription& sub, nb::object, nb::object, nb::object) {
             sub.close();
             return false;
           },
           nb::arg("exc_type").none(), nb::arg("exc_value").none(), nb::arg("traceback").none());

  nb::class_<RobotClient>(m, "RobotClient")
      .def_static("connect", []() { return RobotClient::connect(); })
      .def_static("connect", [](const ConnectOptions& options) { return RobotClient::connect(options); },
                  nb::arg("options"))
      .def_static("discover", [](int timeout_ms) {
        std::vector<std::string> rendered;
        for (const Json& entry : RobotClient::discover(timeout_ms)) {
          rendered.push_back(entry.dump());
        }
        return rendered;
      }, nb::arg("timeout_ms") = 1500)
      .def_prop_ro("connected", [](const RobotClient& client) { return client.connected(); })
      .def_prop_ro("role", [](const RobotClient& client) { return client.role(); })
      .def_prop_ro("sn", [](const RobotClient& client) { return client.sn(); })
      .def_prop_ro("session_id", [](const RobotClient& client) { return client.session_id(); })
      .def_prop_ro("protocol_major",
                   [](const RobotClient& client) { return client.protocol_major(); })
      .def_prop_ro("schema_hash", [](const RobotClient& client) { return client.schema_hash(); })
      .def_prop_ro("spec_semver", [](const RobotClient& client) { return client.spec_semver(); })
      .def_prop_ro("options", [](const RobotClient& client) { return client.options(); })
      .def("hello_ack_json", [](const RobotClient& client) { return client.hello_ack().dump(); })
      .def("close", &RobotClient::close)
      .def("__enter__", [](RobotClient& client) -> RobotClient& { return client; },
           nb::rv_policy::reference)
      .def("__exit__",
           [](RobotClient& client, nb::object, nb::object, nb::object) {
             client.close();
             return false;
           },
           nb::arg("exc_type").none(), nb::arg("exc_value").none(), nb::arg("traceback").none())
      .def("ping_json",
           [](RobotClient& client, double timeout_s) { return client.ping(timeout_s).dump(); },
           nb::arg("timeout_s") = 5.0)
      .def("call_rpc_json",
           [](RobotClient& client, const std::string& method, const std::string& params_json,
              const LeaseGuard* lease, double timeout_s) {
             return client.call_rpc(method, parse_params(params_json), lease, timeout_s).dump();
           },
           nb::arg("method"), nb::arg("params_json") = "{}", nb::arg("lease") = nb::none(),
           nb::arg("timeout_s") = 5.0)
      .def("acquire_control",
           [](RobotClient& client, const LeaseOptions& options) {
             return client.acquire_control(options);
           },
           nb::arg("options"))
      .def("acquire_control", [](RobotClient& client) { return client.acquire_control({}); })
      .def("acquire_control_group",
           [](RobotClient& client, const std::string& group, std::uint64_t ttl_ms) {
             return client.acquire_control_group(group, ttl_ms);
           },
           nb::arg("group"), nb::arg("ttl_ms") = 1000)
      .def("acquire_control_mask",
           [](RobotClient& client, std::uint32_t group_mask, std::uint64_t ttl_ms) {
             return client.acquire_control_mask(group_mask, ttl_ms);
           },
           nb::arg("group_mask"), nb::arg("ttl_ms") = 1000)
      .def("enable_motion_json",
           [](RobotClient& client, const LeaseGuard& lease, double timeout_s) {
             return client.enable_motion(lease, timeout_s).dump();
           },
           nb::arg("lease"), nb::arg("timeout_s") = 5.0)
      .def("disable_motion_json",
           [](RobotClient& client, double timeout_s) {
             return client.disable_motion(timeout_s).dump();
           },
           nb::arg("timeout_s") = 5.0)
      .def("publish_joint_target_json",
           [](RobotClient& client, const LeaseGuard& lease, const std::string& planning_group,
              const std::vector<std::string>& joint_names, const std::vector<double>& positions,
              const std::vector<double>& max_vel, const std::vector<double>& max_accel,
              double duration_sec, const std::string& group, double timeout_s) {
             shidou::v1::JointAngleTarget target;
             target.planning_group = planning_group;
             target.joint_names = joint_names;
             target.positions = positions;
             target.max_vel = max_vel;
             target.max_accel = max_accel;
             target.duration_sec = duration_sec;
             return client.publish_joint_target(lease, target, group, timeout_s).dump();
           },
           nb::arg("lease"), nb::arg("planning_group"), nb::arg("joint_names"),
           nb::arg("positions"), nb::arg("max_vel") = std::vector<double>{},
           nb::arg("max_accel") = std::vector<double>{}, nb::arg("duration_sec") = 0.0,
           nb::arg("group") = "", nb::arg("timeout_s") = 5.0)
      .def("publish_cartesian_target_json",
           [](RobotClient& client, const LeaseGuard& lease, const std::string& planning_group,
              const std::string& base_frame, const std::string& ee_frame, double x, double y,
              double z, double qx, double qy, double qz, double qw, double velocity_scale,
              const std::string& group, double timeout_s) {
             shidou::v1::CartesianTarget target;
             target.planning_group = planning_group;
             target.base_frame = base_frame;
             target.ee_frame = ee_frame;
             target.target_pose = make_pose(x, y, z, qx, qy, qz, qw);
             target.velocity_scale = velocity_scale;
             return client.publish_cartesian_target(lease, target, group, timeout_s).dump();
           },
           nb::arg("lease"), nb::arg("planning_group"), nb::arg("base_frame"), nb::arg("ee_frame"),
           nb::arg("x"), nb::arg("y"), nb::arg("z"), nb::arg("qx"), nb::arg("qy"), nb::arg("qz"),
           nb::arg("qw"), nb::arg("velocity_scale") = 1.0, nb::arg("group") = "",
           nb::arg("timeout_s") = 5.0)
      .def("move_preset_json",
           [](RobotClient& client, const LeaseGuard& lease, const std::string& group,
              const std::string& preset, double vel_scale, double timeout_s) {
             return client.move_preset(lease, group, preset, vel_scale, timeout_s).dump();
           },
           nb::arg("lease"), nb::arg("group"), nb::arg("preset"), nb::arg("vel_scale") = 0.5,
           nb::arg("timeout_s") = 5.0)
      .def("set_gripper_json",
           [](RobotClient& client, const LeaseGuard& lease, const std::string& side,
              double position, double max_effort, double max_vel, double timeout_s) {
             shidou::v1::SetGripperRequest request;
             request.side = side;
             request.position = position;
             request.max_effort = max_effort;
             request.max_vel = max_vel;
             return client.set_gripper(lease, request, timeout_s).dump();
           },
           nb::arg("lease"), nb::arg("side"), nb::arg("position"),
           nb::arg("max_effort") = 20.0, nb::arg("max_vel") = 0.1, nb::arg("timeout_s") = 5.0)
      .def("set_lift_json",
           [](RobotClient& client, const LeaseGuard& lease, double height_m, double max_vel_mps,
              double timeout_s) {
             return client.set_lift(lease, height_m, max_vel_mps, timeout_s).dump();
           },
           nb::arg("lease"), nb::arg("height_m"), nb::arg("max_vel_mps") = 0.05,
           nb::arg("timeout_s") = 5.0)
      .def("set_chassis_velocity_json",
           [](RobotClient& client, const LeaseGuard& lease, double vx, double wz,
              std::uint32_t hold_ms, double timeout_s) {
             return client.set_chassis_velocity(lease, vx, wz, hold_ms, timeout_s).dump();
           },
           nb::arg("lease"), nb::arg("vx"), nb::arg("wz"), nb::arg("hold_ms") = 0,
           nb::arg("timeout_s") = 5.0)
      .def("cartesian_move_single_json",
           [](RobotClient& client, const LeaseGuard& lease, const std::string& planning_group,
              const std::string& base_frame, const std::string& ee_frame, double x, double y,
              double z, double qx, double qy, double qz, double qw, const std::string& motion_type,
              double velocity_scale, double accel_scale, bool check_env_collision,
              double timeout_s) {
             shidou::v1::CartesianMoveSingleRequest request;
             request.planning_group = planning_group;
             request.base_frame = base_frame;
             request.ee_frame = ee_frame;
             request.target_pose = make_pose(x, y, z, qx, qy, qz, qw);
             request.motion_type = motion_type;
             request.velocity_scale = velocity_scale;
             request.accel_scale = accel_scale;
             request.check_env_collision = check_env_collision;
             return client.cartesian_move_single(lease, request, timeout_s).dump();
           },
           nb::arg("lease"), nb::arg("planning_group"), nb::arg("base_frame"), nb::arg("ee_frame"),
           nb::arg("x"), nb::arg("y"), nb::arg("z"), nb::arg("qx"), nb::arg("qy"), nb::arg("qz"),
           nb::arg("qw"), nb::arg("motion_type") = "MoveL", nb::arg("velocity_scale") = 0.5,
           nb::arg("accel_scale") = 0.5, nb::arg("check_env_collision") = true,
           nb::arg("timeout_s") = 5.0)
      .def("cartesian_move_multi_json",
           [](RobotClient& client, const LeaseGuard& lease, const std::string& planning_group,
              const std::string& base_frame, const std::string& ee_frame,
              const std::vector<WaypointTuple>& waypoints, double accel_scale, double jerk_scale,
              bool check_env_collision, double timeout_s) {
             shidou::v1::CartesianMoveMultiRequest request;
             request.planning_group = planning_group;
             request.base_frame = base_frame;
             request.ee_frame = ee_frame;
             request.accel_scale = accel_scale;
             request.jerk_scale = jerk_scale;
             request.check_env_collision = check_env_collision;
             for (const WaypointTuple& waypoint : waypoints) {
               shidou::v1::CartesianWaypoint entry;
               entry.pose = make_pose(std::get<0>(waypoint), std::get<1>(waypoint),
                                      std::get<2>(waypoint), std::get<3>(waypoint),
                                      std::get<4>(waypoint), std::get<5>(waypoint),
                                      std::get<6>(waypoint));
               entry.blend_radius_m = std::get<7>(waypoint);
               entry.velocity_scale = std::get<8>(waypoint);
               request.waypoints.push_back(entry);
             }
             return client.cartesian_move_multi(lease, request, timeout_s).dump();
           },
           nb::arg("lease"), nb::arg("planning_group"), nb::arg("base_frame"), nb::arg("ee_frame"),
           nb::arg("waypoints"), nb::arg("accel_scale") = 0.5, nb::arg("jerk_scale") = 0.5,
           nb::arg("check_env_collision") = true, nb::arg("timeout_s") = 5.0)
      .def("estop_json",
           [](RobotClient& client, const std::string& reason, double timeout_s) {
             return client.estop(reason, timeout_s).dump();
           },
           nb::arg("reason") = "sdk_estop", nb::arg("timeout_s") = 5.0)
      .def("get_snapshot_json",
           [](RobotClient& client, double timeout_s) {
             return client.get_snapshot(timeout_s).dump();
           },
           nb::arg("timeout_s") = 5.0)
      .def("get_fault_history_json",
           [](RobotClient& client, std::uint32_t limit, double timeout_s) {
             return client.get_fault_history(limit, timeout_s).dump();
           },
           nb::arg("limit") = 0, nb::arg("timeout_s") = 5.0)
      .def("get_diagnostics_json",
           [](RobotClient& client, double timeout_s) {
             return client.get_diagnostics(timeout_s).dump();
           },
           nb::arg("timeout_s") = 5.0)
      .def("list_sensors_json",
           [](RobotClient& client, double timeout_s) {
             return client.list_sensors(timeout_s).dump();
           },
           nb::arg("timeout_s") = 5.0)
      .def("list_controllers_json",
           [](RobotClient& client, double timeout_s) {
             return client.list_controllers(timeout_s).dump();
           },
           nb::arg("timeout_s") = 5.0)
      .def("get_identity_json",
           [](RobotClient& client, double timeout_s) {
             return client.get_identity(timeout_s).dump();
           },
           nb::arg("timeout_s") = 5.0)
      .def("get_ownership_json",
           [](RobotClient& client, double timeout_s) {
             return client.get_ownership(timeout_s).dump();
           },
           nb::arg("timeout_s") = 5.0)
      .def("get_gateway_status_json",
           [](RobotClient& client, double timeout_s) {
             return client.get_gateway_status(timeout_s).dump();
           },
           nb::arg("timeout_s") = 5.0)
      .def("get_forwarded_commands_json",
           [](RobotClient& client, std::uint32_t limit, double timeout_s) {
             return client.get_forwarded_commands(limit, timeout_s).dump();
           },
           nb::arg("limit") = 16, nb::arg("timeout_s") = 5.0)
      .def("fetch_model_assets_cached",
           [](RobotClient& client, std::optional<std::uint16_t> https_port, double timeout_s) {
             return client.fetch_model_assets_cached(https_port, timeout_s);
           },
           nb::arg("https_port") = nb::none(), nb::arg("timeout_s") = 20.0)
      .def("subscribe_json",
           [](RobotClient& client, const std::string& key_expr, std::size_t queue_size) {
             return JsonSubscription(client.on_topic(key_expr, nullptr, queue_size));
           },
           nb::arg("key_expr"), nb::arg("queue_size") = 1024);
}
