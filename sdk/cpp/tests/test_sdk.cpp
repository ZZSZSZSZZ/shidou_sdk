#include <cmath>
#include <cstdint>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include "assets_internal.hpp"
#include "mapping.hpp"
#include "shidou/spec/schema_hash.hpp"
#include "shidou_sdk/errors.hpp"
#include "shidou_sdk/json.hpp"
#include "shidou_sdk/pacer.hpp"
#include "shidou_sdk/robot.hpp"
#include "tls.hpp"

namespace {

using shidou::sdk::AssetError;
using shidou::sdk::Json;
using shidou::sdk::JsonError;
using shidou::sdk::ProtocolMismatchError;
using shidou::sdk::StatusError;

int g_checks = 0;

void check(bool condition, const std::string& message) {
  ++g_checks;
  if (!condition) {
    throw std::runtime_error("check failed: " + message);
  }
}

template <typename Exception, typename Fn>
void check_throws(Fn&& action, const std::string& message) {
  ++g_checks;
  try {
    action();
  } catch (const Exception&) {
    return;
  } catch (const std::exception& exc) {
    throw std::runtime_error("check failed (" + message + "): wrong exception: " + exc.what());
  }
  throw std::runtime_error("check failed (" + message + "): no exception thrown");
}

void test_json() {
  const std::string raw =
      "{\"a\":1,\"b\":-42,\"c\":18446744073709551615,\"d\":1.5,\"e\":true,\"f\":null,"
      "\"g\":[1,\"two\",{\"nested\":3}],\"unicode\":\"\\u4f60\\u597d\"}";
  Json parsed = Json::parse(raw);
  check(parsed.is_object(), "parsed object");
  check(parsed.at("a").as_int64() == 1, "int field");
  check(parsed.at("b").as_int64() == -42, "negative int field");
  check(parsed.at("c").as_uint64() == 18446744073709551615ULL, "uint64 field");
  check(std::abs(parsed.at("d").as_double() - 1.5) < 1e-12, "double field");
  check(parsed.at("e").as_bool(), "bool field");
  check(parsed.at("f").is_null(), "null field");
  check(parsed.at("g").is_array() && parsed.at("g").size() == 3, "array field");
  check(parsed.at("g").at(1).as_string() == "two", "array string");
  check(parsed.at("g").at(2).at("nested").as_int64() == 3, "array object");
  check(parsed.at("unicode").as_string() == "\xE4\xBD\xA0\xE5\xA5\xBD", "unicode escape");

  const std::string dumped = parsed.dump();
  Json roundtrip = Json::parse(dumped);
  check(roundtrip == parsed, "json dump roundtrip");

  check(Json::parse("123").as_int64() == 123, "top-level number");
  check(Json::parse("\"text\"").as_string() == "text", "top-level string");
  check_throws<JsonError>([] { Json::parse("{broken"); }, "invalid json rejected");
  check_throws<JsonError>([] { Json::parse("{\"a\":1} trailing"); }, "trailing tokens rejected");

  Json object = Json::object();
  object["name"] = "shidou";
  object["count"] = 2;
  Json array = Json::array();
  array.push_back(Json(1));
  array.push_back(Json("x"));
  object["items"] = array;
  check(Json::parse(object.dump()) == object, "constructed object roundtrip");

  check(shidou::sdk::base64_encode("hello") == "aGVsbG8=", "base64 encode");
  check(shidou::sdk::base64_decode("aGVsbG8=") == "hello", "base64 decode");
  check(shidou::sdk::base64_decode("") == "", "base64 decode empty");
  check_throws<JsonError>([] { shidou::sdk::base64_decode("!!!"); }, "invalid base64 rejected");
}

void test_errors() {
  StatusError status(2002, "RPC_ERR_LEASE_REQUIRED", "lease required", false, 0, "",
                     Json::object(), "shidou/rpc/motion/enable");
  const std::string text = status.what();
  check(status.code() == 2002, "status code");
  check(status.name() == "RPC_ERR_LEASE_REQUIRED", "status name");
  check(text.find("shidou/rpc/motion/enable") != std::string::npos, "status method in message");
  check(text.find("lease required") != std::string::npos, "status message text");

  ProtocolMismatchError mismatch("protocol mismatch", 1005, "RPC_ERR_PROTOCOL_MISMATCH", 4,
                                 "abc");
  const shidou::sdk::HandshakeError& handshake = mismatch;
  check(handshake.code() == 1005, "handshake error code");
  check(handshake.expected_protocol_major() == 4, "handshake expected protocol");
  check(handshake.expected_schema_hash() == "abc", "handshake expected schema");
  const std::string message = handshake.what();
  check(message == "protocol mismatch", "handshake message");
}

void test_tls_helpers() {
  const std::string lower_hex =
      "00112233445566778899aabbccddeeff00112233445566778899aabbccddeeff";
  std::string upper_colons;
  for (std::size_t index = 0; index < lower_hex.size(); ++index) {
    if (index > 0 && index % 2 == 0) {
      upper_colons.push_back(':');
    }
    char ch = lower_hex[index];
    if (ch >= 'a' && ch <= 'f') {
      ch = static_cast<char>(ch - 'a' + 'A');
    }
    upper_colons.push_back(ch);
  }
  check(shidou::sdk::normalize_fingerprint("sha256:" + upper_colons) == lower_hex,
        "normalize prefix");
  std::string dashed = lower_hex.substr(0, 2) + "-" + lower_hex.substr(2, 16) + "-" +
                       lower_hex.substr(18);
  check(shidou::sdk::normalize_fingerprint(" " + dashed + " ") == lower_hex, "normalize dashes");
  check_throws<shidou::sdk::TlsPinError>(
      [] { shidou::sdk::normalize_fingerprint("xyz"); }, "normalize rejects non hex");
  check_throws<shidou::sdk::TlsPinError>(
      [] { shidou::sdk::normalize_fingerprint(std::string(64, 'z')); },
      "normalize rejects wrong length");
  check(shidou::sdk::sha256_hex("abc") ==
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
        "sha256 known vector");
  shidou::sdk::Sha256 incremental;
  incremental.update("a", 1);
  incremental.update("bc", 2);
  check(incremental.finish_hex() == shidou::sdk::sha256_hex("abc"), "incremental sha256");
  const std::string der = "not-a-real-cert";
  check(shidou::sdk::fingerprint_from_der(der) == shidou::sdk::sha256_hex(der),
        "fingerprint from der");
  const std::string builtin_ca = shidou::sdk::default_device_ca_pem();
  check(!builtin_ca.empty(), "builtin device ca pem non-empty");
  check(builtin_ca.find("-----BEGIN CERTIFICATE-----") != std::string::npos,
        "builtin device ca begin marker");
  check(builtin_ca.find("-----END CERTIFICATE-----") != std::string::npos,
        "builtin device ca end marker");
}

void test_mapping() {
  using namespace shidou::sdk::mapping;
  check(group_mask_from_name("left_arm") == 1, "left arm mask");
  check(group_mask_from_name(" Right_Arm ") == 2, "right arm mask trimmed");
  check(group_mask_from_name("whole_body") == 31, "whole body mask");
  check_throws<shidou::sdk::SdkError>([] { group_mask_from_name("torso"); },
                                      "unknown group rejected");
  check(group_name_from_mask(1) == "left_arm", "mask to name");
  check(group_name_from_mask(31) == "whole_body", "whole body mask to name");
  const std::vector<std::string> names = group_names_from_mask(31);
  check(names.size() == 5, "whole body group names");
  check(names.front() == "left_arm", "first group name");
  const std::vector<std::string> joints = joint_names_for_group("left_arm");
  check(joints.size() == 7 && joints.front() == "left_arm_joint_1", "left arm joints");
  check(joint_names_for_group("lift").size() == 1, "lift joints");
  check(control_mode_value(std::string("csp")) == 2, "control mode csp");
  check(control_mode_value(std::string("MIT")) == 1, "control mode mit");
  check(control_mode_value(std::string("damping")) == 6, "control mode damping");
  check(control_mode_value(Json("DAMPING")) == 6, "control mode damping json");
  check(control_mode_value(Json(6)) == 6, "control mode numeric damping");
  check(control_mode_value(Json(3)) == 3, "control mode json");
  check(system_mode_name(shidou::v1::SystemMode::SYSTEM_MODE_OPERATIONAL) == "OPERATIONAL",
        "system mode name");
  check(monotonic_now_ns() > 0, "monotonic clock");

  Json payload = Json::object();
  payload["sn"] = "SN-TEST-01";
  payload["hardware_sku"] = "S1_SIM";
  payload["system_mode"] = "OPERATIONAL";
  payload["motion_enabled"] = true;
  payload["mono_time_ns"] = 123456;
  payload["wall_time_ns"] = 654321;
  payload["bus_voltage_v"] = 24.2;
  payload["mem_total_mb"] = 4096.0;
  payload["estop_latched"] = false;
  Json motion = Json::object();
  motion["system_mode"] = "OPERATIONAL";
  Json groups = Json::array();
  Json group = Json::object();
  group["group_bit"] = 1;
  group["group_name"] = "left_arm";
  group["state"] = "RUNNING";
  group["active_mode"] = "CSP";
  groups.push_back(group);
  motion["groups"] = groups;
  Json joints_json = Json::array();
  Json joint = Json::object();
  joint["joint_name"] = "left_arm_joint_1";
  joint["group_bit"] = 1;
  joint["state"] = "ENABLED";
  joint["active_mode"] = "CSP";
  joint["position"] = 0.25;
  joints_json.push_back(joint);
  motion["joints"] = joints_json;
  payload["motion"] = motion;

  Json hello = Json::object();
  hello["sn"] = "SN-FALLBACK";
  const shidou::v1::RobotGlobalState state = global_state_from_payload(payload, &hello, nullptr);
  check(state.sn == "SN-TEST-01", "global state sn");
  check(state.hardware_sku == "S1_SIM", "global state sku");
  check(state.system_health == shidou::v1::SystemHealth::SYSTEM_HEALTH_ACTIVE,
        "global state derived health");
  check(state.mono_time_ns == 123456 && state.wall_time_ns == 654321, "global state times");
  check(state.motion.has_value(), "global state motion");
  check(state.motion->groups.size() == 1, "motion groups size");
  check(state.motion->groups[0].state == shidou::v1::GroupState::GROUP_STATE_RUNNING,
        "motion group state");
  check(state.motion->groups[0].active_mode == shidou::v1::ControlMode::CONTROL_MODE_CSP,
        "motion group mode");
  check(state.motion->joints.size() == 1, "motion joints size");
  check(state.motion->joints[0].joint_name == "left_arm_joint_1", "motion joint name");
  check(state.motion->joints[0].state == shidou::v1::ActuatorState::ACTUATOR_STATE_ENABLED,
        "motion joint state");
  check(std::abs(state.motion->joints[0].position - 0.25) < 1e-12, "motion joint position");
  check(state.power.has_value() && std::abs(state.power->bus_voltage_v - 24.2f) < 0.01f,
        "global state power");
  check(std::abs(state.mem_total_mb - 4096.0f) < 0.01f, "global state memory");

  Json no_sn = Json::object();
  no_sn["motion"] = Json::object();
  const shidou::v1::RobotGlobalState fallback = global_state_from_payload(no_sn, &hello, nullptr);
  check(fallback.sn == "SN-FALLBACK", "global state sn hello fallback");

  Json wrapped_state = Json::object();
  wrapped_state["sn"] = "SN-WRAPPED-01";
  wrapped_state["hardware_sku"] = "S1";
  wrapped_state["system_health"] = "READY";
  wrapped_state["mono_time_ns"] = 222333;
  Json wrapped_motion = Json::object();
  wrapped_motion["system_mode"] = "OPERATIONAL";
  wrapped_motion["park_before_disable"] = false;
  Json wrapped_groups = Json::array();
  Json wrapped_group = Json::object();
  wrapped_group["group_bit"] = 1;
  wrapped_group["group_name"] = "left_arm";
  wrapped_group["state"] = "DISABLED";
  wrapped_group["active_mode"] = "";
  wrapped_groups.push_back(wrapped_group);
  wrapped_motion["groups"] = wrapped_groups;
  wrapped_state["motion"] = wrapped_motion;
  Json wrapped_power = Json::object();
  wrapped_power["power_source"] = "EXTERNAL_DC";
  wrapped_power["battery_present"] = false;
  wrapped_power["bus_voltage_v"] = 24.0;
  wrapped_power["bus_current_a"] = 1.5;
  wrapped_power["estop_hw_asserted"] = false;
  wrapped_state["power"] = wrapped_power;
  Json wrapped = Json::object();
  wrapped["ok"] = true;
  wrapped["health"] = "READY";
  wrapped["state"] = wrapped_state;

  const Json normalized = snapshot_payload(wrapped);
  check(normalized.contains("sn") && normalized.at("sn").as_string() == "SN-WRAPPED-01",
        "snapshot payload unwraps state");
  check(normalized.contains("ok") && normalized.at("ok").as_bool(), "snapshot payload keeps envelope");
  check(normalized.contains("motion_enabled") && !normalized.at("motion_enabled").as_bool(),
        "snapshot payload derives motion disabled");
  check(normalized.contains("estop_latched") && !normalized.at("estop_latched").as_bool(),
        "snapshot payload derives estop released");
  check(snapshot_payload(payload).at("sn").as_string() == "SN-TEST-01",
        "snapshot payload keeps flat payload");

  const shidou::v1::RobotGlobalState wrapped_mapped =
      global_state_from_payload(wrapped, &hello, nullptr);
  check(wrapped_mapped.sn == "SN-WRAPPED-01", "wrapped global state sn");
  check(wrapped_mapped.system_health == shidou::v1::SystemHealth::SYSTEM_HEALTH_READY,
        "wrapped global state health");
  check(wrapped_mapped.mono_time_ns == 222333, "wrapped global state time");
  check(wrapped_mapped.motion.has_value(), "wrapped global state motion");
  check(wrapped_mapped.motion->system_mode == shidou::v1::SystemMode::SYSTEM_MODE_OPERATIONAL,
        "wrapped motion system mode");
  check(wrapped_mapped.motion->groups.size() == 1, "wrapped motion groups size");
  check(wrapped_mapped.motion->groups[0].state == shidou::v1::GroupState::GROUP_STATE_DISABLED,
        "wrapped motion group state");
  check(wrapped_mapped.power.has_value(), "wrapped global state power");
  check(wrapped_mapped.power->power_source == "EXTERNAL_DC", "wrapped power source");
  check(std::abs(wrapped_mapped.power->bus_voltage_v - 24.0f) < 0.01f, "wrapped bus voltage");
  check(!wrapped_mapped.power->estop_hw_asserted, "wrapped power estop");

  Json feedback_payload = Json::object();
  feedback_payload["tick_seq"] = 77;
  feedback_payload["system_mode"] = "OPERATIONAL";
  feedback_payload["joints"] = joints_json;
  const shidou::v1::ActuatorFeedback feedback =
      actuator_feedback_from_payload(feedback_payload, &hello, nullptr);
  check(feedback.tick_seq == 77, "feedback tick");
  check(feedback.items.size() == 1, "feedback items");
  check(feedback.items[0].motor_id == 1, "feedback default motor id");
  check(feedback.items[0].joint_name == "left_arm_joint_1", "feedback joint name");

  Json nav_payload = Json::parse(
      "{\"frame_id\":\"map\",\"pose_3d\":{\"position\":{\"x\":1.0,\"y\":2.0,\"z\":0.0},"
      "\"orientation\":{\"x\":0,\"y\":0,\"z\":0,\"w\":1}},\"localization_score\":0.9}");
  const shidou::v1::NavPoseState pose = nav_pose_from_payload(nav_payload, &hello, nullptr);
  check(pose.map_frame == "map", "nav map frame");
  check(pose.pose_3d.has_value() && pose.pose_3d->position.has_value(), "nav position");
  check(std::abs(pose.pose_3d->position->x - 1.0) < 1e-12, "nav position x");
  check(pose.pose_3d->orientation.has_value() &&
            std::abs(pose.pose_3d->orientation->w - 1.0) < 1e-12,
        "nav orientation w");
  check(std::abs(pose.localization_score - 0.9f) < 0.01f, "nav score");

  shidou::v1::JointAngleTarget target;
  target.planning_group = "left_arm";
  target.joint_names = joints;
  target.positions.assign(7, 0.1);
  target.max_vel.assign(7, 0.5);
  target.max_accel.assign(7, 2.0);
  target.duration_sec = 0.4;
  const Json wire = joint_angle_target_to_json(target, 9, 1000);
  check(wire.at("sequence").as_int64() == 9, "wire sequence fallback");
  check(wire.at("sender_mono_ns").as_int64() == 1000, "wire sender fallback");
  check(wire.at("planning_group").as_string() == "left_arm", "wire planning group");
  check(wire.at("joint_names").size() == 7, "wire joint names");
  check(wire.at("positions").size() == 7, "wire positions");
  check(std::abs(wire.at("duration_sec").as_double() - 0.4) < 1e-12, "wire duration");

  target.sequence = 5;
  target.sender_mono_ns = 2000;
  target.velocities.assign(7, 0.25);
  target.effort_ff.assign(7, 1.5);
  target.kp.assign(7, 60.0);
  target.kd.assign(7, 2.0);
  target.max_torque.assign(7, 10.0);
  target.gravity_comp = true;
  const Json explicit_wire = joint_angle_target_to_json(target, 9, 1000);
  check(explicit_wire.at("sequence").as_int64() == 5, "wire explicit sequence");
  check(explicit_wire.at("sender_mono_ns").as_int64() == 2000, "wire explicit sender");
  check(explicit_wire.at("velocities").size() == 7, "wire velocities");
  check(explicit_wire.at("effort_ff").size() == 7, "wire effort_ff");
  check(explicit_wire.at("kp").size() == 7, "wire kp");
  check(explicit_wire.at("kd").size() == 7, "wire kd");
  check(explicit_wire.at("max_torque").size() == 7, "wire max_torque");
  check(explicit_wire.at("gravity_comp").as_bool(), "wire gravity_comp");
  shidou::sdk::RobotClient::MotionLimits lim;
  lim.max_vel = 2.0;
  lim.max_accel = 12.0;
  lim.max_torque = 10.0;
  const auto mit = shidou::sdk::RobotClient::ActuatorTarget::mit(1, 0.1, 60.0, 2.0, 0.2, 1.0, lim);
  check(mit.mode == "MIT" && mit.limits.has_value() && *mit.limits->max_torque == 10.0,
        "two-axis MIT target");
  const auto pp = shidou::sdk::RobotClient::ActuatorTarget::pp(2, 0.5, lim);
  check(pp.mode == "PP" && pp.limits.has_value() && *pp.limits->max_accel == 12.0,
        "two-axis PP target");
}

void test_asset_helpers() {
  using namespace shidou::sdk::assets_detail;
  check(normalize_sha256("SHA256:" + std::string(64, 'A')) == std::string(64, 'a'),
        "normalize assets sha");
  check(normalize_sha256("not-hex").empty(), "normalize rejects non-hex sha");
  check(normalize_sha256("ABCDEF").empty(), "normalize rejects short sha");
  check(is_safe_relative_path("meshes/arm.glb"), "safe relative path");
  check(!is_safe_relative_path("../escape"), "reject parent path");
  check(!is_safe_relative_path("/absolute"), "reject absolute path");
  check(!is_safe_relative_path("a//b"), "reject empty component");
  check(!is_safe_relative_path("a/./b"), "reject dot component");
  check(!is_safe_relative_path(""), "reject empty path");
  check(url_encode_component("a/b c") == "a%2Fb%20c", "url encode");

  const std::string hash_a = shidou::sdk::sha256_hex("hello");
  const std::string hash_b = shidou::sdk::sha256_hex("world");
  std::map<std::string, std::string> files;
  files["a.txt"] = hash_a;
  files["meshes/b.glb"] = hash_b;
  const std::string expected_aggregate =
      shidou::sdk::sha256_hex(hash_a + "  a.txt\n" + hash_b + "  meshes/b.glb\n");
  const std::string aggregate = compute_assets_sha256(files);
  check(aggregate == expected_aggregate, "aggregate assets sha");

  Json manifest = Json::object();
  manifest["schema_version"] = 1;
  manifest["algorithm"] = "sha256";
  manifest["model_code"] = "S1";
  manifest["variant"] = "dual_7x7";
  manifest["assets_sha256"] = aggregate;
  Json files_json = Json::object();
  files_json["a.txt"] = hash_a;
  files_json["meshes/b.glb"] = hash_b;
  manifest["files"] = files_json;
  const std::string raw = manifest.dump();
  const std::string manifest_sha = shidou::sdk::sha256_hex(raw);
  const shidou::sdk::AssetManifest parsed = parse_manifest(raw, aggregate);
  check(parsed.assets_sha256 == aggregate, "manifest aggregate");
  check(parsed.model_code == "S1", "manifest model code");
  check(parsed.variant == "dual_7x7", "manifest variant");
  check(parsed.files.size() == 2, "manifest files");
  check(parsed.manifest_sha256 == manifest_sha, "manifest raw hash");

  check_throws<AssetError>([&] { parse_manifest(raw, std::string(64, '0')); },
                           "manifest header mismatch");
  Json bad_schema = manifest;
  bad_schema["schema_version"] = 2;
  check_throws<AssetError>([&] { parse_manifest(bad_schema.dump(), ""); },
                           "manifest schema version rejected");
  Json bad_algorithm = manifest;
  bad_algorithm["algorithm"] = "sha1";
  check_throws<AssetError>([&] { parse_manifest(bad_algorithm.dump(), ""); },
                           "manifest algorithm rejected");
  Json bad_aggregate = manifest;
  bad_aggregate["assets_sha256"] = std::string(64, '0');
  check_throws<AssetError>([&] { parse_manifest(bad_aggregate.dump(), ""); },
                           "manifest aggregate mismatch rejected");
  Json unsafe_files = Json::object();
  unsafe_files["../evil"] = hash_a;
  Json unsafe = manifest;
  unsafe["files"] = unsafe_files;
  check_throws<AssetError>([&] { parse_manifest(unsafe.dump(), ""); },
                           "manifest unsafe path rejected");
}

void test_robot_facade_types() {
  shidou::sdk::Pose pose{0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 1.0};
  shidou::v1::Pose proto = pose.to_proto();
  check(proto.position.has_value() && std::abs(proto.position->x - 0.1) < 1e-12, "pose proto x");
  check(proto.orientation.has_value() && std::abs(proto.orientation->w - 1.0) < 1e-12,
        "pose proto w");

  Json payload = Json::object();
  payload["action_id"] = "act-7";
  payload["message"] = "accepted";
  shidou::sdk::CommandResult ok_res = shidou::sdk::CommandResult::from_payload(payload);
  check(ok_res.ok && static_cast<bool>(ok_res), "command result ok bool");
  check(ok_res.code == 0, "command result ok code");
  check(ok_res.action_id == "act-7", "command result action_id");
  check(ok_res.message == "accepted", "command result message");

  StatusError status(2002, "RPC_ERR_LEASE_REQUIRED", "lease required", false, 0, "",
                     Json::object(), "shidou/rpc/motion/enable");
  shidou::sdk::CommandResult err_res = shidou::sdk::CommandResult::from_error(status);
  check(!err_res.ok && !static_cast<bool>(err_res), "command result err bool");
  check(err_res.code == 2002, "command result err code");
  check(!err_res.message.empty(), "command result err message");

  shidou::sdk::RobotOptions opts;
  check(opts.throw_on_error, "robot options throw_on_error default");
  check(opts.lease_ttl_ms == 3000, "robot options lease_ttl_ms default");
  check(opts.default_mode == "CSP", "robot options default_mode default");

  shidou::sdk::RobotOptions built = shidou::sdk::make_robot_options(
      shidou::sdk::RobotOptions{},
      shidou::sdk::opt::host("gateway.local"),
      shidou::sdk::opt::port(7555),
      shidou::sdk::opt::timeout_s(2.5),
      shidou::sdk::opt::lease_ttl_ms(1500),
      shidou::sdk::opt::throw_on_error(false),
      shidou::sdk::opt::cert_path("/tmp/gw.pem"));
  check(built.connect.host == "gateway.local", "variadic opt host");
  check(built.connect.port == 7555, "variadic opt port");
  check(std::abs(built.connect.timeout_s - 2.5) < 1e-12, "variadic opt timeout_s");
  check(built.lease_ttl_ms == 1500, "variadic opt lease_ttl_ms");
  check(!built.throw_on_error, "variadic opt throw_on_error");
  check(built.connect.cert_path.has_value() && *built.connect.cert_path == "/tmp/gw.pem",
        "variadic opt cert_path");

  shidou::sdk::GroupStatus gs;
  gs.group = "right_arm";
  gs.state = "HOLD";
  gs.active_mode = "MIT";
  gs.enabled = true;
  check(gs.group == "right_arm" && gs.enabled && !gs.faulted, "group status defaults");

  shidou::sdk::ModeSwitchOptions mopts;
  check(std::abs(mopts.kd - 2.5) < 1e-12, "mode switch options default kd");
  check(std::abs(mopts.damping_scale - 1.0) < 1e-12, "mode switch options default damping_scale");

  check(shidou::sdk::system_health_name(shidou::v1::SystemHealth::SYSTEM_HEALTH_READY) == "READY",
        "system_health_name ready");
  check(shidou::sdk::system_mode_name(shidou::v1::SystemMode::SYSTEM_MODE_OPERATIONAL) ==
            "OPERATIONAL",
        "system_mode_name operational");
  check(shidou::sdk::group_state_name(shidou::v1::GroupState::GROUP_STATE_HOLD) == "HOLD",
        "group_state_name hold");
  check(shidou::sdk::control_mode_name(shidou::v1::ControlMode::CONTROL_MODE_MIT) == "MIT",
        "control_mode_name mit");
}

void test_stage1_stage2_apis() {
  shidou::sdk::LoopPacer pacer(200.0);
  check(std::abs(pacer.period_s() - 0.005) < 1e-6, "pacer period");
  pacer.init_period();
  check(pacer.wait_period() == 0.0, "pacer on-time wait");
  std::this_thread::sleep_for(std::chrono::milliseconds(12));
  check(pacer.wait_period() > 0.0, "pacer reports overrun");
  check(pacer.iterations() == 2U, "pacer iterations");
  check(pacer.overruns() == 1U, "pacer overruns");
  check(pacer.last_work_s() > 0.0 && pacer.max_work_s() >= pacer.last_work_s(), "pacer work stats");
  pacer.reset();
  check(pacer.iterations() == 0U && pacer.overruns() == 0U && pacer.max_work_s() == 0.0,
        "pacer reset");

  check(shidou::sdk::mapping::group_mask_from_name("dual_arm") == 3U, "dual_arm mask");
  check(shidou::sdk::mapping::group_name_from_mask(3U) == "dual_arm", "dual_arm name");
  const auto names = shidou::sdk::mapping::group_names_from_mask(3U);
  check(names.size() == 2 && names[0] == "left_arm" && names[1] == "right_arm",
        "dual_arm expands to left+right");
  check(shidou::sdk::mapping::joint_names_for_group("dual_arm").size() == 14U,
        "dual_arm has 14 joints");

  const Json pose_json = Json::parse(
      R"({"pose":{"position":{"x":0.25,"y":-0.1,"z":0.5},"orientation":{"x":0,"y":0,"z":0.707,"w":0.707}}})");
  const shidou::sdk::Pose pose = shidou::sdk::Pose::from_json(pose_json);
  check(std::abs(pose.x - 0.25) < 1e-9, "pose from json x");
  check(std::abs(pose.y + 0.1) < 1e-9, "pose from json y");
  check(std::abs(pose.z - 0.5) < 1e-9, "pose from json z");
  check(std::abs(pose.qw - 0.707) < 1e-9, "pose from json qw");

  const auto ropts = shidou::sdk::make_robot_options(
      shidou::sdk::RobotOptions{}, shidou::sdk::opt::enable_state_cache(true));
  check(ropts.enable_state_cache, "opt enable_state_cache");

  shidou::sdk::JointMoveOptions jopts;
  check(!jopts.wait && !jopts.nowait && jopts.wait_timeout_s == 30.0, "joint move defaults");
  shidou::sdk::IkSolution ik;
  ik.ok = true;
  ik.positions = {0.1, 0.2};
  check(ik.ok && ik.positions.size() == 2, "ik solution fields");

  shidou::sdk::RobotClient::GroupCapability left_cap;
  left_cap.group_bit = shidou::sdk::kGroupLeftArm;
  left_cap.group_name = "left_arm";
  left_cap.default_mode = "MIT";
  left_cap.supported_modes = {"MIT", "CSP", "DAMPING"};
  left_cap.bumpless_modes = {"MIT", "DAMPING"};
  left_cap.has_brake = true;
  left_cap.joints.resize(7);
  shidou::sdk::RobotClient::GroupCapability right_cap;
  right_cap.group_bit = shidou::sdk::kGroupRightArm;
  right_cap.group_name = "right_arm";
  right_cap.default_mode = "CSP";
  right_cap.supported_modes = {"CSP", "MIT"};
  right_cap.bumpless_modes = {"MIT"};
  right_cap.has_brake = false;
  right_cap.joints.resize(7);
  shidou::sdk::RobotClient::Capabilities dual_caps;
  dual_caps.groups = {left_cap, right_cap};
  const auto synth = dual_caps.group("dual_arm");
  check(synth.has_value(), "dual_arm synthesized");
  check(synth->group_bit == shidou::sdk::kGroupDualArm, "dual_arm group_bit");
  check(synth->default_mode == "MIT", "dual_arm default_mode");
  check(synth->supported_modes.size() == 2U, "dual_arm mode intersection");
  check(synth->bumpless_modes.size() == 1U && synth->bumpless_modes[0] == "MIT",
        "dual_arm bumpless intersection");
  check(!synth->has_brake, "dual_arm has_brake AND semantics");
  check(synth->joints.size() == 14U, "dual_arm 14 joints");

  shidou::sdk::RobotClient::Capabilities one_arm_caps;
  one_arm_caps.groups = {left_cap};
  check(!one_arm_caps.group("dual_arm").has_value(), "dual_arm missing one arm returns nullopt");
}

}  // namespace

int main() {
  try {
    test_json();
    test_errors();
    test_tls_helpers();
    test_mapping();
    test_asset_helpers();
    test_robot_facade_types();
    test_stage1_stage2_apis();
    check(std::string(shidou::v1::kSchemaHash).size() == 64, "spec schema hash available");
    check(shidou::v1::kProtocolMajor == 4U, "spec protocol major available");
    std::cout << "shidou_sdk_cpp_tests: " << g_checks << " checks passed\n";
    return 0;
  } catch (const std::exception& exc) {
    std::cerr << "shidou_sdk_cpp_tests failed: " << exc.what() << "\n";
    return 1;
  }
}
