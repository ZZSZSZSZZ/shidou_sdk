#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "shidou_bridge/bridge.hpp"
#include "shidou_bridge/codec.hpp"
#include "shidou_bridge/config.hpp"
#include "shidou_bridge/sim_loopback.hpp"
#include "shidou_bridge/sn.hpp"

namespace {

using shidou::bridge::ActionEventKind;
using shidou::bridge::ActionUpdate;
using shidou::bridge::AdapterError;
using shidou::bridge::BridgeConfig;
using shidou::bridge::ConfigError;
using shidou::bridge::JointStateSnapshot;
using shidou::bridge::OdomSnapshot;
using shidou::bridge::SnError;
using shidou::bridge::SystemStateSnapshot;
using shidou::bridge::codec::Style;
using shidou::sdk::Json;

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

std::string temp_file(const std::string& name, const std::string& content) {
  const std::filesystem::path path =
      std::filesystem::temp_directory_path() / ("shidou_bridge_test_" + name);
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  out << content;
  out.close();
  return path.string();
}

BridgeConfig parse(std::vector<std::string> args, bool* help = nullptr) {
  std::vector<std::vector<char>> storage;
  storage.reserve(args.size());
  for (const std::string& arg : args) {
    storage.emplace_back(arg.begin(), arg.end());
    storage.back().push_back('\0');
  }
  std::vector<char*> pointers;
  pointers.reserve(storage.size());
  for (auto& item : storage) {
    pointers.push_back(item.data());
  }
  return shidou::bridge::parse_command_line(static_cast<int>(pointers.size()), pointers.data(),
                                           help);
}

void test_sn_validation() {
  check(shidou::bridge::is_valid_sn("SD-S1A-2612-00425"), "spec example serial is valid");
  check(shidou::bridge::is_valid_sn("SD-S1A-2612-00436"), "second serial is valid");
  check(!shidou::bridge::is_valid_sn("SD-S1A-2612-00425 "), "trailing space is invalid");
  check(!shidou::bridge::is_valid_sn("sd-s1a-2612-00425"), "lower case is not canonical");
  check(!shidou::bridge::is_valid_sn("SD-S1A-2612-0042"), "short serial is invalid");
  check(!shidou::bridge::is_valid_sn("SD-S1A-2612-004256"), "long serial is invalid");
  check(!shidou::bridge::is_valid_sn("SD-S1I-2612-00425"), "letter I is forbidden");
  check(!shidou::bridge::is_valid_sn("SD-S1L-2612-00425"), "letter L is forbidden");
  check(!shidou::bridge::is_valid_sn("SD-S1O-2612-00425"), "letter O is forbidden");
  check(!shidou::bridge::is_valid_sn("SD-S1U-2612-00425"), "letter U is forbidden");
  check(!shidou::bridge::is_valid_sn("SD-S1A-2612-00426"), "wrong check digit is rejected");
  check(!shidou::bridge::is_valid_sn("XD-S1A-2612-00425"), "wrong prefix is rejected");
  check(!shidou::bridge::is_valid_sn(""), "empty serial is rejected");
  check(!shidou::bridge::is_valid_sn("SD-S1A-2612-0042A"), "check digit must match body");

  // Opaque SHIDOU-SN-v2 serial numbers (15 chars).
  check(shidou::bridge::is_valid_sn("SD-7K4M-9P2X-8C"), "v2 reference vector is valid");
  check(!shidou::bridge::is_valid_sn("SD-7K4M-9P2X-8D"), "v2 wrong check digit rejected");
  check(!shidou::bridge::is_valid_sn("sd-7k4m-9p2x-8c"), "v2 lowercase is not canonical");
  check(!shidou::bridge::is_valid_sn("SD-7I4M-9P2X-8C"), "v2 forbids letter I");
  check(!shidou::bridge::is_valid_sn("SD-7K4M-9O2X-8C"), "v2 forbids letter O");
  check(!shidou::bridge::is_valid_sn("SD-7K4M-9L2X-8C"), "v2 forbids letter L");
  check(!shidou::bridge::is_valid_sn("SD-7K4M-9U2X-8C"), "v2 forbids letter U");
  check(!shidou::bridge::is_valid_sn("XX-7K4M-9P2X-8C"), "v2 wrong prefix rejected");
}

void test_sn_normalization_and_namespaces() {
  check(shidou::bridge::normalize_sn("SD-S1A-2612-00425") == "SD-S1A-2612-00425",
        "canonical passes through");
  check(shidou::bridge::normalize_sn("  sd-s1a-2612-00425\n") == "SD-S1A-2612-00425",
        "case and whitespace normalized");
  check(shidou::bridge::normalize_sn("S1A261200425") == "SD-S1A-2612-00425",
        "compact serial expanded");
  check(shidou::bridge::normalize_sn("s1a-2612-00425") == "SD-S1A-2612-00425",
        "partial dashed serial expanded");
  check(shidou::bridge::normalize_sn("SD-S1A-2612-00436") == "SD-S1A-2612-00436",
        "second serial normalized");
  check(shidou::bridge::normalize_sn("SD-7K4M-9P2X-8C") == "SD-7K4M-9P2X-8C",
        "v2 canonical passes through");
  check(shidou::bridge::normalize_sn("  sd-7k4m-9p2x-8c\n") == "SD-7K4M-9P2X-8C",
        "v2 case and whitespace normalized");
  check(shidou::bridge::normalize_sn("7k4m9p2x8c") == "SD-7K4M-9P2X-8C",
        "v2 compact form expanded");
  check(shidou::bridge::normalize_sn("sd7k4m9p2x8c") == "SD-7K4M-9P2X-8C",
        "v2 compact form with SD prefix expanded");
  check(shidou::bridge::sn_to_snake("SD-7K4M-9P2X-8C") == "sd_7k4m_9p2x_8c",
        "v2 snake case");
  check(shidou::bridge::ros2_namespace("SD-7K4M-9P2X-8C") == "/sd_7k4m_9p2x_8c",
        "v2 ros2 namespace prefix");
  check_throws<SnError>([] { shidou::bridge::normalize_sn("SD-7K4M-9P2X-8D"); },
                        "v2 bad checksum raises SnError");
  check_throws<SnError>([] { shidou::bridge::normalize_sn("SD-S1A-2612-00426"); },
                        "bad checksum raises SnError");
  check_throws<SnError>([] { shidou::bridge::normalize_sn(""); }, "empty raises SnError");
  check_throws<SnError>([] { shidou::bridge::normalize_sn("SD-S1A-2612-0042"); },
                        "short raises SnError");
  check(shidou::bridge::is_valid_sn("SD-0261-2000-0H"), "dashed v2 side of ambiguous compact");
  check(shidou::bridge::is_valid_sn("SD-SD0-2612-0000H"), "dashed v1 side of ambiguous compact");
  check_throws<SnError>([] { shidou::bridge::normalize_sn("SD026120000H"); },
                        "ambiguous 12-char compact SN is rejected");

  check(shidou::bridge::sn_to_snake("SD-S1A-2612-00425") == "sd_s1a_2612_00425", "snake case");
  check(shidou::bridge::ros2_namespace("SD-S1A-2612-00425") == "/sd_s1a_2612_00425",
        "ros2 namespace prefix");
  check(shidou::bridge::default_zenoh_prefix("SD-S1A-2612-00425") == "sd_s1a_2612_00425",
        "zenoh default prefix");
  check(shidou::bridge::normalize_zenoh_prefix("/fleet/sd_s1a_2612_00425/") ==
            "fleet/sd_s1a_2612_00425",
        "zenoh prefix trims slashes");
  check(shidou::bridge::normalize_zenoh_prefix(" sd_s1a_2612_00425 ") == "sd_s1a_2612_00425",
        "zenoh prefix trims whitespace");
  check_throws<SnError>([] { shidou::bridge::normalize_zenoh_prefix("fleet/*/x"); },
                        "zenoh wildcard rejected");
  check_throws<SnError>([] { shidou::bridge::normalize_zenoh_prefix(""); },
                        "empty zenoh prefix rejected");
  check_throws<SnError>([] { shidou::bridge::normalize_zenoh_prefix("a//b"); },
                        "empty zenoh segment rejected");
}

void test_default_config() {
  const BridgeConfig config = shidou::bridge::default_config();
  check(config.backend == "sim", "default backend sim");
  check(config.adapter == "all", "default adapter all");
  check(config.sn.empty(), "default sn empty");
  check(config.host == "127.0.0.1", "default host");
  check(config.port == 7443, "default tls port");
  check(config.https_port == 8443, "default https port");
  check(config.sim_transport, "default sim transport enabled");
  check(config.cmd_vel_deadman_ms == 250, "default deadman");
  check(config.lidar_rate_hz == 5.0, "default lidar rate");
  check(config.lease_ttl_ms == 1000, "default lease ttl");
  check(!config.run_duration_ms.has_value(), "default no run duration");
  shidou::bridge::validate_config(config);
  check(g_checks > 0, "checks ran");
}

void test_cli_overrides() {
  const BridgeConfig config = parse({"shidou_bridge", "--sn", "sd-s1a-2612-00425", "--host=203.0.113.7",
                                     "--port", "8443", "--https-port=9443", "--cert-path",
                                     "/tmp/cert.der", "--cert-fingerprint", "AB:CD",
                                     "--cache-dir", "/tmp/shidou_cache", "--sync-assets",
                                     "--urdf-out", "/tmp/shidou.urdf",
                                     "--srdf-out", "/tmp/shidou.srdf",
                                     "--trajectory-rate-hz", "100",
                                     "--default-mode", "mit",
                                     "--adapter", "ros2", "--lidar-rate-hz", "10",
                                     "--cmd-vel-deadman-ms=500", "--duration-ms", "1500",
                                     "--zenoh-prefix", "fleet/robotA", "--verbose",
                                     "--ros-args", "-r", "__ns:=/demo"});
  check(config.sn == "SD-S1A-2612-00425", "cli normalizes sn");
  check(config.host == "203.0.113.7", "cli host equals form");
  check(config.port == 8443, "cli port");
  check(config.https_port == 9443, "cli https port");
  check(config.cert_path == "/tmp/cert.der", "cli cert path");
  check(config.cert_fingerprint == "AB:CD", "cli fingerprint");
  check(config.cache_dir == "/tmp/shidou_cache", "cli cache dir");
  check(config.sync_assets, "cli sync assets");
  check(config.urdf_output_path == "/tmp/shidou.urdf", "cli urdf out");
  check(config.srdf_output_path == "/tmp/shidou.srdf", "cli srdf out");
  check(config.trajectory_rate_hz == 100.0, "cli trajectory rate");
  check(config.default_mode == "MIT", "cli default mode uppercased");
  check(config.ros_args.size() == 3 && config.ros_args[0] == "--ros-args" &&
            config.ros_args[2] == "__ns:=/demo",
        "cli captures ros-args verbatim");
  check(config.adapter == "ros2", "cli adapter");
  check(config.lidar_rate_hz == 10.0, "cli lidar rate");
  check(config.cmd_vel_deadman_ms == 500, "cli deadman");
  check(config.run_duration_ms.has_value() && *config.run_duration_ms == 1500, "cli duration");
  check(config.zenoh_prefix == "fleet/robotA", "cli zenoh prefix");
  check(config.verbose, "cli verbose");
  shidou::bridge::validate_config(config);

  check_throws<ConfigError>([] { parse({"shidou_bridge", "--trajectory-rate-hz", "0"}); },
                            "zero trajectory rate rejected");
  check_throws<ConfigError>([] { parse({"shidou_bridge", "--trajectory-rate-hz", "500"}); },
                            "excessive trajectory rate rejected");
  check_throws<ConfigError>([] { parse({"shidou_bridge", "--default-mode", "INVALID"}); },
                            "unknown default mode rejected");

  bool help = false;
  parse({"shidou_bridge", "--help"}, &help);
  check(help, "help flag detected");

  check_throws<ConfigError>([] { parse({"shidou_bridge", "--unknown"}); }, "unknown flag rejected");
  check_throws<ConfigError>([] { parse({"shidou_bridge", "--port", "not-a-port"}); },
                            "bad port rejected");
  check_throws<ConfigError>([] { parse({"shidou_bridge", "--port"}); }, "missing value rejected");
  check_throws<ConfigError>(
      [] { parse({"shidou_bridge", "--sn", "SD-S1A-2612-00426"}); }, "invalid sn rejected");
  check_throws<ConfigError>([] { parse({"shidou_bridge", "--adapter", "bogus"}); },
                            "unknown adapter rejected");
  check_throws<ConfigError>([] { parse({"shidou_bridge", "--lidar-rate-hz", "-1"}); },
                            "negative rate rejected");
  BridgeConfig bad_backend = shidou::bridge::default_config();
  bad_backend.backend = "bogus";
  check_throws<ConfigError>([&] { shidou::bridge::validate_config(bad_backend); },
                            "unknown backend rejected");

  BridgeConfig real_ros2 = shidou::bridge::default_config();
  real_ros2.backend = "ros2";
  check_throws<ConfigError>([&] { shidou::bridge::validate_config(real_ros2); },
                            "ros2 backend requires ros2 adapter");
  real_ros2.adapter = "ros2";
  shidou::bridge::validate_config(real_ros2);
  real_ros2.adapter = "zenoh_ext";
  check_throws<ConfigError>([&] { shidou::bridge::validate_config(real_ros2); },
                            "ros2 backend rejects zenoh_ext adapter");
  BridgeConfig real_zenoh = shidou::bridge::default_config();
  real_zenoh.backend = "zenoh_ext";
  real_zenoh.adapter = "zenoh_ext";
  shidou::bridge::validate_config(real_zenoh);
  real_zenoh.adapter = "all";
  check_throws<ConfigError>([&] { shidou::bridge::validate_config(real_zenoh); },
                            "zenoh_ext backend rejects all adapters");
}

void test_adapter_factory() {
  auto ros2 = shidou::bridge::create_adapter("ros2");
  check(ros2 != nullptr, "ros2 adapter created");
  check(ros2->name() == "ros2", "ros2 adapter name");
  check(ros2->transport_kind() == "sim", "ros2 adapter transport kind");
  check(ros2->namespace_prefix().empty(), "ros2 prefix empty before init");
  check(ros2->sim_port() == 0, "ros2 sim port zero before init");
  auto zenoh = shidou::bridge::create_adapter("zenoh_ext");
  check(zenoh != nullptr, "zenoh adapter created");
  check(zenoh->name() == "zenoh_ext", "zenoh adapter name");
  check(zenoh->transport_kind() == "sim", "zenoh adapter transport kind");
  check(zenoh->namespace_prefix().empty(), "zenoh prefix empty before init");
  check_throws<shidou::bridge::BridgeError>([] { shidou::bridge::create_adapter("bogus"); },
                                           "unknown adapter rejected by factory");
}

void test_config_file_and_precedence() {
  const std::string path = temp_file(
      "config.json",
      "{\n"
      "  \"sn\": \"SD-S1A-2612-00436\",\n"
      "  \"host\": \"198.51.100.10\",\n"
      "  \"port\": 8443,\n"
      "  \"cert_path\": \"/tmp/gw.der\",\n"
      "  \"adapter\": \"zenoh_ext\",\n"
      "  \"lidar_rate_hz\": 2.5,\n"
      "  \"cmd_vel_deadman_ms\": 400,\n"
      "  \"lease_ttl_ms\": 1500,\n"
      "  \"zenoh_prefix\": \"fleet/line2\",\n"
      "  \"sim_transport\": false,\n"
      "  \"verbose\": true\n"
      "}\n");
  const BridgeConfig config = shidou::bridge::load_config_file(path);
  check(config.sn == "SD-S1A-2612-00436", "file sn");
  check(config.host == "198.51.100.10", "file host");
  check(config.port == 8443, "file port");
  check(config.cert_path == "/tmp/gw.der", "file cert path");
  check(config.adapter == "zenoh_ext", "file adapter");
  check(config.lidar_rate_hz == 2.5, "file lidar rate");
  check(config.cmd_vel_deadman_ms == 400, "file deadman");
  check(config.lease_ttl_ms == 1500, "file lease ttl");
  check(config.zenoh_prefix == "fleet/line2", "file zenoh prefix");
  check(!config.sim_transport, "file sim transport");
  check(config.verbose, "file verbose");
  check(config.config_path == path, "config path recorded");

  const std::string bad_path = temp_file("bad_config.json", "{\"unknown_key\": 1}\n");
  check_throws<ConfigError>([&] { shidou::bridge::load_config_file(bad_path); },
                            "unknown config key rejected");
  const std::string wrong_type = temp_file("wrong_type.json", "{\"port\": \"7443\"}\n");
  check_throws<ConfigError>([&] { shidou::bridge::load_config_file(wrong_type); },
                            "wrong config type rejected");
  check_throws<ConfigError>([] { shidou::bridge::load_config_file("does_not_exist_12345.json"); },
                            "missing config rejected");

  const std::string merged_path =
      temp_file("merge.json", "{\"host\": \"203.0.113.1\", \"port\": 8555}\n");
  const BridgeConfig merged =
      parse({"shidou_bridge", "--config", merged_path, "--port", "8666", "--host=203.0.113.2"});
  check(merged.host == "203.0.113.2", "cli overrides file host");
  check(merged.port == 8666, "cli overrides file port");
  check(merged.adapter == "all", "file default preserved");
}

bool near(double a, double b, double eps = 1e-9) { return std::fabs(a - b) <= eps; }

void test_codec_telemetry() {
  check(shidou::bridge::codec::system_mode_name(shidou::v1::SystemMode::SYSTEM_MODE_INIT) == "INIT",
        "system mode INIT");
  check(shidou::bridge::codec::system_mode_name(shidou::v1::SystemMode::SYSTEM_MODE_OPERATIONAL) ==
            "OPERATIONAL",
        "system mode OPERATIONAL");
  check(shidou::bridge::codec::system_mode_name(shidou::v1::SystemMode::SYSTEM_MODE_ESTOP) ==
            "ESTOP",
        "system mode ESTOP");
  check(shidou::bridge::codec::system_health_name(shidou::v1::SystemHealth::SYSTEM_HEALTH_READY) ==
            "READY",
        "system health READY");
  check(shidou::bridge::codec::system_health_name(shidou::v1::SystemHealth::SYSTEM_HEALTH_ACTIVE) ==
            "ACTIVE",
        "system health ACTIVE");
  check(shidou::bridge::codec::system_health_name(shidou::v1::SystemHealth::SYSTEM_HEALTH_ESTOP) ==
            "ESTOP",
        "system health ESTOP");

  JointStateSnapshot joint;
  joint.stamp_ns = 1500000007ULL;
  joint.names = {"left_arm_joint_1", "left_arm_joint_2"};
  joint.positions = {0.1, -0.2};
  joint.velocities = {0.01, 0.0};
  joint.efforts = {0.5, -0.25};

  const Json ros_joint = shidou::bridge::codec::joint_state_payload(Style::Ros2, joint, "sd-sn");
  check(ros_joint.at("header").at("stamp").at("sec").as_int64() == 1, "ros stamp sec");
  check(ros_joint.at("header").at("stamp").at("nanosec").as_int64() == 500000007, "ros stamp nanosec");
  check(ros_joint.at("header").at("frame_id").as_string() == "", "ros joint frame");
  check(ros_joint.at("name").size() == 2 && ros_joint.at("name").at(0).as_string() == "left_arm_joint_1",
        "ros joint names");
  check(near(ros_joint.at("position").at(1).as_double(), -0.2), "ros joint positions");
  check(near(ros_joint.at("velocity").at(0).as_double(), 0.01), "ros joint velocities");
  check(near(ros_joint.at("effort").at(1).as_double(), -0.25), "ros joint efforts");

  const Json zen_joint = shidou::bridge::codec::joint_state_payload(Style::ZenohExt, joint, "sd-sn");
  check(zen_joint.at("sn").as_string() == "sd-sn", "zenoh joint sn");
  check(zen_joint.at("stamp_ns").as_uint64() == 1500000007ULL, "zenoh joint stamp");
  check(zen_joint.at("names").size() == 2, "zenoh joint names");
  check(near(zen_joint.at("positions").at(0).as_double(), 0.1), "zenoh joint positions");
  check(near(zen_joint.at("efforts").at(0).as_double(), 0.5), "zenoh joint efforts");
  check(!zen_joint.contains("header"), "zenoh joint has no ros header");

  OdomSnapshot odom;
  odom.stamp_ns = 2500000000ULL;
  odom.frame_id = "map";
  odom.child_frame_id = "base_link";
  odom.px = 1.5;
  odom.py = -0.5;
  odom.qz = 0.7071067811865476;
  odom.qw = 0.7071067811865476;
  odom.linear_x = 0.25;
  odom.angular_z = 0.1;
  const Json ros_odom = shidou::bridge::codec::odom_payload(Style::Ros2, odom, "sd-sn");
  check(ros_odom.at("header").at("frame_id").as_string() == "map", "ros odom frame");
  check(ros_odom.at("child_frame_id").as_string() == "base_link", "ros odom child frame");
  check(near(ros_odom.at("pose").at("pose").at("position").at("x").as_double(), 1.5),
        "ros odom position");
  check(near(ros_odom.at("pose").at("pose").at("orientation").at("w").as_double(), 0.7071067811865476),
        "ros odom orientation");
  check(ros_odom.at("pose").at("covariance").size() == 36, "ros odom pose covariance");
  check(ros_odom.at("twist").at("covariance").size() == 36, "ros odom twist covariance");
  check(near(ros_odom.at("twist").at("twist").at("linear").at("x").as_double(), 0.25),
        "ros odom linear x");
  check(near(ros_odom.at("twist").at("twist").at("angular").at("z").as_double(), 0.1),
        "ros odom angular z");

  const Json zen_odom = shidou::bridge::codec::odom_payload(Style::ZenohExt, odom, "sd-sn");
  check(zen_odom.at("sn").as_string() == "sd-sn", "zenoh odom sn");
  check(zen_odom.at("frame_id").as_string() == "map", "zenoh odom frame");
  check(near(zen_odom.at("pose").at("position").at("y").as_double(), -0.5), "zenoh odom y");
  check(near(zen_odom.at("twist").at("linear").at("x").as_double(), 0.25), "zenoh odom twist");

  const Json ros_tf = shidou::bridge::codec::tf_payload(Style::Ros2, odom, "sd-sn");
  check(ros_tf.at("transforms").size() == 1, "ros tf transforms");
  const Json& transform = ros_tf.at("transforms").at(0);
  check(transform.at("header").at("frame_id").as_string() == "map", "ros tf header frame");
  check(transform.at("child_frame_id").as_string() == "base_link", "ros tf child frame");
  check(near(transform.at("transform").at("translation").at("x").as_double(), 1.5),
        "ros tf translation");
  check(near(transform.at("transform").at("rotation").at("w").as_double(), 0.7071067811865476),
        "ros tf rotation");

  const Json zen_tf = shidou::bridge::codec::tf_payload(Style::ZenohExt, odom, "sd-sn");
  check(zen_tf.at("transform").at("translation").at("x").as_double() == 1.5, "zenoh tf translation");
  check(zen_tf.at("frame_id").as_string() == "map", "zenoh tf frame");

  const Json raw_lidar = Json::parse(
      R"({"frame":7,"frame_id":"lidar_link","stamp_mono_ns":123456789,"source_points":2,"points":[[1.0,2.0,3.0],[4.0,5.0,6.0]],"ts_mono_ns":123456789})");
  const Json ros_lidar = shidou::bridge::codec::lidar_payload(Style::Ros2, raw_lidar, "sd-sn");
  check(ros_lidar.at("header").at("frame_id").as_string() == "lidar_link", "ros lidar frame");
  check(ros_lidar.at("header").at("stamp").at("nanosec").as_int64() == 123456789, "ros lidar stamp");
  check(ros_lidar.at("point_count").as_int64() == 2, "ros lidar point count");
  check(ros_lidar.at("points").size() == 2 && near(ros_lidar.at("points").at(1).at(2).as_double(), 6.0),
        "ros lidar points");
  check(ros_lidar.at("fields").size() == 3, "ros lidar fields");
  check(ros_lidar.at("point_step").as_int64() == 12 && ros_lidar.at("row_step").as_int64() == 24,
        "ros lidar steps");
  check(ros_lidar.at("width").as_int64() == 2, "ros lidar width");
  const Json zen_lidar = shidou::bridge::codec::lidar_payload(Style::ZenohExt, raw_lidar, "sd-sn");
  check(zen_lidar.at("sn").as_string() == "sd-sn", "zenoh lidar sn");
  check(zen_lidar.at("stamp_ns").as_uint64() == 123456789ULL, "zenoh lidar stamp");
  check(zen_lidar.at("frame_id").as_string() == "lidar_link", "zenoh lidar frame");
  check(zen_lidar.at("point_count").as_int64() == 2, "zenoh lidar point count");
  check(zen_lidar.at("source_points").as_int64() == 2, "zenoh lidar source points");
  check(zen_lidar.at("points").size() == 2, "zenoh lidar points");
  const Json empty_lidar = shidou::bridge::codec::lidar_payload(Style::Ros2, Json::object(), "sd-sn");
  check(empty_lidar.at("point_count").as_int64() == 0, "lidar missing points tolerated");
  check(empty_lidar.at("header").at("frame_id").as_string() == "lidar_link",
        "lidar default frame id");

  SystemStateSnapshot system;
  system.stamp_ns = 42;
  system.sn = "SD-S1A-2612-00425";
  system.hardware_sku = "S1_SIM";
  system.system_mode = "INIT";
  system.system_health = "READY";
  system.estop_latched = false;
  system.joint_count = 19;
  system.group_count = 5;
  system.fault_count = 0;
  const Json ros_system = shidou::bridge::codec::system_state_payload(Style::Ros2, system);
  check(ros_system.at("sn").as_string() == "SD-S1A-2612-00425", "ros system sn");
  check(ros_system.at("hardware_sku").as_string() == "S1_SIM", "ros system sku");
  check(ros_system.at("system_mode").as_string() == "INIT", "ros system mode");
  check(ros_system.at("system_health").as_string() == "READY", "ros system health");
  check(ros_system.at("joint_count").as_int64() == 19, "ros system joint count");
  check(ros_system.at("group_count").as_int64() == 5, "ros system group count");
  check(ros_system.at("header").at("stamp").at("nanosec").as_int64() == 42, "ros system stamp");
  const Json zen_system = shidou::bridge::codec::system_state_payload(Style::ZenohExt, system);
  check(zen_system.at("stamp_ns").as_int64() == 42, "zenoh system stamp");
  check(!zen_system.contains("header"), "zenoh system no header");

  ActionUpdate update;
  update.kind = ActionEventKind::Feedback;
  update.goal_id = "g-1";
  update.action_id = "act-9";
  update.status = "RUNNING";
  update.progress_pct = 40.0;
  update.detail = "moving";
  const Json ros_feedback = shidou::bridge::codec::action_payload(Style::Ros2, update, "sd-sn");
  check(ros_feedback.at("goal_id").as_string() == "g-1", "ros action goal id");
  check(ros_feedback.at("action_id").as_string() == "act-9", "ros action id");
  check(ros_feedback.at("status").as_string() == "RUNNING", "ros action status");
  check(near(ros_feedback.at("progress_pct").as_double(), 40.0), "ros action progress");
  check(ros_feedback.at("detail").as_string() == "moving", "ros action detail");
  check(ros_feedback.at("header").at("stamp").is_object(), "ros action header");
  const Json zen_feedback = shidou::bridge::codec::action_payload(Style::ZenohExt, update, "sd-sn");
  check(zen_feedback.at("sn").as_string() == "sd-sn", "zenoh action sn");
  check(zen_feedback.at("stamp_ns").is_number(), "zenoh action stamp");
  check(zen_feedback.at("goal_id").as_string() == "g-1", "zenoh action goal id");

  update.kind = ActionEventKind::Result;
  update.status = "SUCCEEDED";
  update.progress_pct = 100.0;
  update.result = Json::object();
  update.result["completed"] = true;
  const Json ros_result = shidou::bridge::codec::action_payload(Style::Ros2, update, "sd-sn");
  check(ros_result.at("result").at("completed").as_bool(), "ros result body");
  check(ros_result.at("status").as_string() == "SUCCEEDED", "ros result status");
  const Json zen_result = shidou::bridge::codec::action_payload(Style::ZenohExt, update, "sd-sn");
  check(zen_result.at("result").at("completed").as_bool(), "zenoh result body");
}

void test_codec_joint_target() {
  const Json ros_payload = Json::parse(
      R"({"header":{"stamp":{"sec":1,"nanosec":0},"frame_id":""},"name":["left_arm_joint_1","left_arm_joint_2"],"position":[0.25,-0.5],"velocity":[0.0,0.0],"effort":[0.0,0.0]})");
  const auto target =
      shidou::bridge::codec::parse_joint_target("left_arm", ros_payload, Style::Ros2);
  check(target.planning_group == "left_arm", "joint target group");
  check(target.joint_names.size() == 2 && target.joint_names[0] == "left_arm_joint_1",
        "joint target names");
  check(target.positions.size() == 2 && near(target.positions[1], -0.5), "joint target positions");
  check(target.max_vel.empty() && target.max_accel.empty(), "joint target optional limits empty");
  check(near(target.duration_sec, 0.0), "joint target default duration");

  const Json extended = Json::parse(
      R"({"names":["lift_joint"],"positions":[0.4],"max_vel":[0.2],"max_accel":[0.5],"duration_sec":1.5,"sequence":9})");
  const auto lift = shidou::bridge::codec::parse_joint_target("lift", extended, Style::ZenohExt);
  check(lift.joint_names.size() == 1 && lift.joint_names[0] == "lift_joint", "lift joint name");
  check(lift.max_vel.size() == 1 && near(lift.max_vel[0], 0.2), "joint max vel");
  check(lift.max_accel.size() == 1 && near(lift.max_accel[0], 0.5), "joint max accel");
  check(near(lift.duration_sec, 1.5), "joint duration");
  check(lift.sequence == 9, "joint explicit sequence");

  const auto dual = shidou::bridge::codec::parse_joint_target(
      "dual_arm",
      Json::parse(R"({"name":["left_arm_joint_1","right_arm_joint_1"],"position":[0.1,-0.1]})"),
      Style::Ros2);
  check(dual.planning_group == "dual_arm", "dual_arm joint target group");
  check(dual.joint_names.size() == 2 && dual.positions.size() == 2, "dual_arm joint target size");

  check_throws<AdapterError>(
      [] {
        shidou::bridge::codec::parse_joint_target(
            "left_arm", Json::parse(R"({"name":["a"],"position":[]})"), Style::Ros2);
      },
      "mismatched joint arrays rejected");
  check_throws<AdapterError>(
      [] {
        shidou::bridge::codec::parse_joint_target(
            "left_arm", Json::parse(R"({"position":[0.1]})"), Style::Ros2);
      },
      "missing joint names rejected");
  check_throws<AdapterError>(
      [] {
        shidou::bridge::codec::parse_joint_target(
            "left_arm", Json::parse(R"({"name":[],"position":[]})"), Style::Ros2);
      },
      "empty joint target rejected");
  check_throws<AdapterError>(
      [] {
        shidou::bridge::codec::parse_joint_target(
            "bogus", Json::parse(R"({"name":["a"],"position":[0.1]})"), Style::Ros2);
      },
      "unknown group rejected");
  check_throws<AdapterError>(
      [] {
        shidou::bridge::codec::parse_joint_target("left_arm", Json::parse(R"([1,2])"), Style::Ros2);
      },
      "non-object joint target rejected");

  try {
    shidou::bridge::codec::parse_joint_target(
        "left_arm", Json::parse(R"({"name":["a"],"position":[]})"), Style::Ros2);
    check(false, "expected AdapterError");
  } catch (const AdapterError& exc) {
    check(exc.code() == "invalid_payload", "joint length mismatch code");
  }
  try {
    shidou::bridge::codec::parse_joint_target(
        "bad_group", Json::parse(R"({"name":["a"],"position":[0.1]})"), Style::Ros2);
    check(false, "expected AdapterError");
  } catch (const AdapterError& exc) {
    check(exc.code() == "unknown_group", "unknown group code");
  }
}

void test_codec_cartesian_and_twist() {
  const Json payload = Json::parse(
      R"({"base_frame":"base_link","ee_frame":"left_ee","target_pose":{"position":{"x":0.4,"y":0.1,"z":0.5},"orientation":{"x":0.0,"y":0.0,"z":0.3826834323650898,"w":0.9238795325112867}},"velocity_scale":0.3})");
  const auto target =
      shidou::bridge::codec::parse_cartesian_target("left_arm", payload, Style::Ros2);
  check(target.planning_group == "left_arm", "cartesian group");
  check(target.base_frame == "base_link" && target.ee_frame == "left_ee", "cartesian frames");
  check(target.target_pose.has_value() && target.target_pose->position.has_value(), "cartesian pos");
  check(near(target.target_pose->position->x, 0.4), "cartesian x");
  check(near(target.target_pose->position->z, 0.5), "cartesian z");
  check(target.target_pose->orientation.has_value() &&
            near(target.target_pose->orientation->w, 0.9238795325112867),
        "cartesian orientation");
  check(near(target.velocity_scale, 0.3), "cartesian velocity scale");

  const Json minimal = Json::parse(R"({"pose":{"position":{"x":0.1,"y":0.0,"z":0.2}}})");
  const auto simple =
      shidou::bridge::codec::parse_cartesian_target("right_arm", minimal, Style::ZenohExt);
  check(simple.base_frame == "base_link" && simple.ee_frame == "ee_link", "cartesian defaults");
  check(simple.target_pose->orientation.has_value(), "cartesian default orientation");
  check(near(simple.target_pose->orientation->w, 1.0), "cartesian identity orientation");
  check(near(simple.velocity_scale, 0.5), "cartesian default velocity scale");
  check(!simple.feedforward_vel.has_value(), "cartesian no feedforward");

  const Json with_ff = Json::parse(
      R"({"target_pose":{"position":{"x":0.1,"y":0.0,"z":0.2}},"feedforward_vel":{"linear":{"x":0.05,"y":0.0,"z":0.0},"angular":{"x":0.0,"y":0.0,"z":0.1}}})");
  const auto ff = shidou::bridge::codec::parse_cartesian_target("left_arm", with_ff, Style::Ros2);
  check(ff.feedforward_vel.has_value() && ff.feedforward_vel->linear.has_value(), "feedforward");
  check(near(ff.feedforward_vel->linear->x, 0.05), "feedforward linear x");
  check(near(ff.feedforward_vel->angular->z, 0.1), "feedforward angular z");

  check_throws<AdapterError>(
      [] {
        shidou::bridge::codec::parse_cartesian_target(
            "left_arm", Json::parse(R"({"base_frame":"base_link"})"), Style::Ros2);
      },
      "cartesian missing pose rejected");
  check_throws<AdapterError>(
      [] {
        shidou::bridge::codec::parse_cartesian_target(
            "left_arm", Json::parse(R"({"target_pose":{"position":{"x":"a"}}})"), Style::Ros2);
      },
      "cartesian non-numeric position rejected");

  const auto stop = shidou::bridge::codec::parse_twist(Json::parse(R"({})"));
  check(near(stop.vx, 0.0) && near(stop.wz, 0.0), "empty twist is zero");
  const auto twist = shidou::bridge::codec::parse_twist(Json::parse(
      R"({"linear":{"x":0.35,"y":0.0,"z":0.0},"angular":{"x":0.0,"y":0.0,"z":-0.2}})"));
  check(near(twist.vx, 0.35) && near(twist.wz, -0.2), "twist vx wz");
  check_throws<AdapterError>(
      [] {
        shidou::bridge::codec::parse_twist(
            Json::parse(R"({"linear":{"x":0.1,"y":0.2,"z":0.0},"angular":{"x":0.0,"y":0.0,"z":0.0}})"));
      },
      "unsupported linear y rejected");
  check_throws<AdapterError>(
      [] {
        shidou::bridge::codec::parse_twist(
            Json::parse(R"({"linear":{"x":0.1,"y":0.0,"z":0.0},"angular":{"x":0.1,"y":0.0,"z":0.0}})"));
      },
      "unsupported angular x rejected");
  check_throws<AdapterError>([] { shidou::bridge::codec::parse_twist(Json::parse(R"("bad")")); },
                             "non-object twist rejected");
}

void test_codec_follow_goal() {
  const Json goal = Json::parse(
      R"({"planning_group":"left_arm","base_frame":"base_link","ee_frame":"left_ee","waypoints":[{"pose":{"position":{"x":0.2,"y":0.0,"z":0.3},"orientation":{"x":0.0,"y":0.0,"z":0.0,"w":1.0}},"blend_radius_m":0.02,"velocity_scale":0.4},{"pose":{"position":{"x":0.3,"y":0.1,"z":0.3}},"blend_radius_m":0.0,"velocity_scale":0.2}],"accel_scale":0.8,"jerk_scale":0.6,"check_env_collision":true})");
  const auto request = shidou::bridge::codec::parse_follow_goal(goal, Style::Ros2);
  check(request.planning_group == "left_arm", "goal group");
  check(request.base_frame == "base_link" && request.ee_frame == "left_ee", "goal frames");
  check(request.waypoints.size() == 2, "goal waypoints");
  check(request.waypoints[0].pose.has_value() &&
            near(request.waypoints[0].pose->position->x, 0.2),
        "goal waypoint pose");
  check(near(request.waypoints[0].blend_radius_m, 0.02), "goal blend radius");
  check(near(request.waypoints[0].velocity_scale, 0.4), "goal waypoint velocity scale");
  check(near(request.waypoints[1].pose->position->y, 0.1), "goal second waypoint");
  check(near(request.accel_scale, 0.8), "goal accel scale");
  check(near(request.jerk_scale, 0.6), "goal jerk scale");
  check(request.check_env_collision, "goal collision check");

  const Json shorthand = Json::parse(
      R"({"target_pose":{"position":{"x":0.5,"y":0.2,"z":0.4}},"velocity_scale":0.25})");
  const auto single = shidou::bridge::codec::parse_follow_goal(shorthand, Style::ZenohExt);
  check(single.planning_group == "left_arm", "goal default group");
  check(single.waypoints.size() == 1, "goal shorthand waypoint");
  check(single.waypoints[0].pose.has_value() &&
            near(single.waypoints[0].pose->position->x, 0.5),
        "goal shorthand pose");
  check(near(single.waypoints[0].velocity_scale, 0.25), "goal shorthand velocity scale");
  check(single.check_env_collision, "goal default collision check enabled");

  check_throws<AdapterError>(
      [] {
        shidou::bridge::codec::parse_follow_goal(
            Json::parse(R"({"planning_group":"left_arm"})"), Style::Ros2);
      },
      "goal without waypoints rejected");
  check_throws<AdapterError>(
      [] {
        shidou::bridge::codec::parse_follow_goal(
            Json::parse(R"({"waypoints":[{"pose":{"position":{"x":1.0,"y":0.0}}}]})"), Style::Ros2);
      },
      "goal waypoint missing z rejected");
  try {
    shidou::bridge::codec::parse_follow_goal(Json::parse(R"({"planning_group":"nope","target_pose":{"position":{"x":1,"y":0,"z":0}}})"),
                                             Style::Ros2);
    check(false, "expected AdapterError");
  } catch (const AdapterError& exc) {
    check(exc.code() == "unknown_group", "goal unknown group code");
  }
}

void test_topic_matching() {
  using shidou::bridge::topic_matches;
  check(topic_matches("/sd_a/joint_states", "/sd_a/joint_states"), "exact absolute match");
  check(topic_matches("sd_a/joint_states", "sd_a/joint_states"), "exact relative match");
  check(!topic_matches("/sd_a/joint_states", "/sd_b/joint_states"), "namespace isolation");
  check(!topic_matches("/sd_a/joint_states", "/sd_a/joint_states2"), "exact is not prefix");
  check(topic_matches("/sd_a/*", "/sd_a/joint_states"), "single segment wildcard");
  check(!topic_matches("/sd_a/*", "/sd_a/cmd/vel"), "single wildcard is one segment");
  check(!topic_matches("/sd_a/*", "/sd_a"), "single wildcard needs a segment");
  check(topic_matches("/sd_a/**", "/sd_a/joint_states"), "trailing glob one segment");
  check(topic_matches("/sd_a/**", "/sd_a/cmd/joint_target/left_arm"), "trailing glob many");
  check(topic_matches("/sd_a/**", "/sd_a/follow_cartesian/_action/status"), "action glob");
  check(!topic_matches("/sd_a/**", "/sd_a"), "trailing glob needs one segment");
  check(!topic_matches("/sd_a/**", "/sd_ab/joint_states"), "glob respects segment boundary");
  check(!topic_matches("/sd_a/**", "/sd_b/cmd/vel"), "glob isolates namespaces");
  check(topic_matches("/sd_a/follow_cartesian/**", "/sd_a/follow_cartesian/_action/status"),
        "action prefix glob");
  check(!topic_matches("/sd_a/follow_cartesian/**", "/sd_a/other/_action/status"),
        "action prefix glob mismatch");
  check(topic_matches("/sd_a/*/status", "/sd_a/goal1/status"), "middle single wildcard");
  check(!topic_matches("/sd_a/*/status", "/sd_a/goal1/extra/status"), "middle wildcard length");
  check(!topic_matches("/sd_a/**/status", "/sd_a/goal1/status"), "embedded glob rejected");
  check(topic_matches("sd_a/cmd_vel", "sd_a/cmd_vel"), "relative exact match");
  check(!topic_matches("", "sd_a/cmd_vel"), "empty pattern never matches");
  check(!topic_matches("/sd_a/**", ""), "empty topic never matches");
}

using TestFn = std::function<void()>;
using TestEntry = std::pair<std::string, TestFn>;

}  // namespace

int main() {
  const std::vector<TestEntry> tests = {
      {"sn_validation", test_sn_validation},
      {"sn_normalization_and_namespaces", test_sn_normalization_and_namespaces},
      {"default_config", test_default_config},
      {"cli_overrides", test_cli_overrides},
      {"config_file_and_precedence", test_config_file_and_precedence},
      {"codec_telemetry", test_codec_telemetry},
      {"codec_joint_target", test_codec_joint_target},
      {"codec_cartesian_and_twist", test_codec_cartesian_and_twist},
      {"codec_follow_goal", test_codec_follow_goal},
      {"topic_matching", test_topic_matching},
      {"adapter_factory", test_adapter_factory},
  };
  int failures = 0;
  for (const auto& [name, fn] : tests) {
    try {
      fn();
      std::cout << "[PASS] " << name << "\n";
    } catch (const std::exception& exc) {
      ++failures;
      std::cerr << "[FAIL] " << name << ": " << exc.what() << "\n";
    }
  }
  std::cout << g_checks << " checks, " << tests.size() << " tests, " << failures << " failures\n";
  return failures == 0 ? 0 : 1;
}
