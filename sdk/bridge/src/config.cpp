#include "shidou_bridge/config.hpp"

#include <charconv>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string_view>
#include <vector>

#include "shidou_bridge/sn.hpp"
#include "shidou_sdk/json.hpp"

namespace shidou::bridge {
namespace {

using sdk::Json;
using sdk::JsonError;

const char* const kKeyList[] = {
    "backend",         "adapter",           "sn",
    "host",            "port",              "https_port",
    "cert_path",       "cert_fingerprint",  "cache_dir",
    "sync_assets",     "urdf_output_path",  "srdf_output_path",
    "trajectory_rate_hz", "default_mode",   "sim_host",
    "sim_port",        "zenoh_prefix",      "lidar_rate_hz",
    "cmd_vel_watchdog_ms", "cmd_vel_deadman_ms", "lease_ttl_ms",   "lease_renew_interval_s",
    "action_sim_duration_ms", "action_sim_interval_ms", "connect_timeout_s",
    "sim_transport",   "verbose",           "run_duration_ms",
};

std::string to_upper_ascii(std::string text) {
  for (char& c : text) {
    if (c >= 'a' && c <= 'z') {
      c = static_cast<char>(c - 'a' + 'A');
    }
  }
  return text;
}

bool is_supported_mode(const std::string& mode) {
  return mode == "CSP" || mode == "MIT" || mode == "PP" || mode == "VEL" || mode == "TORQUE" ||
         mode == "DAMPING" || mode == "ZERO_TORQUE";
}

std::string require_string(const Json& object, const std::string& key) {
  const Json& value = object.at(key);
  if (!value.is_string()) {
    throw ConfigError("config key '" + key + "' must be a string");
  }
  return value.as_string();
}

std::uint64_t require_uint(const Json& object, const std::string& key) {
  const Json& value = object.at(key);
  if (!value.is_number()) {
    throw ConfigError("config key '" + key + "' must be an unsigned integer");
  }
  if (value.storage().index() == 3) {  // uint64_t
    return value.as_uint64();
  }
  if (value.storage().index() == 2) {  // int64_t
    const std::int64_t signed_value = value.as_int64();
    if (signed_value < 0) {
      throw ConfigError("config key '" + key + "' must not be negative");
    }
    return static_cast<std::uint64_t>(signed_value);
  }
  throw ConfigError("config key '" + key + "' must be an unsigned integer");
}

double require_number(const Json& object, const std::string& key) {
  const Json& value = object.at(key);
  if (!value.is_number()) {
    throw ConfigError("config key '" + key + "' must be a number");
  }
  const double result = value.as_double();
  if (!std::isfinite(result)) {
    throw ConfigError("config key '" + key + "' must be finite");
  }
  return result;
}

bool require_bool(const Json& object, const std::string& key) {
  const Json& value = object.at(key);
  if (!value.is_bool()) {
    throw ConfigError("config key '" + key + "' must be a boolean");
  }
  return value.as_bool();
}

std::uint16_t require_port(const Json& object, const std::string& key, bool allow_zero) {
  const std::uint64_t value = require_uint(object, key);
  if (value > 65535 || (!allow_zero && value == 0)) {
    throw ConfigError("config key '" + key + "' is out of port range");
  }
  return static_cast<std::uint16_t>(value);
}

void apply_config_json(BridgeConfig& config, const Json& object) {
  if (!object.is_object()) {
    throw ConfigError("bridge config file must contain a JSON object");
  }
  for (const auto& [key, value] : object.as_object()) {
    (void)value;
    bool known = false;
    for (const char* allowed : kKeyList) {
      if (key == allowed) {
        known = true;
        break;
      }
    }
    if (!known) {
      throw ConfigError("unknown bridge config key '" + key + "'");
    }
  }
  auto has = [&object](const char* key) { return object.contains(key); };
  if (has("backend")) {
    config.backend = require_string(object, "backend");
  }
  if (has("adapter")) {
    config.adapter = require_string(object, "adapter");
  }
  if (has("sn")) {
    const std::string raw = require_string(object, "sn");
    try {
      config.sn = normalize_sn(raw);
    } catch (const SnError& exc) {
      throw ConfigError(std::string("invalid config key 'sn': ") + exc.what());
    }
  }
  if (has("host")) {
    config.host = require_string(object, "host");
  }
  if (has("port")) {
    config.port = require_port(object, "port", false);
  }
  if (has("https_port")) {
    config.https_port = require_port(object, "https_port", false);
  }
  if (has("cert_path")) {
    config.cert_path = require_string(object, "cert_path");
  }
  if (has("cert_fingerprint")) {
    config.cert_fingerprint = require_string(object, "cert_fingerprint");
  }
  if (has("cache_dir")) {
    config.cache_dir = require_string(object, "cache_dir");
  }
  if (has("sync_assets")) {
    config.sync_assets = require_bool(object, "sync_assets");
  }
  if (has("urdf_output_path")) {
    config.urdf_output_path = require_string(object, "urdf_output_path");
  }
  if (has("srdf_output_path")) {
    config.srdf_output_path = require_string(object, "srdf_output_path");
  }
  if (has("trajectory_rate_hz")) {
    config.trajectory_rate_hz = require_number(object, "trajectory_rate_hz");
  }
  if (has("default_mode")) {
    config.default_mode = to_upper_ascii(require_string(object, "default_mode"));
  }
  if (has("sim_host")) {
    config.sim_host = require_string(object, "sim_host");
  }
  if (has("sim_port")) {
    config.sim_port = require_port(object, "sim_port", true);
  }
  if (has("zenoh_prefix")) {
    config.zenoh_prefix = require_string(object, "zenoh_prefix");
  }
  if (has("lidar_rate_hz")) {
    config.lidar_rate_hz = require_number(object, "lidar_rate_hz");
  }
  if (has("cmd_vel_watchdog_ms")) {
    const std::uint64_t value = require_uint(object, "cmd_vel_watchdog_ms");
    if (value > 0xFFFFFFFFULL) {
      throw ConfigError("config key 'cmd_vel_watchdog_ms' is too large");
    }
    config.cmd_vel_deadman_ms = static_cast<std::uint32_t>(value);
  }
  if (has("cmd_vel_deadman_ms")) {
    const std::uint64_t value = require_uint(object, "cmd_vel_deadman_ms");
    if (value > 0xFFFFFFFFULL) {
      throw ConfigError("config key 'cmd_vel_deadman_ms' is too large");
    }
    config.cmd_vel_deadman_ms = static_cast<std::uint32_t>(value);
  }
  if (has("lease_ttl_ms")) {
    config.lease_ttl_ms = require_uint(object, "lease_ttl_ms");
  }
  if (has("lease_renew_interval_s")) {
    config.lease_renew_interval_s = require_number(object, "lease_renew_interval_s");
  }
  if (has("action_sim_duration_ms")) {
    config.action_sim_duration_ms = require_uint(object, "action_sim_duration_ms");
  }
  if (has("action_sim_interval_ms")) {
    config.action_sim_interval_ms = require_uint(object, "action_sim_interval_ms");
  }
  if (has("connect_timeout_s")) {
    config.connect_timeout_s = require_number(object, "connect_timeout_s");
  }
  if (has("sim_transport")) {
    config.sim_transport = require_bool(object, "sim_transport");
  }
  if (has("verbose")) {
    config.verbose = require_bool(object, "verbose");
  }
  if (has("run_duration_ms")) {
    config.run_duration_ms = require_uint(object, "run_duration_ms");
  }
}

std::string to_lower_ascii(std::string text) {
  for (char& c : text) {
    if (c >= 'A' && c <= 'Z') {
      c = static_cast<char>(c - 'A' + 'a');
    }
  }
  return text;
}

std::uint64_t parse_u64_flag(const std::string& flag, const std::string& text) {
  if (text.empty() || text[0] == '-' || text[0] == '+') {
    throw ConfigError("flag " + flag + " expects a non-negative integer, got '" + text + "'");
  }
  std::uint64_t value = 0;
  const char* begin = text.data();
  const char* end = text.data() + text.size();
  const auto result = std::from_chars(begin, end, value);
  if (result.ec != std::errc{} || result.ptr != end) {
    throw ConfigError("flag " + flag + " expects a non-negative integer, got '" + text + "'");
  }
  return value;
}

std::uint16_t parse_port_flag(const std::string& flag, const std::string& text, bool allow_zero) {
  const std::uint64_t value = parse_u64_flag(flag, text);
  if (value > 65535 || (!allow_zero && value == 0)) {
    throw ConfigError("flag " + flag + " port out of range: '" + text + "'");
  }
  return static_cast<std::uint16_t>(value);
}

double parse_double_flag(const std::string& flag, const std::string& text) {
  if (text.empty()) {
    throw ConfigError("flag " + flag + " expects a number");
  }
  char* end = nullptr;
  const double value = std::strtod(text.c_str(), &end);
  if (end == text.c_str() || *end != '\0' || !std::isfinite(value)) {
    throw ConfigError("flag " + flag + " expects a number, got '" + text + "'");
  }
  return value;
}

const char* const kValueFlags[] = {
    "backend",
    "adapter",
    "sn",
    "host",
    "port",
    "https-port",
    "cert-path",
    "cert-fingerprint",
    "cache-dir",
    "urdf-out",
    "srdf-out",
    "trajectory-rate-hz",
    "default-mode",
    "sim-host",
    "sim-port",
    "zenoh-prefix",
    "lidar-rate-hz",
    "cmd-vel-watchdog-ms",
    "cmd-vel-deadman-ms",
    "lease-ttl-ms",
    "lease-renew-interval-s",
    "action-sim-duration-ms",
    "action-sim-interval-ms",
    "connect-timeout-s",
    "duration-ms",
    "config",
};

bool is_value_flag(const std::string& name) {
  for (const char* flag : kValueFlags) {
    if (name == flag) {
      return true;
    }
  }
  return false;
}

void apply_value_flag(BridgeConfig& config, const std::string& flag, const std::string& value) {
  if (flag == "backend") {
    config.backend = value;
  } else if (flag == "adapter") {
    config.adapter = value;
  } else if (flag == "sn") {
    try {
      config.sn = normalize_sn(value);
    } catch (const SnError& exc) {
      throw ConfigError(std::string("invalid --sn: ") + exc.what());
    }
  } else if (flag == "host") {
    config.host = value;
  } else if (flag == "port") {
    config.port = parse_port_flag("--port", value, false);
  } else if (flag == "https-port") {
    config.https_port = parse_port_flag("--https-port", value, false);
  } else if (flag == "cert-path") {
    config.cert_path = value;
  } else if (flag == "cert-fingerprint") {
    config.cert_fingerprint = value;
  } else if (flag == "cache-dir") {
    config.cache_dir = value;
  } else if (flag == "urdf-out") {
    config.urdf_output_path = value;
  } else if (flag == "srdf-out") {
    config.srdf_output_path = value;
  } else if (flag == "trajectory-rate-hz") {
    config.trajectory_rate_hz = parse_double_flag("--trajectory-rate-hz", value);
  } else if (flag == "default-mode") {
    config.default_mode = to_upper_ascii(value);
  } else if (flag == "sim-host") {
    config.sim_host = value;
  } else if (flag == "sim-port") {
    config.sim_port = parse_port_flag("--sim-port", value, true);
  } else if (flag == "zenoh-prefix") {
    config.zenoh_prefix = value;
  } else if (flag == "lidar-rate-hz") {
    config.lidar_rate_hz = parse_double_flag("--lidar-rate-hz", value);
  } else if (flag == "cmd-vel-watchdog-ms" || flag == "cmd-vel-deadman-ms") {
    const std::uint64_t parsed = parse_u64_flag("--" + flag, value);
    if (parsed > 0xFFFFFFFFULL) {
      throw ConfigError("flag --" + flag + " is too large");
    }
    config.cmd_vel_deadman_ms = static_cast<std::uint32_t>(parsed);
  } else if (flag == "lease-ttl-ms") {
    config.lease_ttl_ms = parse_u64_flag("--lease-ttl-ms", value);
  } else if (flag == "lease-renew-interval-s") {
    config.lease_renew_interval_s = parse_double_flag("--lease-renew-interval-s", value);
  } else if (flag == "action-sim-duration-ms") {
    config.action_sim_duration_ms = parse_u64_flag("--action-sim-duration-ms", value);
  } else if (flag == "action-sim-interval-ms") {
    config.action_sim_interval_ms = parse_u64_flag("--action-sim-interval-ms", value);
  } else if (flag == "connect-timeout-s") {
    config.connect_timeout_s = parse_double_flag("--connect-timeout-s", value);
  } else if (flag == "duration-ms") {
    config.run_duration_ms = parse_u64_flag("--duration-ms", value);
  }
}

}  // namespace

BridgeConfig default_config() { return BridgeConfig{}; }

BridgeConfig load_config_file(const std::string& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) {
    throw ConfigError("cannot open bridge config file '" + path + "'");
  }
  std::ostringstream buffer;
  buffer << input.rdbuf();
  Json parsed;
  try {
    parsed = Json::parse(buffer.str());
  } catch (const JsonError& exc) {
    throw ConfigError("invalid JSON in bridge config file '" + path + "': " + exc.what());
  }
  BridgeConfig config = default_config();
  apply_config_json(config, parsed);
  config.config_path = path;
  validate_config(config);
  return config;
}

BridgeConfig parse_command_line(int argc, char** argv, bool* help_requested) {
  if (help_requested != nullptr) {
    *help_requested = false;
  }
  std::vector<std::string> args;
  args.reserve(argc > 0 ? static_cast<std::size_t>(argc - 1) : 0);
  for (int i = 1; i < argc; ++i) {
    args.emplace_back(argv[i] == nullptr ? "" : argv[i]);
  }

  // Locate --config first (ignoring arguments after --ros-args) so explicit
  // flags override the file regardless of order.
  std::string config_path;
  bool has_config = false;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string& arg = args[i];
    if (arg == "--ros-args") {
      break;
    }
    if (arg == "--config") {
      if (i + 1 >= args.size()) {
        throw ConfigError("flag --config requires a value");
      }
      config_path = args[++i];
      has_config = true;
    } else if (arg.rfind("--config=", 0) == 0) {
      config_path = arg.substr(std::string("--config=").size());
      has_config = true;
    }
  }

  BridgeConfig config = default_config();
  if (has_config) {
    if (config_path.empty()) {
      throw ConfigError("flag --config requires a non-empty path");
    }
    config = load_config_file(config_path);
  }

  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string& arg = args[i];
    if (arg == "--ros-args") {
      config.ros_args.assign(args.begin() + static_cast<std::ptrdiff_t>(i), args.end());
      break;
    }
    if (arg == "--help" || arg == "-h") {
      if (help_requested != nullptr) {
        *help_requested = true;
      }
      return config;
    }
    if (arg.rfind("--", 0) != 0) {
      throw ConfigError("unexpected positional argument '" + arg + "'");
    }
    const std::size_t eq = arg.find('=');
    const std::string name = eq == std::string::npos ? arg.substr(2) : arg.substr(2, eq - 2);
    const std::string inline_value = eq == std::string::npos ? "" : arg.substr(eq + 1);
    if (name == "config") {
      if (eq == std::string::npos) {
        ++i;
      }
      continue;
    }
    if (name == "verbose") {
      if (eq == std::string::npos) {
        config.verbose = true;
      } else if (inline_value == "true" || inline_value == "1") {
        config.verbose = true;
      } else if (inline_value == "false" || inline_value == "0") {
        config.verbose = false;
      } else {
        throw ConfigError("flag --verbose expects true or false");
      }
      continue;
    }
    if (name == "sync-assets" || name == "no-sync-assets") {
      if (eq != std::string::npos) {
        throw ConfigError("flag --" + name + " does not take a value");
      }
      config.sync_assets = name == "sync-assets";
      continue;
    }
    if (name == "sim-transport" || name == "no-sim-transport") {
      if (eq != std::string::npos) {
        throw ConfigError("flag --" + name + " does not take a value");
      }
      config.sim_transport = name == "sim-transport";
      continue;
    }
    if (!is_value_flag(name)) {
      throw ConfigError("unknown flag '--" + name + "'");
    }
    std::string value;
    if (eq != std::string::npos) {
      value = inline_value;
    } else {
      if (i + 1 >= args.size()) {
        throw ConfigError("flag --" + name + " requires a value");
      }
      value = args[++i];
    }
    apply_value_flag(config, name, value);
  }
  validate_config(config);
  return config;
}

void validate_config(const BridgeConfig& config) {
  const std::string backend = to_lower_ascii(config.backend);
  if (backend != "sim" && backend != "ros2" && backend != "zenoh_ext") {
    throw ConfigError("unsupported bridge backend '" + config.backend +
                      "' (expected sim, ros2, or zenoh_ext)");
  }
  const std::string adapter = to_lower_ascii(config.adapter);
  if (adapter != "all" && adapter != "ros2" && adapter != "zenoh_ext") {
    throw ConfigError("unsupported bridge adapter '" + config.adapter +
                      "' (expected all, ros2, or zenoh_ext)");
  }
  if (backend == "ros2" && adapter != "ros2") {
    throw ConfigError("backend 'ros2' requires adapter 'ros2'");
  }
  if (backend == "zenoh_ext" && adapter != "zenoh_ext") {
    throw ConfigError("backend 'zenoh_ext' requires adapter 'zenoh_ext'");
  }
  if (!config.sn.empty()) {
    try {
      normalize_sn(config.sn);
    } catch (const SnError& exc) {
      throw ConfigError(std::string("invalid sn: ") + exc.what());
    }
  }
  if (config.host.empty()) {
    throw ConfigError("gateway host must not be empty");
  }
  if (config.port == 0 || config.https_port == 0) {
    throw ConfigError("gateway ports must be non-zero");
  }
  if (config.sim_host.empty()) {
    throw ConfigError("sim_host must not be empty");
  }
  if (!config.zenoh_prefix.empty()) {
    try {
      normalize_zenoh_prefix(config.zenoh_prefix);
    } catch (const SnError& exc) {
      throw ConfigError(std::string("invalid zenoh_prefix: ") + exc.what());
    }
  }
  if (!std::isfinite(config.lidar_rate_hz) || config.lidar_rate_hz <= 0.0 ||
      config.lidar_rate_hz > 1000.0) {
    throw ConfigError("lidar_rate_hz must be in (0, 1000]");
  }
  if (!std::isfinite(config.trajectory_rate_hz) || config.trajectory_rate_hz <= 0.0 ||
      config.trajectory_rate_hz > 250.0) {
    throw ConfigError("trajectory_rate_hz must be in (0, 250]");
  }
  const std::string mode_upper = to_upper_ascii(config.default_mode);
  if (!is_supported_mode(mode_upper)) {
    throw ConfigError("unsupported default_mode '" + config.default_mode +
                      "' (expected CSP, MIT, PP, VEL, TORQUE, DAMPING, or ZERO_TORQUE)");
  }
  if (config.cmd_vel_deadman_ms == 0) {
    throw ConfigError("cmd_vel_deadman_ms must be positive");
  }
  if (config.lease_ttl_ms < 100) {
    throw ConfigError("lease_ttl_ms must be at least 100");
  }
  if (!std::isfinite(config.lease_renew_interval_s) || config.lease_renew_interval_s <= 0.0 ||
      config.lease_renew_interval_s >= 60.0) {
    throw ConfigError("lease_renew_interval_s must be in (0, 60)");
  }
  if (config.action_sim_duration_ms > 0 && config.action_sim_interval_ms == 0) {
    throw ConfigError("action_sim_interval_ms must be positive when action_sim_duration_ms > 0");
  }
  if (!std::isfinite(config.connect_timeout_s) || config.connect_timeout_s <= 0.0 ||
      config.connect_timeout_s > 120.0) {
    throw ConfigError("connect_timeout_s must be in (0, 120]");
  }
  if (config.run_duration_ms.has_value() && *config.run_duration_ms == 0) {
    throw ConfigError("run_duration_ms must be positive when set");
  }
}

std::string usage_text() {
  return "Usage: shidou_bridge [options]\n"
         "\n"
         "Off-board protocol bridge between external ROS 2 / Zenoh clients and\n"
         "shidou_gateway over TLS 1.3 through shidou_sdk.\n"
         "\n"
         "Options:\n"
         "  --config <path>                 Load JSON configuration file\n"
         "  --backend <sim|ros2|zenoh_ext>  External transport backend (default: sim)\n"
         "  --adapter <all|ros2|zenoh_ext>  Enabled adapter set (default: all)\n"
         "  --sn <SHIDOU-SN-v2|v1>          Expected canonical serial (default: gateway serial)\n"
         "  --host <host>                   Gateway host (default: 127.0.0.1)\n"
         "  --port <port>                   Gateway TLS port (default: 7443)\n"
         "  --https-port <port>             Gateway HTTPS port (default: 8443)\n"
         "  --cert-path <path>              Gateway certificate DER/PEM path\n"
         "  --cert-fingerprint <hex>        Pinned certificate SHA-256 fingerprint\n"
         "  --cache-dir <dir>               Local model asset cache directory\n"
         "  --sync-assets / --no-sync-assets  Sync URDF/SRDF and meshes via HTTPS :8443\n"
         "  --urdf-out <path>               Write synced URDF XML (with file:// mesh URIs)\n"
         "  --srdf-out <path>               Write synced SRDF XML\n"
         "  --trajectory-rate-hz <hz>       Joint trajectory sampling rate in (0, 250] (default: 50)\n"
         "  --default-mode <mode>           Default control mode for enable/lease (default: CSP)\n"
         "  --sim-host <host>               Loopback transport bind host (default: 127.0.0.1)\n"
         "  --sim-port <port>               Loopback transport bind port (default: 0/ephemeral)\n"
         "  --zenoh-prefix <prefix>         External Zenoh key prefix (default: sn snake case)\n"
         "  --lidar-rate-hz <hz>            LiDAR publish rate limit (default: 5)\n"
         "  --cmd-vel-watchdog-ms <ms>      Chassis velocity safety watchdog timeout (default: 250)\n"
         "  --lease-ttl-ms <ms>             Delegated lease TTL (default: 1000)\n"
         "  --lease-renew-interval-s <s>    Lease renew interval (default: 0.3)\n"
         "  --action-sim-duration-ms <ms>   Action fallback duration (default: 400)\n"
         "  --action-sim-interval-ms <ms>   Action fallback tick (default: 80)\n"
         "  --connect-timeout-s <s>         Gateway connect timeout (default: 5)\n"
         "  --duration-ms <ms>              Exit automatically after the given duration\n"
         "  --sim-transport / --no-sim-transport  Toggle loopback transports\n"
         "  --verbose                       Emit verbose bridge logging\n"
         "  --help                          Show this help text\n";
}

}  // namespace shidou::bridge
