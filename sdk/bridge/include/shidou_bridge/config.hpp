#pragma once

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace shidou::bridge {

class ConfigError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

struct BridgeConfig {
  // "sim" selects deterministic loopback external transports. Real transport
  // backends require the matching CMake option and off-board toolchain.
  std::string backend = "sim";
  // "all" enables both built-in adapters; "ros2" or "zenoh_ext" enables one.
  std::string adapter = "all";
  // Optional configured serial; when empty the canonical serial reported by the
  // gateway handshake is used.
  std::string sn;
  std::string host = "127.0.0.1";
  std::uint16_t port = 7443;
  std::uint16_t https_port = 8443;
  std::string cert_path;
  std::string cert_fingerprint;
  std::string cache_dir;
  bool sync_assets = false;
  std::string urdf_output_path;
  std::string srdf_output_path;
  double trajectory_rate_hz = 50.0;
  std::string default_mode = "CSP";
  std::string sim_host = "127.0.0.1";
  std::uint16_t sim_port = 0;
  // Empty selects default_zenoh_prefix(canonical_sn).
  std::string zenoh_prefix;
  double lidar_rate_hz = 5.0;
  std::uint32_t cmd_vel_deadman_ms = 250;
  std::uint64_t lease_ttl_ms = 1000;
  double lease_renew_interval_s = 0.3;
  std::uint64_t action_sim_duration_ms = 400;
  std::uint64_t action_sim_interval_ms = 80;
  double connect_timeout_s = 5.0;
  bool sim_transport = true;
  bool verbose = false;
  std::optional<std::uint64_t> run_duration_ms;
  std::string config_path;
  // Verbatim trailing arguments captured after "--ros-args" when launched by
  // external ROS 2 runners (not loaded from JSON config files).
  std::vector<std::string> ros_args;
};

BridgeConfig default_config();

// Loads a JSON object configuration file. Unknown keys and wrong value types
// are rejected. Values replace the corresponding defaults.
BridgeConfig load_config_file(const std::string& path);

// Parses command line flags on top of file/default configuration.
BridgeConfig parse_command_line(int argc, char** argv, bool* help_requested = nullptr);

void validate_config(const BridgeConfig& config);

std::string usage_text();

}  // namespace shidou::bridge
