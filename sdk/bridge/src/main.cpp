#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

#include "shidou_bridge/bridge.hpp"
#include "shidou_bridge/config.hpp"
#include "shidou_bridge/sn.hpp"
#include "shidou_sdk/json.hpp"

namespace {

std::atomic<bool> g_signal_requested{false};

extern "C" void bridge_signal_handler(int /*signal_number*/) {
  g_signal_requested.store(true);
}

std::string to_lower_ascii(std::string text) {
  for (char& c : text) {
    if (c >= 'A' && c <= 'Z') {
      c = static_cast<char>(c - 'A' + 'a');
    }
  }
  return text;
}

void print_error(const std::string& code, const std::string& message) {
  shidou::sdk::Json error = shidou::sdk::Json::object();
  error["type"] = "error";
  error["ok"] = false;
  error["code"] = code;
  error["message"] = message;
  std::cerr << error.dump() << std::endl;
}

}  // namespace

int main(int argc, char** argv) {
  using shidou::bridge::BridgeConfig;
  using shidou::bridge::BridgeError;
  using shidou::bridge::BridgeRuntime;
  using shidou::bridge::ConfigError;
  using shidou::bridge::SnError;
  using shidou::sdk::Json;

  bool help_requested = false;
  BridgeConfig config;
  try {
    config = shidou::bridge::parse_command_line(argc, argv, &help_requested);
  } catch (const ConfigError& exc) {
    print_error("config_error", exc.what());
    return 2;
  } catch (const std::exception& exc) {
    print_error("config_error", exc.what());
    return 2;
  }
  if (help_requested) {
    std::cout << shidou::bridge::usage_text();
    return 0;
  }

  std::signal(SIGINT, bridge_signal_handler);
  std::signal(SIGTERM, bridge_signal_handler);
#ifdef SIGBREAK
  std::signal(SIGBREAK, bridge_signal_handler);
#endif

  BridgeRuntime runtime(config);
  try {
    const std::string selection = to_lower_ascii(config.adapter);
    if (selection == "all") {
      runtime.add_adapter(shidou::bridge::create_adapter("ros2"));
      runtime.add_adapter(shidou::bridge::create_adapter("zenoh_ext"));
    } else {
      runtime.add_adapter(shidou::bridge::create_adapter(selection));
    }
  } catch (const std::exception& exc) {
    print_error("adapter_error", exc.what());
    return 2;
  }

  try {
    runtime.start();
  } catch (const ConfigError& exc) {
    print_error("config_error", exc.what());
    return 2;
  } catch (const SnError& exc) {
    print_error("sn_error", exc.what());
    return 2;
  } catch (const BridgeError& exc) {
    print_error("bridge_error", exc.what());
    return 1;
  } catch (const std::exception& exc) {
    print_error("startup_error", exc.what());
    return 1;
  }

  std::cout << "READY " << runtime.ready_json().dump() << std::endl;

  const auto started_at = std::chrono::steady_clock::now();
  while (true) {
    if (g_signal_requested.load() || runtime.shutdown_requested()) {
      break;
    }
    if (config.run_duration_ms.has_value()) {
      const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::steady_clock::now() - started_at)
                                  .count();
      if (elapsed_ms >= static_cast<long long>(*config.run_duration_ms)) {
        break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  // Give an in-flight loopback reply (for example the shutdown acknowledgement)
  // time to flush before adapters stop and close their sockets.
  std::this_thread::sleep_for(std::chrono::milliseconds(40));

  try {
    runtime.stop();
  } catch (...) {
  }

  Json summary = Json::object();
  summary["type"] = "shutdown";
  summary["ok"] = true;
  summary["sn"] = runtime.canonical_sn();
  summary["stats"] = runtime.stats_json();
  std::cout << summary.dump() << std::endl;
  return 0;
}
