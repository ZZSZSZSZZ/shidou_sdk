/**
 * @file 12_diagnostics_and_faults.cpp
 * @brief 一键读取身份、控制归属、网关状态、传感器、控制器、故障历史与诊断（只读）。
 *
 * 适用场景：
 *   日常巡检、排查控制租约被谁占用、查看最近故障账本或确认网关/传感器在线状态时使用。
 *
 * 安全说明：
 *   本示例以 read_only = true（viewer 角色）只读连接，不会抢占控制权，也不会使能电机。
 *
 * 构建与运行（复制即用）：
 *   cmake --build build/host --target shidou_sdk_cpp_example_12_diagnostics_and_faults
 *   ./build/host/bin/shidou_sdk_cpp_example_12_diagnostics_and_faults gateway.local --fault-limit 20
 *
 * 退出码：0 = 成功；2 = 参数错误；1 = SDK/运行错误。
 */

#include <cstdint>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <string>

#include "shidou_sdk/errors.hpp"
#include "shidou_sdk/robot.hpp"

using namespace shidou::sdk;

namespace {

struct Args {
  std::string host = "127.0.0.1";
  std::uint16_t port = 7443;
  std::uint32_t fault_limit = 10;
  bool help = false;
};

void print_help() {
  std::cout << "用法: 12_diagnostics_and_faults [HOST] [--port PORT] [--fault-limit N]\n"
            << "\n只读汇总机器人身份、控制权归属、网关状态、传感器、控制器、活跃动作、故障历史与诊断。\n"
            << "\n参数说明:\n"
            << "  HOST               网关主机名或 IP（默认: 127.0.0.1）\n"
            << "  --port PORT        网关控制面 TLS 端口，范围 1..65535（默认: 7443）\n"
            << "  --fault-limit N    拉取最近故障历史的最大条数，范围 1..100（默认: 10）\n"
            << "  -h, --help         显示本帮助信息\n"
            << "\n使用示例:\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_12_diagnostics_and_faults gateway.local\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_12_diagnostics_and_faults gateway.local --fault-limit 20\n"
            << "\n退出码: 0=成功，2=参数错误，1=SDK/运行错误\n";
}

bool parse_uint_range(const std::string& text, std::uint32_t min_v, std::uint32_t max_v,
                      std::uint32_t& out) {
  char* end = nullptr;
  const long value = std::strtol(text.c_str(), &end, 10);
  if (end == text.c_str() || *end != '\0' || value < static_cast<long>(min_v) ||
      value > static_cast<long>(max_v)) {
    return false;
  }
  out = static_cast<std::uint32_t>(value);
  return true;
}

bool parse_args(int argc, char** argv, Args& args) {
  bool host_seen = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "-h" || arg == "--help") {
      args.help = true;
      return true;
    }
    if (arg == "--port") {
      std::uint32_t port = 0;
      if (i + 1 >= argc || !parse_uint_range(argv[++i], 1, 65535, port)) {
        std::cerr << "Error: invalid --port value\n";
        return false;
      }
      args.port = static_cast<std::uint16_t>(port);
    } else if (arg == "--fault-limit") {
      if (i + 1 >= argc || !parse_uint_range(argv[++i], 1, 100, args.fault_limit)) {
        std::cerr << "Error: invalid --fault-limit value (must be in 1..100)\n";
        return false;
      }
    } else if (!arg.empty() && arg[0] == '-') {
      std::cerr << "Error: unknown option " << arg << "\n";
      return false;
    } else if (!host_seen) {
      args.host = arg;
      host_seen = true;
    } else {
      std::cerr << "Error: unexpected argument " << arg << "\n";
      return false;
    }
  }
  return true;
}

std::string str_field(const Json& obj, const std::string& key, const std::string& fallback = "-") {
  if (!obj.is_object() || !obj.contains(key)) {
    return fallback;
  }
  return obj.at(key).as_string_or(fallback);
}

std::size_t array_field_size(const Json& obj, const std::string& key) {
  if (obj.is_object() && obj.contains(key) && obj.at(key).is_array()) {
    return obj.at(key).size();
  }
  return 0;
}

std::string format_item_names(const Json& obj, const std::string& key) {
  if (!obj.is_object() || !obj.contains(key) || !obj.at(key).is_array()) {
    return "";
  }
  std::string out;
  for (const auto& item : obj.at(key).as_array()) {
    std::string label;
    if (item.is_object()) {
      label = str_field(item, "name", str_field(item, "id", ""));
      const std::string st = str_field(item, "state", "");
      if (!label.empty() && !st.empty()) {
        label += "(" + st + ")";
      }
    } else if (item.is_string()) {
      label = item.as_string();
    }
    if (!label.empty()) {
      if (!out.empty()) {
        out += ", ";
      }
      out += label;
    }
  }
  return out;
}

}  // namespace

int main(int argc, char** argv) {
  Args args;
  if (!parse_args(argc, argv, args)) {
    return 2;
  }
  if (args.help) {
    print_help();
    return 0;
  }
  try {
    RobotOptions options;
    options.connect.host = args.host;
    options.connect.port = args.port;
    // 只读 viewer 角色建连，对运行中的机器人零干扰。
    options.connect.read_only = true;
    auto bot = Robot::connect(options);
    RobotClient& client = bot->client();

    // 1. 设备身份
    const Json identity = client.get_identity();
    std::cout << "Identity: sn=" << str_field(identity, "sn", bot->sn())
              << " alias=" << str_field(identity, "alias", str_field(identity, "model", "-"))
              << " sku="
              << str_field(identity, "hardware_sku", str_field(identity, "variant", "-")) << "\n";

    // 2. 控制租约归属
    const Json ownership = client.get_ownership();
    const std::size_t lease_count = array_field_size(ownership, "leases");
    std::cout << "Ownership: active_leases=" << lease_count << "\n";
    if (lease_count > 0) {
      for (const auto& entry : ownership.at("leases").as_array()) {
        if (entry.is_object()) {
          const std::string owner =
              str_field(entry, "owner_id", str_field(entry, "display_name", "-"));
          const std::uint64_t mask =
              (entry.contains("group_mask") && entry.at("group_mask").is_number())
                  ? entry.at("group_mask").as_uint64()
                  : 0;
          std::cout << "  lease owner=" << owner << " group_mask=0x" << std::hex << mask << std::dec
                    << "\n";
        }
      }
    }

    // 3. 网关自身状态
    const Json gw = client.get_gateway_status();
    const std::string https_state =
        (gw.is_object() && gw.contains("https") && gw.at("https").is_object()) ? "enabled" : "n/a";
    std::cout << "Gateway: status=" << str_field(gw, "status", "ok")
              << " https=" << https_state << "\n";

    // 4. 传感器列表
    const Json sensors = client.list_sensors();
    const std::string sensor_names = format_item_names(sensors, "sensors");
    std::cout << "Sensors: " << array_field_size(sensors, "sensors");
    if (!sensor_names.empty()) {
      std::cout << " [" << sensor_names << "]";
    }
    std::cout << "\n";

    // 5. 控制器列表
    const Json controllers = client.list_controllers();
    const std::string ctrl_names = format_item_names(controllers, "controllers");
    std::cout << "Controllers: " << array_field_size(controllers, "controllers");
    if (!ctrl_names.empty()) {
      std::cout << " [" << ctrl_names << "]";
    }
    std::cout << "\n";

    // 6. 当前活跃异步动作
    const Json active = client.list_active_actions();
    std::cout << "Active actions: " << array_field_size(active, "actions") << "\n";

    // 7. 最近故障历史
    const Json faults = client.get_fault_history(args.fault_limit);
    const std::size_t fault_count = array_field_size(faults, "faults");
    std::cout << "Fault history (limit=" << args.fault_limit << "): " << fault_count << "\n";
    if (fault_count > 0) {
      std::size_t shown = 0;
      for (const auto& entry : faults.at("faults").as_array()) {
        if (shown >= 5) {
          break;
        }
        if (entry.is_object()) {
          const std::string summary =
              str_field(entry, "message",
                        str_field(entry, "short_code", str_field(entry, "summary", "")));
          std::cout << "  fault code=" << str_field(entry, "code", str_field(entry, "fault_code"));
          if (!summary.empty()) {
            std::cout << " " << summary;
          }
          std::cout << "\n";
          ++shown;
        }
      }
    }

    // 8. 综合诊断
    const Json diag = client.get_diagnostics();
    std::cout << "Diagnostics: status=" << str_field(diag, "status", "ok")
              << " checks=" << array_field_size(diag, "checks") << "\n";

    bot->close();
    std::cout << "Connection closed\n";
    return 0;
  } catch (const SdkError& err) {
    std::cerr << "Error: " << err.what() << "\n";
    return 1;
  } catch (const std::exception& err) {
    std::cerr << "Error: " << err.what() << "\n";
    return 1;
  }
}
