/**
 * @file 02_query_state.cpp
 * @brief 一次性查询机器人全局状态快照（只读示例）。
 *
 * 适用场景：
 *   发起运动指令前快速检查整机健康度、系统模式、就绪标志、急停锁存状态，
 *   以及各执行器组的状态与当前生效控制模式。
 *   注：本例是一次性快照查询；高频持续监听请参考 04_subscribe.cpp。
 *
 * 安全说明：
 *   本示例以 read_only = true（viewer 角色）只读连接，不会抢占控制权或使能电机。
 *
 * 构建与运行（复制即用）：
 *   cmake --build build/host --target shidou_sdk_cpp_example_02_query_state
 *   ./build/host/bin/shidou_sdk_cpp_example_02_query_state gateway.local
 *
 * 退出码：0 = 成功；2 = 命令行参数无效；1 = SDK 或运行时错误。
 */

#include <cstdint>
#include <cstdlib>
#include <exception>
#include <iomanip>
#include <iostream>
#include <string>

#include "shidou_sdk/errors.hpp"
#include "shidou_sdk/robot.hpp"

using namespace shidou::sdk;

namespace {

struct Args {
  std::string host = "127.0.0.1";
  std::uint16_t port = 7443;
  bool joints = false;
  bool help = false;
};

void print_help() {
  std::cout << "用法: 02_query_state [HOST] [--port PORT] [--joints]\n"
            << "\n一次性查询机器人全局状态、就绪标志、急停状态与各执行器组状态（只读）。\n"
            << "\n参数说明:\n"
            << "  HOST              网关主机名或 IP（默认: 127.0.0.1）\n"
            << "  --port PORT       网关控制面 TLS 端口，范围 1..65535（默认: 7443）\n"
            << "  --joints          展开打印所有在线关节的当前位置/速度/力矩\n"
            << "  -h, --help        显示本帮助信息\n"
            << "\n使用示例:\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_02_query_state gateway.local\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_02_query_state gateway.local --joints\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_02_query_state 127.0.0.1 --port 7443\n"
            << "\n退出码: 0=成功，2=参数错误，1=SDK/运行错误\n";
}

bool parse_port(const std::string& text, std::uint16_t& out) {
  char* end = nullptr;
  const long value = std::strtol(text.c_str(), &end, 10);
  if (end == text.c_str() || *end != '\0' || value <= 0 || value > 65535) {
    return false;
  }
  out = static_cast<std::uint16_t>(value);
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
    if (arg == "--joints") {
      args.joints = true;
    } else if (arg == "--port") {
      if (i + 1 >= argc || !parse_port(argv[++i], args.port)) {
        std::cerr << "Error: invalid --port value\n";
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

std::string bool_text(bool value) { return value ? "true" : "false"; }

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
    options.connect.read_only = true;
    auto bot = Robot::connect(options);
    // state() 为一次性快照查询；若需高频实时读取请改用 04_subscribe.cpp。
    const shidou::v1::RobotGlobalState state = bot->state();
    // is_ready() 与 is_estopped() 是发起运动前最常用的快速就绪检查。
    const bool ready = bot->is_ready();
    const bool estopped = bot->is_estopped();
    const auto& motion = state.motion;
    // 使用 SDK 提供的 *_name() 转换枚举，避免业务代码硬编码数字枚举值。
    const std::string sys_mode =
        motion.has_value() ? system_mode_name(motion->system_mode) : "UNSPECIFIED";
    std::cout << "Machine: " << state.sn << "\n";
    std::cout << "  health: " << system_health_name(state.system_health) << "\n";
    std::cout << "  system_mode: " << sys_mode << "\n";
    std::cout << "  ready: " << bool_text(ready) << "\n";
    std::cout << "  estop_latched: " << bool_text(estopped) << "\n";
    std::cout << "  groups: " << (motion.has_value() ? motion->groups.size() : 0) << "\n";
    if (motion.has_value()) {
      for (const auto& group : motion->groups) {
        std::cout << "    " << group.group_name << ": state=" << group_state_name(group.state)
                  << " active_mode=" << control_mode_name(group.active_mode);
        if (group.active_fault_code != 0) {
          std::cout << " fault=0x" << std::hex << group.active_fault_code << std::dec;
          if (!group.active_fault_short.empty()) {
            std::cout << " (" << group.active_fault_short << ")";
          }
        }
        std::cout << "\n";
      }
    }
    std::cout << "  joints: " << (motion.has_value() ? motion->joints.size() : 0) << "\n";
    if (args.joints && motion.has_value()) {
      // 过滤掉 COMM_LOST 掉线关节，仅打印当前在线关节的实时反馈（已归一化至 URDF 坐标系）。
      std::size_t online = 0;
      for (const auto& item : motion->joints) {
        if (item.state == shidou::v1::ActuatorState::ACTUATOR_STATE_COMM_LOST) {
          continue;
        }
        ++online;
        std::cout << "    " << item.joint_name << ": pos=" << std::fixed << std::setprecision(4)
                  << item.position << " vel=" << item.velocity << " torque=" << item.torque << "\n";
      }
      if (online == 0) {
        std::cout << "    No online joints\n";
      }
    }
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
