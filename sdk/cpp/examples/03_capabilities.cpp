/**
 * @file 03_capabilities.cpp
 * @brief 查询机型变体、各执行器组支持模式与关节物理限位（只读示例）。
 *
 * 适用场景：
 *   不同机型、出厂变体或电机型号（如灵足 / EYOU）的支持模式、无扰切换集合、
 *   软限位、速度/力矩上限及 MIT 增益上限均可能不同。
 *   控制前应先调用 capabilities() 动态读取，避免硬编码参数。
 *
 * 安全说明：
 *   本示例以 read_only = true（viewer 角色）只读连接，不会抢占控制权或使能电机。
 *
 * 构建与运行（复制即用）：
 *   cmake --build build/host --target shidou_sdk_cpp_example_03_capabilities
 *   ./build/host/bin/shidou_sdk_cpp_example_03_capabilities gateway.local --group right_arm
 *
 * 退出码：0 = 成功；2 = 命令行参数无效；1 = SDK 或运行时错误。
 */

#include <cstdint>
#include <cstdlib>
#include <exception>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "shidou_sdk/errors.hpp"
#include "shidou_sdk/robot.hpp"

using namespace shidou::sdk;

namespace {

struct Args {
  std::string host = "127.0.0.1";
  std::uint16_t port = 7443;
  std::string group = "left_arm";
  bool help = false;
};

void print_help() {
  std::cout << "用法: 03_capabilities [HOST] [--port PORT] [--group GROUP]\n"
            << "\n打印机器人机型变体、各执行器组支持的控制模式与指定组的关节限位（只读）。\n"
            << "\n参数说明:\n"
            << "  HOST              网关主机名或 IP（默认: 127.0.0.1）\n"
            << "  --port PORT       网关控制面 TLS 端口，范围 1..65535（默认: 7443）\n"
            << "  --group GROUP     要展开打印关节限位的组名，如 left_arm / right_arm / grippers / lift / chassis（默认: left_arm）\n"
            << "  -h, --help        显示本帮助信息\n"
            << "\n使用示例:\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_03_capabilities gateway.local\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_03_capabilities gateway.local --group right_arm\n"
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
    if (arg == "--port") {
      if (i + 1 >= argc || !parse_port(argv[++i], args.port)) {
        std::cerr << "Error: invalid --port value\n";
        return false;
      }
    } else if (arg == "--group") {
      if (i + 1 >= argc) {
        std::cerr << "Error: --group requires a group name\n";
        return false;
      }
      args.group = argv[++i];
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

std::string join_modes(const std::vector<std::string>& modes) {
  std::string out;
  for (std::size_t i = 0; i < modes.size(); ++i) {
    if (i > 0) {
      out += ", ";
    }
    out += modes[i];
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
    options.connect.read_only = true;
    auto bot = Robot::connect(options);
    // 始终以设备实时上报的 capabilities() 为准，避免硬编码软限位与模式集合。
    const RobotClient::Capabilities caps = bot->capabilities();
    std::cout << "Model: " << caps.model_code << " (variant: " << caps.variant << ")\n";
    std::cout << "Groups:\n";
    for (const auto& group : caps.groups) {
      // default_mode: 默认使能模式；supported_modes: 支持模式；
      // bumpless_modes: 可在线无扰切换（无需先失能）的模式集合；
      // has_brake: 带抱闸手臂（如 H1 EYOU PHU）disable() 会自动抱闸锁止；
      //            无抱闸手臂（如 S1 灵足）建议使用 safe_disable() 先阻尼缓降。
      std::cout << "  " << group.group_name << ":\n";
      std::cout << "    default_mode: " << group.default_mode << "\n";
      std::cout << "    supported_modes: " << join_modes(group.supported_modes) << "\n";
      std::cout << "    bumpless_modes: " << join_modes(group.bumpless_modes) << "\n";
      std::cout << "    has_brake: " << (group.has_brake ? "true" : "false") << "\n";
    }
    const auto selected = caps.group(args.group);
    if (!selected.has_value()) {
      std::cout << args.group << ": not reported\n";
    } else {
      std::cout << args.group << " joints:\n";
      for (const auto& joint : selected->joints) {
        // 单位说明（已归一化至统一 URDF 正方向）：
        //   driver: 执行器驱动型号；brake: 是否带机械抱闸
        //   soft=[lower, upper]: 软限位（手臂 rad；夹爪 0..1；升降推杆 m）
        //   max_vel / max_torque: 最大速度（rad/s 或 m/s）与最大力矩（Nm）
        //   default_mit=[kp, kd]: 模型推荐默认 MIT 增益；mit_kp_max/mit_kd_max: 上限
        std::cout << "  " << joint.joint_name << ": motor_id=" << joint.motor_id;
        if (!joint.driver.empty()) {
          std::cout << " driver=" << joint.driver;
        }
        std::cout << " brake=" << (joint.has_brake ? "true" : "false") << std::fixed
                  << std::setprecision(2) << " soft=[" << joint.soft_lower << ", "
                  << joint.soft_upper << "] max_vel=" << joint.max_vel
                  << " max_torque=" << joint.max_torque << std::setprecision(1)
                  << " default_mit=[" << joint.default_mit_kp << ", " << joint.default_mit_kd
                  << "] mit_kp_max=" << joint.mit_kp_max << " mit_kd_max=" << joint.mit_kd_max
                  << "\n";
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
