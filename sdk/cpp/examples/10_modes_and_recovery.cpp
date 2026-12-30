/**
 * @file 10_modes_and_recovery.cpp
 * @brief 阻尼/示教模式切换、分层异常捕获与可选急停恢复演示。
 *
 * 适用场景：
 *   1. 演示在线模式切换：enter_damping()/exit_damping()、enter_teach()/exit_teach()、stop()（保持 HOLD）；
 *   2. 演示分层异常捕获（ProtocolMismatchError / TlsPinError / StatusError / SdkError），快速定位故障原因；
 *   3. 可选通过 --demo-estop-recovery 演示急停锁存与显式 clear_fault 恢复（清故障后绝不自动重使能）。
 *
 * 安全说明：
 *   - 默认空跑（dry run）：仅做只读预检，不使能、不切模式、不触发急停。
 *   - --demo-estop-recovery 会真实触发急停瞬断动力，真机上请扶稳无抱闸手臂后再测试。
 *
 * 构建与运行（复制即用）：
 *   cmake --build build/host --target shidou_sdk_cpp_example_10_modes_and_recovery
 *   ./build/host/bin/shidou_sdk_cpp_example_10_modes_and_recovery gateway.local --allow-motion
 *   ./build/host/bin/shidou_sdk_cpp_example_10_modes_and_recovery gateway.local --allow-motion --demo-estop-recovery
 *
 * 退出码：0 = 成功 / 空跑 / 跳过；2 = 参数错误；1 = SDK/运行错误。
 */

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

#include "shidou_sdk/errors.hpp"
#include "shidou_sdk/robot.hpp"

using namespace shidou::sdk;

namespace {

struct ScopeExit {
  std::function<void()> fn;
  ~ScopeExit() {
    try {
      fn();
    } catch (...) {
    }
  }
};

struct Args {
  std::string host = "127.0.0.1";
  std::uint16_t port = 7443;
  std::string group = "left_arm";
  bool allow_motion = false;
  bool demo_estop_recovery = false;
  bool help = false;
};

void print_help() {
  std::cout << "用法: 10_modes_and_recovery [HOST] [--port PORT] [--group GROUP]\n"
            << "                            [--allow-motion] [--demo-estop-recovery]\n"
            << "\n演示阻尼/示教模式切换、分层错误处理与可选急停恢复流程（默认空跑）。\n"
            << "\n参数说明:\n"
            << "  HOST                   网关主机名或 IP（默认: 127.0.0.1）\n"
            << "  --port PORT            网关控制面 TLS 端口，范围 1..65535（默认: 7443）\n"
            << "  --group GROUP          目标手臂组: left_arm 或 right_arm（默认: left_arm）\n"
            << "  --allow-motion         确认周边安全后使能手臂并执行模式切换\n"
            << "  --demo-estop-recovery  额外触发一次急停（瞬断动力）并演示 clear_fault 恢复\n"
            << "  -h, --help             显示本帮助信息\n"
            << "\n使用示例:\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_10_modes_and_recovery gateway.local\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_10_modes_and_recovery gateway.local --allow-motion\n"
            << "\n退出码: 0=成功/空跑/跳过，2=参数错误，1=SDK/运行错误\n";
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
    if (arg == "--allow-motion") {
      args.allow_motion = true;
    } else if (arg == "--demo-estop-recovery") {
      args.demo_estop_recovery = true;
    } else if (arg == "--port") {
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
      if (args.group != "left_arm" && args.group != "right_arm") {
        std::cerr << "Error: --group must be left_arm or right_arm\n";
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
    options.connect.read_only = !args.allow_motion;
    auto bot = Robot::connect(options);
    bool do_motion_cleanup = false;
    RobotClient::GroupCapability group_cap;
    ScopeExit exit_guard{[&] {
      if (do_motion_cleanup) {
        try {
          ArmController arm = bot->arm(args.group);
          const bool supports_damping =
              std::find(group_cap.supported_modes.begin(), group_cap.supported_modes.end(),
                        "DAMPING") != group_cap.supported_modes.end();
          // 无抱闸手臂且支持阻尼时先阻尼缓降；带抱闸手臂直接 disable() 自动锁止。
          CommandResult res =
              (!group_cap.has_brake && supports_damping) ? arm.safe_disable(0.3, 2.5)
                                                         : arm.disable(false);
          std::cout << "Disable: ok=" << (res.ok ? "true" : "false") << "\n";
        } catch (const std::exception& err) {
          std::cerr << "Warning: disable failed: " << err.what() << "\n";
        }
        try {
          bot->release_control(args.group);
        } catch (...) {
        }
      }
      try {
        bot->close();
      } catch (...) {
      }
      std::cout << "Connection closed\n";
    }};

    const auto found = bot->capabilities().group(args.group);
    if (!found.has_value()) {
      std::cout << "Skipped: group " << args.group << " is not reported by the robot\n";
      return 0;
    }
    group_cap = *found;
    const shidou::v1::RobotGlobalState state = bot->state();
    const std::string health = system_health_name(state.system_health);
    const std::string sys_mode =
        state.motion.has_value() ? system_mode_name(state.motion->system_mode) : "UNSPECIFIED";
    std::cout << "Preflight: group=" << args.group << " default_mode=" << group_cap.default_mode
              << " supported=" << join_modes(group_cap.supported_modes)
              << " bumpless=" << join_modes(group_cap.bumpless_modes)
              << " has_brake=" << (group_cap.has_brake ? "true" : "false") << " health=" << health
              << "\n";
    if (health == "ESTOP" || health == "FAULT" || health == "SAFE_STOP" || sys_mode == "ESTOP" ||
        sys_mode == "FAULT") {
      std::cout << "Skipped: robot health=" << health << " system_mode=" << sys_mode << "\n";
      return 0;
    }
    if (!args.allow_motion) {
      std::cout << "Dry run: pass --allow-motion to run mode transitions\n";
      return 0;
    }

    do_motion_cleanup = true;
    ArmController arm = bot->arm(args.group);
    arm.enable();
    // 阻尼模式（DAMPING）：输出与速度反向的阻尼力矩，适合无抱闸手臂手扶缓降。
    // 带抱闸手臂（如 H1 EYOU PHU）因高减速比本身已有较大阻尼感，通常不启用 DAMPING。
    const bool has_damp =
        std::find(group_cap.supported_modes.begin(), group_cap.supported_modes.end(), "DAMPING") !=
        group_cap.supported_modes.end();
    if (has_damp) {
      arm.enter_damping(2.5);
      const GroupStatus status = arm.status();
      std::cout << "Damping status: state=" << status.state
                << " active_mode=" << status.active_mode << "\n";
      arm.exit_damping();
    } else {
      std::cout << "Damping skipped: not supported on this group (has_brake="
                << (group_cap.has_brake ? "true" : "false") << ")\n";
    }
    // 零力矩模式（ZERO_TORQUE）：若支持在线无扰切换则演示。
    // 注意：带抱闸高减速比手臂在 ZERO_TORQUE 下仍有明显阻力；无抱闸手臂请人工扶稳避免下垂。
    const bool has_zt =
        std::find(group_cap.supported_modes.begin(), group_cap.supported_modes.end(),
                  "ZERO_TORQUE") != group_cap.supported_modes.end();
    const bool bumpless_zt =
        std::find(group_cap.bumpless_modes.begin(), group_cap.bumpless_modes.end(),
                  "ZERO_TORQUE") != group_cap.bumpless_modes.end();
    if (has_zt && bumpless_zt) {
      arm.switch_mode("ZERO_TORQUE");
      const GroupStatus zt_status = arm.status();
      std::cout << "Zero-torque status: state=" << zt_status.state
                << " active_mode=" << zt_status.active_mode << "\n";
      arm.stop();
    }
    // 示教模式（teach）：重力补偿 + 轻阻尼，方便人工拖动示教。
    arm.enter_teach(1.0);
    arm.exit_teach();
    // stop() 为柔和停机并停留在 HOLD 状态（不断使能）。
    arm.stop();
    std::cout << "Mode transitions complete\n";

    if (args.demo_estop_recovery) {
      // estop() 立即瞬断动力并锁存故障；clear_fault() 仅解除整机锁存，绝不自动重使能防止失控运动。
      bot->estop("example_demo");
      std::cout << "After estop: estop_latched=" << (bot->is_estopped() ? "true" : "false")
                << "\n";
      bot->clear_fault("example_recovery");
      const shidou::v1::RobotGlobalState recovered = bot->state();
      std::cout << "After clear_fault: health=" << system_health_name(recovered.system_health)
                << " ready=" << (bot->is_ready() ? "true" : "false") << "\n";
      // 若仅单个执行器组发生驱动故障或硬限位锁存（非整机急停），可使用组级 clear_fault()。
      const CommandResult grp_res = arm.clear_fault("example_group_recovery");
      std::cout << "After group clear_fault: ok=" << (grp_res.ok ? "true" : "false") << "\n";
    }
    return 0;
  // 按由具体到通用的顺序捕获异常，方便给出精准排查方向：
  } catch (const ProtocolMismatchError& err) {
    // 协议主版本不一致：对齐 SDK 与网关的 protocol_major。
    std::cerr << "Protocol mismatch (expected major " << err.expected_protocol_major()
              << "): " << err.what() << "\n";
    return 1;
  } catch (const TlsPinError& err) {
    // TLS 安全校验失败：请核对所连网关地址及证书配置。
    std::cerr << "TLS trust error: " << err.what() << "\n";
    return 1;
  } catch (const StatusError& err) {
    // 业务状态/权限错误：依据错误码与名称定位原因。
    std::cerr << "RPC error " << err.code() << " (" << err.name() << "): " << err.what() << "\n";
    return 1;
  } catch (const SdkError& err) {
    std::cerr << "SDK error: " << err.what() << "\n";
    return 1;
  } catch (const std::exception& err) {
    std::cerr << "Error: " << err.what() << "\n";
    return 1;
  }
}
