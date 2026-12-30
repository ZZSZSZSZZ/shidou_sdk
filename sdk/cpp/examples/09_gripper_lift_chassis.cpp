/**
 * @file 09_gripper_lift_chassis.cpp
 * @brief 控制夹爪、升降推杆与差速底盘子系统（高层 Robot 接口）。
 *
 * 适用场景：
 *   演示三个非臂类子系统的控制方法与各自的安全收尾差异：
 *   - 夹爪（grippers）：支持 side="left"/"right"/"both" 开合，支持阻尼时优先 safe_disable()；
 *   - 升降推杆（lift）：高度单位为米（如 0.10 m），不支持 DAMPING / ZERO_TORQUE，直接 disable()；
 *   - 差速底盘（chassis）：250 ms 安全看门狗，须以低于 hold_ms 的周期续喂速度，结束先 stop() 再 disable()。
 *
 * 安全说明：
 *   - 默认空跑（dry run）：仅做只读预检，不运动。
 *   - 传入 --allow-motion 后才会驱动所选子系统；运行底盘前请确保车辆周边宽敞、急停在手边。
 *
 * 构建与运行（复制即用）：
 *   cmake --build build/host --target shidou_sdk_cpp_example_09_gripper_lift_chassis
 *   ./build/host/bin/shidou_sdk_cpp_example_09_gripper_lift_chassis gateway.local --subsystem all --allow-motion
 *
 * 退出码：0 = 成功 / 空跑 / 跳过；2 = 参数错误；1 = SDK/运行错误。
 */

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <functional>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>
#include <utility>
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
  std::string subsystem = "all";
  bool allow_motion = false;
  bool help = false;
};

void print_help() {
  std::cout << "用法: 09_gripper_lift_chassis [HOST] [--port PORT] [--subsystem NAME] [--allow-motion]\n"
            << "\n演示夹爪（gripper）、升降推杆（lift）与差速底盘（chassis）的控制与安全收尾（默认空跑）。\n"
            << "\n参数说明:\n"
            << "  HOST              网关主机名或 IP（默认: 127.0.0.1）\n"
            << "  --port PORT       网关控制面 TLS 端口，范围 1..65535（默认: 7443）\n"
            << "  --subsystem NAME  要测试的子系统: all / gripper / lift / chassis（默认: all）\n"
            << "  --allow-motion    确认周边安全后真正使能并驱动所选子系统\n"
            << "  -h, --help        显示本帮助信息\n"
            << "\n使用示例:\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_09_gripper_lift_chassis gateway.local\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_09_gripper_lift_chassis gateway.local --subsystem gripper --allow-motion\n"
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
    } else if (arg == "--port") {
      if (i + 1 >= argc || !parse_port(argv[++i], args.port)) {
        std::cerr << "Error: invalid --port value\n";
        return false;
      }
    } else if (arg == "--subsystem") {
      if (i + 1 >= argc) {
        std::cerr << "Error: --subsystem requires a name\n";
        return false;
      }
      args.subsystem = argv[++i];
      if (args.subsystem != "all" && args.subsystem != "gripper" && args.subsystem != "lift" &&
          args.subsystem != "chassis") {
        std::cerr << "Error: --subsystem must be all, gripper, lift or chassis\n";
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

std::string join_names(const std::vector<std::pair<std::string, RobotClient::GroupCapability>>& v) {
  std::string out;
  for (std::size_t i = 0; i < v.size(); ++i) {
    if (i > 0) {
      out += ", ";
    }
    out += v[i].first;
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
    std::vector<std::pair<std::string, RobotClient::GroupCapability>> enabled;
    // 按各子系统物理特性安全收尾：夹爪优先阻尼缓降；升降直接失能；底盘先 stop 再失能。
    ScopeExit exit_guard{[&] {
      for (const auto& entry : enabled) {
        const std::string& name = entry.first;
        const auto& cap = entry.second;
        try {
          if (name == "grippers") {
            const bool has_damp =
                std::find(cap.supported_modes.begin(), cap.supported_modes.end(), "DAMPING") !=
                cap.supported_modes.end();
            if (has_damp) {
              CommandResult r = bot->gripper().safe_disable(0.3, 2.5);
              if (!r.ok) {
                bot->gripper().disable(false);
              }
            } else {
              bot->gripper().disable(false);
            }
          } else if (name == "lift") {
            bot->lift().disable(false);
          } else if (name == "chassis") {
            bot->chassis().stop();
            bot->chassis().disable(false);
          }
        } catch (const std::exception& err) {
          std::cerr << "Warning: " << name << " cleanup failed: " << err.what() << "\n";
        }
      }
      try {
        bot->release_control();
      } catch (...) {
      }
      try {
        bot->close();
      } catch (...) {
      }
      std::cout << "Connection closed\n";
    }};

    const RobotClient::Capabilities caps = bot->capabilities();
    const shidou::v1::RobotGlobalState state = bot->state();
    const std::string health = system_health_name(state.system_health);
    const std::string sys_mode =
        state.motion.has_value() ? system_mode_name(state.motion->system_mode) : "UNSPECIFIED";
    if (health == "ESTOP" || health == "FAULT" || health == "SAFE_STOP" || sys_mode == "ESTOP" ||
        sys_mode == "FAULT") {
      std::cout << "Skipped: robot health=" << health << " system_mode=" << sys_mode << "\n";
      return 0;
    }
    // 根据当前机型变体过滤可用子系统（如无底盘变体自动跳过 chassis）。
    std::vector<std::string> wanted;
    if (args.subsystem == "all") {
      wanted = {"grippers", "lift", "chassis"};
    } else if (args.subsystem == "gripper") {
      wanted = {"grippers"};
    } else {
      wanted = {args.subsystem};
    }
    std::vector<std::pair<std::string, RobotClient::GroupCapability>> available;
    for (const std::string& name : wanted) {
      if (const auto cap = caps.group(name)) {
        available.emplace_back(name, *cap);
      }
    }
    if (available.empty()) {
      std::cout << "Skipped: none of the requested subsystems reported by the robot\n";
      return 0;
    }
    std::cout << "Preflight: available=" << join_names(available) << "\n";
    if (!args.allow_motion) {
      std::cout << "Dry run: pass --allow-motion to exercise subsystems\n";
      return 0;
    }

    for (const auto& entry : available) {
      const std::string& name = entry.first;
      if (name == "grippers") {
        // 夹爪支持 left / right / both。
        std::cout << "Gripper: enable -> open -> close\n";
        bot->gripper().enable();
        enabled.push_back(entry);
        GripperOptions gopts;
        gopts.side = "both";
        const CommandResult open_res = bot->gripper().open(gopts);
        std::cout << "  open: ok=" << (open_res.ok ? "true" : "false") << "\n";
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        const CommandResult close_res = bot->gripper().close(gopts);
        std::cout << "  close: ok=" << (close_res.ok ? "true" : "false") << "\n";
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
      } else if (name == "lift") {
        // 升降推杆不支持 DAMPING / ZERO_TORQUE；基于当前位置仅做 0.02 m（2 cm）相对微动，
        // 避免真机因绝对目标过低发生大幅下降。
        double target_h = 0.10;
        if (!entry.second.joints.empty() && state.motion.has_value()) {
          const auto& jcap = entry.second.joints.front();
          for (const auto& item : state.motion->joints) {
            if (item.joint_name == jcap.joint_name) {
              target_h = item.position + 0.02;
              if (jcap.soft_upper > jcap.soft_lower) {
                if (target_h > jcap.soft_upper) {
                  target_h = item.position - 0.02;
                }
                target_h = std::max(jcap.soft_lower, std::min(jcap.soft_upper, target_h));
              }
              break;
            }
          }
        }
        std::cout << "Lift: enable -> move_to(" << std::fixed << std::setprecision(3) << target_h
                  << " m)\n";
        bot->lift().enable();
        enabled.push_back(entry);
        const CommandResult res = bot->lift().move_to(target_h, 0.05);
        std::cout << "  move_to: ok=" << (res.ok ? "true" : "false") << "\n";
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
      } else if (name == "chassis") {
        // 底盘内置 250 ms 安全看门狗：每 100 ms 续喂一次（hold_ms = 250），超时自动停车。
        std::cout << "Chassis: enable -> 500 ms velocity stream -> stop\n";
        bot->chassis().enable();
        enabled.push_back(entry);
        for (int i = 0; i < 5; ++i) {
          bot->chassis().stream_velocity(0.05, 0.0, 250);
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        const CommandResult stop_res = bot->chassis().stop();
        std::cout << "  stop: ok=" << (stop_res.ok ? "true" : "false") << "\n";
      }
    }
    return 0;
  } catch (const SdkError& err) {
    std::cerr << "Error: " << err.what() << "\n";
    return 1;
  } catch (const std::exception& err) {
    std::cerr << "Error: " << err.what() << "\n";
    return 1;
  }
}
