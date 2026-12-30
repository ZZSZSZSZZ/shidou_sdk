/**
 * @file 08_cartesian_and_presets.cpp
 * @brief 命名预设姿态与笛卡尔位姿控制（非抛异常返回码风格）。
 *
 * 适用场景：
 *   1. 演示使用 opt::throw_on_error(false) 关闭业务异常，通过 CommandResult::ok/code/message 判断结果；
 *   2. 演示 move_preset()（如 home / ready / park）与 move_pose()（基座坐标系末端位姿，单位 m）。
 *
 * 安全说明：
 *   - 默认空跑（dry run）：仅做只读预检，不会使能或运动。
 *   - 传入 --allow-motion 后才会真正执行预设姿态和笛卡尔位姿运动，请确认周边无障碍、急停在手边。
 *   - ScopeExit 确保退出或异常时自动安全失能（支持阻尼时先阻尼缓降）、释放租约并断开连接。
 *
 * 构建与运行（复制即用）：
 *   cmake --build build/host --target shidou_sdk_cpp_example_08_cartesian_and_presets
 *   ./build/host/bin/shidou_sdk_cpp_example_08_cartesian_and_presets gateway.local --group right_arm --preset home --allow-motion
 *
 * 退出码：0 = 成功 / 空跑 / 跳过；2 = 参数错误；1 = 使能失败或 SDK/运行错误。
 */

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <functional>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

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
  std::string preset = "home";
  bool allow_motion = false;
  bool help = false;
};

void print_help() {
  std::cout << "用法: 08_cartesian_and_presets [HOST] [--port PORT] [--group GROUP]\n"
            << "                               [--preset NAME] [--allow-motion]\n"
            << "\n使用非抛异常返回码风格（throw_on_error=false）执行命名预设姿态与笛卡尔位姿移动（默认空跑）。\n"
            << "\n参数说明:\n"
            << "  HOST              网关主机名或 IP（默认: 127.0.0.1）\n"
            << "  --port PORT       网关控制面 TLS 端口，范围 1..65535（默认: 7443）\n"
            << "  --group GROUP     目标手臂组: left_arm 或 right_arm（默认: left_arm）\n"
            << "  --preset NAME     命名预设姿态，如 home / ready / park（默认: home）\n"
            << "  --allow-motion    确认周边安全后真正执行预设姿态和笛卡尔位姿移动\n"
            << "  -h, --help        显示本帮助信息\n"
            << "\n使用示例:\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_08_cartesian_and_presets gateway.local\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_08_cartesian_and_presets gateway.local --group right_arm --preset home --allow-motion\n"
            << "\n退出码: 0=成功/空跑/跳过，2=参数错误，1=使能失败或运行错误\n";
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
    } else if (arg == "--preset") {
      if (i + 1 >= argc) {
        std::cerr << "Error: --preset requires a preset name\n";
        return false;
      }
      args.preset = argv[++i];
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

std::string upper(std::string value) {
  for (char& ch : value) {
    ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
  }
  return value;
}

bool is_terminal_state(const std::string& state) {
  return state == "SUCCEEDED" || state == "DONE" || state == "FAILED" ||
         state == "CANCELED" || state == "CANCELLED" || state == "ABORTED";
}

void wait_for_action(Robot& robot, const std::string& action_id, double timeout_s = 5.0) {
  if (action_id.empty()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    return;
  }
  const auto deadline =
      std::chrono::steady_clock::now() +
      std::chrono::milliseconds(static_cast<std::int64_t>(timeout_s * 1000.0));
  while (std::chrono::steady_clock::now() < deadline) {
    const CommandResult res = robot.action_status(action_id);
    // throw_on_error(false) 模式下不抛业务异常，需显式检查 res.ok。
    if (!res.ok) {
      std::cout << "Action status error (" << res.code << "): " << res.message << "\n";
      return;
    }
    std::string state =
        (res.data.is_object() && res.data.contains("state") && res.data.at("state").is_string())
            ? upper(res.data.at("state").as_string())
            : "";
    if (is_terminal_state(state)) {
      std::cout << "Action " << action_id << " finished: state=" << state << "\n";
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  std::cout << "Action " << action_id << " wait timed out after " << std::fixed
            << std::setprecision(1) << timeout_s << " s\n";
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
    // opt::throw_on_error(false)：业务调用失败时返回 CommandResult(ok=false)，不抛异常。
    auto bot = Robot::connect(options, opt::throw_on_error(false));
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
              (!group_cap.has_brake && supports_damping) ? arm.safe_disable(0.5, 3.0)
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
    if (health == "ESTOP" || health == "FAULT" || health == "SAFE_STOP" || sys_mode == "ESTOP" ||
        sys_mode == "FAULT") {
      std::cout << "Skipped: robot health=" << health << " system_mode=" << sys_mode << "\n";
      return 0;
    }
    std::cout << "Preflight: group=" << args.group << " preset=" << args.preset
              << " health=" << health << "\n";
    if (!args.allow_motion) {
      std::cout << "Dry run: pass --allow-motion to run preset and Cartesian move\n";
      return 0;
    }

    do_motion_cleanup = true;
    ArmController arm = bot->arm(args.group);
    const CommandResult en = arm.enable();
    if (!en.ok) {
      std::cerr << "Enable failed (" << en.code << "): " << en.message << "\n";
      return 1;
    }
    std::cout << "Enable: ok=true\n";

    // speed 为 0..1 的归一化速度比例；预设名称由机型模型文件定义。
    const CommandResult preset_res = arm.move_preset(args.preset, 0.3);
    std::cout << "Preset " << args.preset << ": ok=" << (preset_res.ok ? "true" : "false")
              << " code=" << preset_res.code
              << " action_id=" << (preset_res.action_id.empty() ? "-" : preset_res.action_id)
              << "\n";
    if (preset_res.ok) {
      wait_for_action(*bot, preset_res.action_id);
    }

    // 笛卡尔位姿使用基座右手坐标系（单位: 米 m）：x 向前、y 向左、z 向上；
    // 四元数 (qx, qy, qz, qw) = (0, 0, 0, 1) 表示无额外旋转。
    const double y_pos = (args.group == "left_arm") ? 0.15 : -0.15;
    const Pose pose{0.35, y_pos, 0.45, 0.0, 0.0, 0.0, 1.0};
    PoseMoveOptions pose_opts;
    pose_opts.speed = 0.3;
    const CommandResult pose_res = arm.move_pose(pose, pose_opts);
    std::cout << std::fixed << std::setprecision(2) << "Move pose (" << pose.x << ", " << pose.y
              << ", " << pose.z << "): ok=" << (pose_res.ok ? "true" : "false")
              << " code=" << pose_res.code
              << " action_id=" << (pose_res.action_id.empty() ? "-" : pose_res.action_id) << "\n";
    if (pose_res.ok) {
      wait_for_action(*bot, pose_res.action_id);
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
