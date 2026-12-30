/**
 * @file 06_robot_motion.cpp
 * @brief 使用高层 Robot 门面安全微动机械臂单关节（推荐业务层写法）。
 *
 * 适用场景：
 *   常规业务开发推荐参考本例：自动管理租约与续租，无需手写底层 RPC JSON。
 *   完整流程：只读预检 -> enable() -> move_joints() -> 轮询 action_id -> safe_disable()。
 *   如需 50 Hz 高频直控单电机或自定义租约，请参考 07_lease_actuators.cpp。
 *
 * 安全说明：
 *   - 默认空跑（dry run）：仅以只读方式做预检，不会使能或运动。
 *   - 传入 --allow-motion 后才会微动首关节（默认 0.03 rad ≈ 1.7°，上限 0.2 rad），
 *     并在软限位 [soft_lower, soft_upper] 内自动反向/钳位防撞限位。
 *   - 运行前请确认工作空间安全、急停开关在手边。
 *   - ScopeExit 确保退出或异常时优先 safe_disable()（保护无抱闸手臂）、释放租约并断开连接。
 *
 * 构建与运行（复制即用）：
 *   cmake --build build/host --target shidou_sdk_cpp_example_06_robot_motion
 *   ./build/host/bin/shidou_sdk_cpp_example_06_robot_motion gateway.local
 *   ./build/host/bin/shidou_sdk_cpp_example_06_robot_motion gateway.local --group right_arm --delta 0.03 --allow-motion
 *
 * 退出码：0 = 成功 / 空跑 / 跳过；2 = 参数错误；1 = SDK/运行错误。
 */

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <functional>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "shidou_sdk/errors.hpp"
#include "shidou_sdk/robot.hpp"

using namespace shidou::sdk;

namespace {

constexpr double kMaxDeltaRad = 0.2;
const char* const kPositionModes[] = {"CSP", "MIT", "PP"};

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
  double delta = 0.03;
  bool allow_motion = false;
  bool help = false;
};

void print_help() {
  std::cout << "用法: 06_robot_motion [HOST] [--port PORT] [--group GROUP]\n"
            << "                      [--delta RAD] [--allow-motion]\n"
            << "\n使用高层 Robot 接口将指定手臂的首关节微动一小段距离（默认空跑，不运动）。\n"
            << "\n参数说明:\n"
            << "  HOST              网关主机名或 IP（默认: 127.0.0.1）\n"
            << "  --port PORT       网关控制面 TLS 端口，范围 1..65535（默认: 7443）\n"
            << "  --group GROUP     目标手臂组: left_arm、right_arm 或 dual_arm（默认: left_arm）\n"
            << "  --delta RAD       首关节相对偏移量（弧度 rad），范围 (0, 0.2]（默认: 0.03，约 1.7°）\n"
            << "  --allow-motion    确认周边安全后真正使能并移动手臂\n"
            << "  -h, --help        显示本帮助信息\n"
            << "\n使用示例:\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_06_robot_motion gateway.local\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_06_robot_motion gateway.local --group right_arm --delta 0.03 --allow-motion\n"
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

bool parse_delta(const std::string& text, double& out) {
  char* end = nullptr;
  const double value = std::strtod(text.c_str(), &end);
  if (end == text.c_str() || *end != '\0' || !(value > 0.0 && value <= kMaxDeltaRad)) {
    return false;
  }
  out = value;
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
    } else if (arg == "--delta") {
      if (i + 1 >= argc || !parse_delta(argv[++i], args.delta)) {
        std::cerr << "Error: invalid --delta value (must be in (0, 0.2])\n";
        return false;
      }
    } else if (arg == "--group") {
      if (i + 1 >= argc) {
        std::cerr << "Error: --group requires a group name\n";
        return false;
      }
      args.group = argv[++i];
      if (args.group != "left_arm" && args.group != "right_arm" && args.group != "dual_arm") {
        std::cerr << "Error: --group must be left_arm, right_arm, or dual_arm\n";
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

std::string upper(std::string value) {
  for (char& ch : value) {
    ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
  }
  return value;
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

std::optional<std::string> select_mode(const RobotClient::GroupCapability& group) {
  // 优先选用设备默认位置模式；否则按 CSP / MIT / PP 顺序兜底。
  const auto has = [&](const std::string& candidate) {
    return std::find(group.supported_modes.begin(), group.supported_modes.end(), candidate) !=
           group.supported_modes.end();
  };
  const std::string default_mode = upper(group.default_mode);
  if ((default_mode == "CSP" || default_mode == "MIT" || default_mode == "PP") &&
      has(default_mode)) {
    return default_mode;
  }
  for (const char* candidate : kPositionModes) {
    if (has(candidate)) {
      return std::string(candidate);
    }
  }
  return std::nullopt;
}

bool is_terminal_state(const std::string& state) {
  return state == "SUCCEEDED" || state == "DONE" || state == "FAILED" ||
         state == "CANCELED" || state == "CANCELLED" || state == "ABORTED";
}

void wait_for_action(Robot& robot, const std::string& action_id, double timeout_s = 5.0) {
  // move_joints() 返回异步 action_id；轮询直至进入终态或超时。
  if (action_id.empty()) {
    std::cout << "Action id not returned (simulated/sync); waiting 0.5 s\n";
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    return;
  }
  const auto deadline =
      std::chrono::steady_clock::now() +
      std::chrono::milliseconds(static_cast<std::int64_t>(timeout_s * 1000.0));
  while (std::chrono::steady_clock::now() < deadline) {
    const CommandResult res = robot.action_status(action_id);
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

void cleanup(Robot& robot, const std::string& group_name,
             const RobotClient::GroupCapability& group_cap) {
  // 安全收尾顺序：失能 -> 释放控制租约 -> 关闭连接。
  // 无抱闸手臂（如 S1 灵足）且支持 DAMPING 时，safe_disable() 会先阻尼缓降避免掉臂；
  // 带抱闸手臂（has_brake = true，如 H1 EYOU PHU）disable() 会自动抱闸锁止。
  try {
    ArmController arm = robot.arm(group_name);
    const bool supports_damping =
        std::find(group_cap.supported_modes.begin(), group_cap.supported_modes.end(),
                  "DAMPING") != group_cap.supported_modes.end();
    CommandResult result;
    bool disable_attempted = false;
    if (!group_cap.has_brake && supports_damping) {
      try {
        result = arm.safe_disable(1.0, 3.0);
        disable_attempted = true;
      } catch (const std::exception&) {
        disable_attempted = false;
      }
    }
    if (!disable_attempted || !result.ok) {
      result = arm.disable(false);
    }
    std::cout << "Disable: ok=" << (result.ok ? "true" : "false") << "\n";
  } catch (const std::exception& err) {
    std::cerr << "Warning: disable failed: " << err.what() << "\n";
  }
  try {
    robot.release_control(group_name);
  } catch (const std::exception& err) {
    std::cerr << "Warning: release failed: " << err.what() << "\n";
  }
  try {
    robot.close();
  } catch (const std::exception& err) {
    std::cerr << "Warning: close failed: " << err.what() << "\n";
  }
  std::cout << "Connection closed\n";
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
    // 未传 --allow-motion 时强制只读连接，避免误触发运动。
    options.connect.read_only = !args.allow_motion;
    auto bot = Robot::connect(options);
    bool do_motion_cleanup = false;
    RobotClient::GroupCapability group_cap;
    ScopeExit exit_guard{[&] {
      if (do_motion_cleanup) {
        cleanup(*bot, args.group, group_cap);
      } else {
        try {
          bot->close();
        } catch (...) {
        }
        std::cout << "Connection closed\n";
      }
    }};

    // 预检：确认目标组存在、整机未处于急停/故障/安全停机态、且存在可用位置模式。
    const RobotClient::Capabilities caps = bot->capabilities();
    const auto found = caps.group(args.group);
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
    const auto mode = select_mode(group_cap);
    if (!mode.has_value()) {
      std::cout << "Skipped: group " << args.group << " supports none of CSP, MIT, PP\n";
      return 0;
    }
    std::cout << "Preflight: group=" << args.group << " mode=" << *mode
              << " supported=" << join_modes(group_cap.supported_modes)
              << " has_brake=" << (group_cap.has_brake ? "true" : "false") << "\n";
    if (!args.allow_motion) {
      std::cout << "Dry run: pass --allow-motion to enable and move the arm\n";
      return 0;
    }

    do_motion_cleanup = true;
    ArmController arm = bot->arm(args.group);
    std::cout << "Connected to " << bot->sn() << " as " << bot->role() << "\n";
    // 托管租约绝不会自动上电，必须显式调用 enable()。
    const CommandResult enable_res = arm.enable(*mode);
    std::cout << "Enable: ok=" << (enable_res.ok ? "true" : "false") << "\n";
    if (!enable_res.ok) {
      return 0;
    }

    std::vector<const RobotClient::JointCapability*> joint_caps;
    for (const auto& joint : group_cap.joints) {
      if (!joint.joint_name.empty()) {
        joint_caps.push_back(&joint);
      }
    }
    if (!state.motion.has_value() || joint_caps.empty()) {
      std::cout << "Skipped: no joint state available\n";
      return 0;
    }
    std::vector<std::string> joint_names;
    std::vector<double> current;
    for (const auto* joint : joint_caps) {
      const auto it = std::find_if(state.motion->joints.begin(), state.motion->joints.end(),
                                   [&](const shidou::v1::ActuatorFeedbackItem& item) {
                                     return item.joint_name == joint->joint_name;
                                   });
      if (it == state.motion->joints.end()) {
        std::cout << "Skipped: joint " << joint->joint_name << " is missing from state\n";
        return 0;
      }
      joint_names.push_back(joint->joint_name);
      current.push_back(it->position);
    }
    // 基于当前实际位置计算微幅目标：单臂微动首关节；dual_arm 同步微动左右首关节（0 与 7）。
    std::vector<std::size_t> indices = {0};
    if (args.group == "dual_arm" && joint_caps.size() >= 14) {
      indices.push_back(7);
    }
    std::vector<double> targets = current;
    std::string moved_desc;
    std::string returned_desc;
    for (std::size_t idx : indices) {
      const RobotClient::JointCapability& jc = *joint_caps[idx];
      double tgt = current[idx] + args.delta;
      if (!jc.continuous && jc.soft_upper > jc.soft_lower) {
        if (tgt > jc.soft_upper) {
          tgt = current[idx] - args.delta;
        }
        tgt = std::max(jc.soft_lower, std::min(jc.soft_upper, tgt));
      }
      if (std::fabs(tgt - current[idx]) < 1e-9) {
        std::cout << "Skipped: target equals current position for " << joint_names[idx] << "\n";
        return 0;
      }
      targets[idx] = tgt;
      if (!moved_desc.empty()) {
        moved_desc += ", ";
        returned_desc += ", ";
      }
      std::ostringstream oss;
      oss << joint_names[idx] << "(" << std::fixed << std::setprecision(4) << std::showpos
          << (tgt - current[idx]) << " rad)";
      moved_desc += oss.str();
      returned_desc += joint_names[idx];
    }
    // 采用保守的速度与加速度上限，保证演示动作平稳可控。
    JointMoveOptions move;
    move.joint_names = joint_names;
    for (const auto* joint : joint_caps) {
      move.max_vel.push_back(std::min(joint->max_vel > 0.0 ? joint->max_vel : 0.3, 0.3));
      move.max_accel.push_back(
          std::min(joint->default_accel > 0.0 ? joint->default_accel : 1.0, 1.0));
    }
    move.duration_s = 1.0;
    std::cout << "Moving " << moved_desc << " with mode " << *mode << "\n";
    const CommandResult move_res = arm.move_joints(targets, move);
    std::cout << "Move: ok=" << (move_res.ok ? "true" : "false")
              << " action_id=" << (move_res.action_id.empty() ? "-" : move_res.action_id) << "\n";
    wait_for_action(*bot, move_res.action_id);
    if (move_res.ok) {
      std::cout << "Returning " << returned_desc << " to start position\n";
      const CommandResult return_res = arm.move_joints(current, move);
      std::cout << "Return: ok=" << (return_res.ok ? "true" : "false")
                << " action_id=" << (return_res.action_id.empty() ? "-" : return_res.action_id)
                << "\n";
      wait_for_action(*bot, return_res.action_id);
    }
    const GroupStatus status = arm.status();
    std::cout << "Status: state=" << status.state << " active_mode=" << status.active_mode
              << " fault_code=" << status.fault_code << "\n";
    return 0;
  } catch (const SdkError& err) {
    std::cerr << "Error: " << err.what() << "\n";
    return 1;
  } catch (const std::exception& err) {
    std::cerr << "Error: " << err.what() << "\n";
    return 1;
  }
}
