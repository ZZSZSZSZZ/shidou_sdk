/**
 * @file 11_impedance_and_servo.cpp
 * @brief 柔顺阻抗流式控制、笛卡尔实时伺服与多路点轨迹示例。
 *
 * 适用场景：
 *   通过 --mode 演示三种进阶高层运动接口：
 *   - joints（默认）：set_impedance() 设置会话级 MIT 刚度/阻尼与重力补偿，
 *     以 50 Hz（20 ms）调用 stream_joints() 余弦平滑微动首关节，结束后 clear_impedance()。
 *   - servo：enter_servo() 后以 20 Hz（50 ms）连续刷新末端微幅轨迹，适合遥操作/视觉伺服。
 *   - waypoints：下发带融合半径的多路点轨迹 move_waypoints()，并查询 active_actions()。
 *
 * 安全说明：
 *   - 默认空跑（dry run）：仅以只读方式做预检，不会使能或运动。
 *   - 传入 --allow-motion 后才会使能手臂并执行运动，运行前请确认周边安全、急停在手边。
 *   - 无抱闸手臂且支持阻尼时先阻尼缓降；带抱闸手臂直接 disable() 自动抱闸锁止。
 *
 * 构建与运行（复制即用）：
 *   cmake --build build/host --target shidou_sdk_cpp_example_11_impedance_and_servo
 *   ./build/host/bin/shidou_sdk_cpp_example_11_impedance_and_servo gateway.local --mode joints --allow-motion
 *   ./build/host/bin/shidou_sdk_cpp_example_11_impedance_and_servo gateway.local --mode servo --allow-motion
 *   ./build/host/bin/shidou_sdk_cpp_example_11_impedance_and_servo gateway.local --mode waypoints --allow-motion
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
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "shidou_sdk/errors.hpp"
#include "shidou_sdk/robot.hpp"

using namespace shidou::sdk;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMaxDeltaRad = 0.2;
constexpr int kJointStreamFrames = 25;
constexpr int kJointStreamDtMs = 20;  // 50 Hz 下发周期（20 ms）
constexpr int kServoFrames = 10;
constexpr int kServoDtMs = 50;  // 20 Hz 笛卡尔伺服刷新周期（50 ms）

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
  std::string mode = "joints";
  double delta = 0.03;
  bool allow_motion = false;
  bool help = false;
};

void print_help() {
  std::cout << "用法: 11_impedance_and_servo [HOST] [--port PORT] [--group GROUP]\n"
            << "                             [--mode joints|servo|waypoints]\n"
            << "                             [--delta RAD] [--allow-motion]\n"
            << "\n演示会话级阻抗流式关节控制、笛卡尔实时伺服与多路点融合轨迹（默认空跑）。\n"
            << "\n参数说明:\n"
            << "  HOST              网关主机名或 IP（默认: 127.0.0.1）\n"
            << "  --port PORT       网关控制面 TLS 端口，范围 1..65535（默认: 7443）\n"
            << "  --group GROUP     目标手臂组: left_arm 或 right_arm（默认: left_arm）\n"
            << "  --mode MODE       演示子模式: joints / servo / waypoints（默认: joints）\n"
            << "  --delta RAD       joints 模式下首关节微动幅值（rad），范围 (0, 0.2]（默认: 0.03）\n"
            << "  --allow-motion    确认周边安全后真正使能手臂并执行运动演示\n"
            << "  -h, --help        显示本帮助信息\n"
            << "\n使用示例:\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_11_impedance_and_servo gateway.local\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_11_impedance_and_servo gateway.local --mode joints --allow-motion\n"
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
      if (args.group != "left_arm" && args.group != "right_arm") {
        std::cerr << "Error: --group must be left_arm or right_arm\n";
        return false;
      }
    } else if (arg == "--mode") {
      if (i + 1 >= argc) {
        std::cerr << "Error: --mode requires a mode name\n";
        return false;
      }
      args.mode = argv[++i];
      if (args.mode != "joints" && args.mode != "servo" && args.mode != "waypoints") {
        std::cerr << "Error: --mode must be joints, servo or waypoints\n";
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

bool is_terminal_state(const std::string& state) {
  return state == "SUCCEEDED" || state == "DONE" || state == "FAILED" ||
         state == "CANCELED" || state == "CANCELLED" || state == "ABORTED";
}

double clamp_gain(double default_val, double max_val, double scale, double fallback) {
  const double base = default_val > 0.0 ? default_val : fallback;
  const double scaled = base * scale;
  return max_val > 0.0 ? std::min(scaled, max_val) : scaled;
}

void wait_for_action(Robot& robot, const std::string& action_id, double timeout_s = 5.0) {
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
    const std::string state =
        (res.data.is_object() && res.data.contains("state") && res.data.at("state").is_string())
            ? upper(res.data.at("state").as_string())
            : "";
    if (is_terminal_state(state)) {
      std::cout << "Action " << action_id << " finished: state=" << state << "\n";
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  std::cout << "Action " << action_id << " wait timed out after " << timeout_s << " s\n";
}

void run_joints_demo(ArmController& arm, const RobotClient::GroupCapability& group_cap,
                     const shidou::v1::RobotGlobalState& state, double delta) {
  std::vector<const RobotClient::JointCapability*> joint_caps;
  for (const auto& j : group_cap.joints) {
    if (!j.joint_name.empty()) {
      joint_caps.push_back(&j);
    }
  }
  if (!state.motion.has_value() || joint_caps.empty()) {
    std::cout << "Skipped: no joint state available\n";
    return;
  }
  std::vector<std::string> joint_names;
  std::vector<double> current;
  for (const auto* j : joint_caps) {
    const auto it = std::find_if(state.motion->joints.begin(), state.motion->joints.end(),
                                 [&](const shidou::v1::ActuatorFeedbackItem& item) {
                                   return item.joint_name == j->joint_name;
                                 });
    if (it == state.motion->joints.end()) {
      std::cout << "Skipped: joint " << j->joint_name << " is missing from state\n";
      return;
    }
    joint_names.push_back(j->joint_name);
    current.push_back(it->position);
  }
  const auto& first = *joint_caps.front();
  double target = current.front() + delta;
  if (!first.continuous && first.soft_upper > first.soft_lower) {
    if (target > first.soft_upper) {
      target = current.front() - delta;
    }
    target = std::max(first.soft_lower, std::min(first.soft_upper, target));
  }
  // 以模型默认 MIT 增益的 60% 构造柔顺阻抗参数，并严格钳位至设备上报上限之内。
  ArmImpedance impedance;
  impedance.gravity_comp = true;
  std::vector<double> max_vel;
  std::vector<double> max_accel;
  for (const auto* j : joint_caps) {
    impedance.kp.push_back(clamp_gain(j->default_mit_kp, j->mit_kp_max, 0.6, 30.0));
    impedance.kd.push_back(clamp_gain(j->default_mit_kd, j->mit_kd_max, 0.6, 1.5));
    max_vel.push_back(std::min(j->max_vel > 0.0 ? j->max_vel : 0.3, 0.3));
    max_accel.push_back(std::min(j->default_accel > 0.0 ? j->default_accel : 1.0, 1.0));
  }
  // 会话级阻抗设置会自动合并到后续 stream_joints() / move_joints() 调用中。
  arm.set_impedance(impedance);
  ScopeExit clear_imp{[&] { arm.clear_impedance(); }};
  for (int i = 1; i <= kJointStreamFrames; ++i) {
    const double alpha = 0.5 * (1.0 - std::cos(kPi * static_cast<double>(i) / kJointStreamFrames));
    std::vector<double> cmd = current;
    cmd.front() = current.front() + (target - current.front()) * alpha;
    JointMoveOptions opts;
    opts.joint_names = joint_names;
    opts.max_vel = max_vel;
    opts.max_accel = max_accel;
    opts.duration_s = 0.04;
    arm.stream_joints(cmd, opts);
    std::this_thread::sleep_for(std::chrono::milliseconds(kJointStreamDtMs));
  }
  for (int i = 1; i <= kJointStreamFrames; ++i) {
    const double alpha = 0.5 * (1.0 + std::cos(kPi * static_cast<double>(i) / kJointStreamFrames));
    std::vector<double> cmd = current;
    cmd.front() = current.front() + (target - current.front()) * alpha;
    JointMoveOptions opts;
    opts.joint_names = joint_names;
    opts.max_vel = max_vel;
    opts.max_accel = max_accel;
    opts.duration_s = 0.04;
    arm.stream_joints(cmd, opts);
    std::this_thread::sleep_for(std::chrono::milliseconds(kJointStreamDtMs));
  }
  arm.stop();
  std::cout << "Joint streaming complete: frames=" << (kJointStreamFrames * 2)
            << " (round-trip)\n";
}

void run_servo_demo(ArmController& arm, const std::string& group_name) {
  const double y_pos = (group_name == "left_arm") ? 0.15 : -0.15;
  // 进入笛卡尔实时伺服时限制线速度（0.15 m/s）与角速度（0.5 rad/s）上限。
  arm.enter_servo("", 0.15, 0.5);
  ScopeExit exit_servo{[&] {
    try {
      arm.exit_servo("");
    } catch (...) {
    }
  }};
  for (int i = 1; i <= kServoFrames; ++i) {
    const double offset_z = 0.01 * std::sin(2.0 * kPi * static_cast<double>(i) / kServoFrames);
    arm.stream_pose(Pose{0.35, y_pos, 0.45 + offset_z, 0.0, 0.0, 0.0, 1.0}, "base_link",
                    "", 0.3);
    std::this_thread::sleep_for(std::chrono::milliseconds(kServoDtMs));
  }
  std::cout << "Cartesian servo complete: frames=" << kServoFrames << "\n";
}

void run_waypoints_demo(Robot& robot, ArmController& arm, const std::string& group_name) {
  const double y_pos = (group_name == "left_arm") ? 0.15 : -0.15;
  std::vector<Waypoint> waypoints;
  waypoints.push_back(Waypoint{Pose{0.35, y_pos, 0.45, 0.0, 0.0, 0.0, 1.0}, 0.01, 0.3});
  waypoints.push_back(Waypoint{Pose{0.35, y_pos, 0.48, 0.0, 0.0, 0.0, 1.0}, 0.01, 0.3});
  const CommandResult res = arm.move_waypoints(waypoints);
  std::cout << "Waypoints: ok=" << (res.ok ? "true" : "false")
            << " action_id=" << (res.action_id.empty() ? "-" : res.action_id) << "\n";
  const CommandResult active = robot.active_actions();
  std::size_t count = 0;
  if (active.data.is_object() && active.data.contains("actions") &&
      active.data.at("actions").is_array()) {
    count = active.data.at("actions").size();
  }
  std::cout << "Active actions: " << count << "\n";
  wait_for_action(robot, res.action_id);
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
        // 无抱闸手臂且支持阻尼时先阻尼缓降；带抱闸手臂直接 disable() 自动锁止。
        try {
          ArmController arm = bot->arm(args.group);
          const bool has_damp =
              std::find(group_cap.supported_modes.begin(), group_cap.supported_modes.end(),
                        "DAMPING") != group_cap.supported_modes.end();
          CommandResult res =
              (!group_cap.has_brake && has_damp) ? arm.safe_disable(0.5, 3.0) : arm.disable(false);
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
    std::cout << "Preflight: group=" << args.group << " demo=" << args.mode
              << " default_mode=" << group_cap.default_mode
              << " has_brake=" << (group_cap.has_brake ? "true" : "false") << " health=" << health
              << "\n";
    if (health == "ESTOP" || health == "FAULT" || health == "SAFE_STOP" || sys_mode == "ESTOP" ||
        sys_mode == "FAULT") {
      std::cout << "Skipped: robot health=" << health << " system_mode=" << sys_mode << "\n";
      return 0;
    }
    if (!args.allow_motion) {
      std::cout << "Dry run: pass --allow-motion to run " << args.mode << " demo\n";
      return 0;
    }

    do_motion_cleanup = true;
    ArmController arm = bot->arm(args.group);
    arm.enable();
    if (args.mode == "joints") {
      run_joints_demo(arm, group_cap, state, args.delta);
    } else if (args.mode == "servo") {
      run_servo_demo(arm, args.group);
    } else {
      run_waypoints_demo(*bot, arm, args.group);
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
