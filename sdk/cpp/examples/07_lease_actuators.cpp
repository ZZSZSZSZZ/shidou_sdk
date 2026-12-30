/**
 * @file 07_lease_actuators.cpp
 * @brief 使用底层 RobotClient 在非托管租约下以 50 Hz 流式直控执行器（进阶示例）。
 *
 * 适用场景：
 *   高频轨迹流、遥操作、自定义阻抗/力矩控制律或需要精确管理租约作用域时使用。
 *   关键要点：
 *   1. 直控执行器（send_actuators）必须使用非托管租约（delegated = false）；
 *   2. ttl_ms = 1500 配 renew_interval_s = 0.3：后台每 300 ms 续租，断网超时自动失能防止失控运动；
 *   3. 正交两轴参数：MotionLimits（安全限幅）+ ActuatorTarget::mit/csp/pp（模式目标）；
 *   4. 50 Hz（20 ms 周期）往返余弦插值流式下发（去 → 回原位），稳居 100 ms 手臂安全看门狗窗口内。
 *
 * 安全说明：
 *   - 默认空跑（dry run）：仅做只读预检，不申请租约、不使能电机。
 *   - 传入 --allow-motion 后才会使能并下发目标流，运行前请确保周边安全且急停在手边。
 *   - ScopeExit 保证退出或异常时优先切 DAMPING 缓降 0.3 s，再失能并释放租约。
 *
 * 构建与运行（复制即用）：
 *   cmake --build build/host --target shidou_sdk_cpp_example_07_lease_actuators
 *   ./build/host/bin/shidou_sdk_cpp_example_07_lease_actuators gateway.local --group right_arm --delta 0.03 --allow-motion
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
#include <string>
#include <thread>
#include <vector>

#include "shidou_sdk/client.hpp"
#include "shidou_sdk/errors.hpp"

using namespace shidou::sdk;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kMaxDeltaRad = 0.2;
constexpr int kStreamSteps = 50;
constexpr int kStreamDtMs = 20;  // 50 Hz 下发周期（20 ms），稳居手臂 100 ms 安全看门狗窗口内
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
  std::string mode;
  double delta = 0.03;
  bool allow_motion = false;
  bool help = false;
};

void print_help() {
  std::cout << "用法: 07_lease_actuators [HOST] [--port PORT] [--group GROUP]\n"
            << "                         [--mode MODE] [--delta RAD] [--allow-motion]\n"
            << "\n使用底层 RobotClient 在显式非托管租约下以 50 Hz 流式直控执行器（默认空跑）。\n"
            << "\n参数说明:\n"
            << "  HOST              网关主机名或 IP（默认: 127.0.0.1）\n"
            << "  --port PORT       网关控制面 TLS 端口，范围 1..65535（默认: 7443）\n"
            << "  --group GROUP     目标手臂组: left_arm 或 right_arm（默认: left_arm）\n"
            << "  --mode MODE       显式指定控制模式: MIT / CSP / PP（默认按设备 default_mode 选择）\n"
            << "  --delta RAD       首关节相对偏移量（弧度 rad），范围 (0, 0.2]（默认: 0.03）\n"
            << "  --allow-motion    确认周边安全后真正申请租约、使能并流式下发目标\n"
            << "  -h, --help        显示本帮助信息\n"
            << "\n使用示例:\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_07_lease_actuators gateway.local\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_07_lease_actuators gateway.local --group right_arm --mode MIT --delta 0.03 --allow-motion\n"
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
    } else if (arg == "--mode") {
      if (i + 1 >= argc) {
        std::cerr << "Error: --mode requires a mode name\n";
        return false;
      }
      std::string value = argv[++i];
      for (char& ch : value) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
      }
      if (value != "MIT" && value != "CSP" && value != "PP") {
        std::cerr << "Error: --mode must be MIT, CSP or PP\n";
        return false;
      }
      args.mode = value;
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

double positive_or(double value, double fallback) { return value > 0.0 ? value : fallback; }

double mit_gain(double default_value, double max_value, double fallback) {
  // 按设备上报的 mit_kp_max / mit_kd_max 钳位默认增益，避免越界。
  const double value = positive_or(default_value, fallback);
  return max_value > 0.0 ? std::min(value, max_value) : value;
}

void stream_target(RobotClient& client, const LeaseGuard& lease, const std::string& group_name,
                   const RobotClient::GroupCapability& group_cap, const std::string& mode,
                   double delta) {
  const shidou::v1::RobotGlobalState state = client.get_global_state();
  std::vector<const RobotClient::JointCapability*> joint_caps;
  for (const auto& joint : group_cap.joints) {
    if (!joint.joint_name.empty()) {
      joint_caps.push_back(&joint);
    }
  }
  if (!state.motion.has_value() || joint_caps.empty()) {
    std::cout << "Skipped: no joint state available\n";
    return;
  }
  const auto& motion = *state.motion;
  for (const auto* joint : joint_caps) {
    const auto it = std::find_if(motion.joints.begin(), motion.joints.end(),
                                 [&](const shidou::v1::ActuatorFeedbackItem& item) {
                                   return item.joint_name == joint->joint_name;
                                 });
    if (it == motion.joints.end()) {
      std::cout << "Skipped: joint " << joint->joint_name << " is missing from state\n";
      return;
    }
  }
  const RobotClient::JointCapability& first = *joint_caps.front();
  const auto first_it = std::find_if(motion.joints.begin(), motion.joints.end(),
                                     [&](const shidou::v1::ActuatorFeedbackItem& item) {
                                       return item.joint_name == first.joint_name;
                                     });
  const double start = first_it->position;
  double target = start + delta;
  if (!first.continuous && first.soft_upper > first.soft_lower) {
    if (target > first.soft_upper) {
      target = start - delta;
    }
    target = std::max(first.soft_lower, std::min(first.soft_upper, target));
  }
  if (std::fabs(target - start) < 1e-9) {
    std::cout << "Skipped: target equals current position\n";
    return;
  }
  // 正交两轴设计：MotionLimits 统一描述安全限幅，与具体控制模式目标解耦。
  const std::uint32_t motor_id = first.motor_id > 0 ? first.motor_id : 1;
  RobotClient::MotionLimits limits;
  limits.max_vel = std::min(positive_or(first.max_vel, 0.3), 0.3);
  limits.max_accel = std::min(positive_or(first.default_accel, 1.0), 1.0);
  limits.max_torque = std::min(positive_or(first.max_torque, 5.0), 5.0);

  if (mode == "PP") {
    // PP 为驱动器本地轮廓位置模式：去程与返程各下发一次目标与限幅。
    std::cout << "Sending PP target for motor " << motor_id << " (" << first.joint_name
              << "): " << std::fixed << std::setprecision(4) << target << " rad\n";
    client.send_actuators(lease, group_name,
                          {RobotClient::ActuatorTarget::pp(motor_id, target, limits)});
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    std::cout << "Returning PP target for motor " << motor_id << " (" << first.joint_name
              << "): " << std::fixed << std::setprecision(4) << start << " rad\n";
    client.send_actuators(lease, group_name,
                          {RobotClient::ActuatorTarget::pp(motor_id, start, limits)});
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
  } else {
    // MIT / CSP 为周期流式模式：使用往返余弦插值以 50 Hz 平滑刷新。
    const double kp = mit_gain(first.default_mit_kp, first.mit_kp_max, 40.0);
    const double kd = mit_gain(first.default_mit_kd, first.mit_kd_max, 1.0);
    if (mode == "MIT") {
      std::cout << std::fixed << std::setprecision(2) << "MIT gains: kp=" << kp << " kd=" << kd
                << "\n";
    }
    std::cout << "Streaming " << kStreamSteps << " " << mode
              << " frames per leg (round-trip) at 50 Hz for motor " << motor_id << " ("
              << first.joint_name << "): " << std::fixed << std::setprecision(4) << start
              << " -> " << target << " -> " << start << " rad\n";
    for (int i = 1; i <= kStreamSteps; ++i) {
      const double alpha = 0.5 * (1.0 - std::cos(kPi * static_cast<double>(i) / kStreamSteps));
      const double pos = start + (target - start) * alpha;
      const auto item =
          mode == "MIT"
              ? RobotClient::ActuatorTarget::mit(motor_id, pos, kp, kd, 0.0, 0.0, limits)
              : RobotClient::ActuatorTarget::csp(motor_id, pos, 0.0, 0.0, limits);
      client.send_actuators(lease, group_name, {item});
      std::this_thread::sleep_for(std::chrono::milliseconds(kStreamDtMs));
    }
    for (int i = 1; i <= kStreamSteps; ++i) {
      const double alpha = 0.5 * (1.0 + std::cos(kPi * static_cast<double>(i) / kStreamSteps));
      const double pos = start + (target - start) * alpha;
      const auto item =
          mode == "MIT"
              ? RobotClient::ActuatorTarget::mit(motor_id, pos, kp, kd, 0.0, 0.0, limits)
              : RobotClient::ActuatorTarget::csp(motor_id, pos, 0.0, 0.0, limits);
      client.send_actuators(lease, group_name, {item});
      std::this_thread::sleep_for(std::chrono::milliseconds(kStreamDtMs));
    }
  }
  const shidou::v1::RobotGlobalState after = client.get_global_state();
  if (after.motion.has_value()) {
    for (const auto& group : after.motion->groups) {
      if (group.group_name == group_name) {
        std::cout << "Group: " << group.group_name << " state=" << group_state_name(group.state)
                  << " active_mode=" << control_mode_name(group.active_mode) << "\n";
        break;
      }
    }
  }
}

void cleanup_lease(RobotClient& client, LeaseGuard& lease, const std::string& group_name,
                   const RobotClient::GroupCapability& group_cap, const std::string& mode) {
  // 无抱闸手臂且支持在线无扰切阻尼（或当前已处 MIT）时，先切 DAMPING 缓降 300 ms 再失能。
  // 带抱闸手臂（has_brake = true）disable() 会自动抱闸锁止。
  const bool has_damp = std::find(group_cap.supported_modes.begin(),
                                  group_cap.supported_modes.end(), "DAMPING") !=
                        group_cap.supported_modes.end();
  const bool bumpless_damp = std::find(group_cap.bumpless_modes.begin(),
                                       group_cap.bumpless_modes.end(), "DAMPING") !=
                             group_cap.bumpless_modes.end();
  if (!group_cap.has_brake && has_damp && (bumpless_damp || mode == "MIT")) {
    try {
      client.switch_mode(lease, group_name, "DAMPING");
      std::this_thread::sleep_for(std::chrono::milliseconds(300));
    } catch (const std::exception&) {
    }
  }
  try {
    client.disable_motion_group(group_name, false);
    std::cout << "Disable: ok=true\n";
  } catch (const std::exception& err) {
    std::cerr << "Warning: disable failed: " << err.what() << "\n";
  }
  // 释放前打印续租健康统计，便于排查网络抖动或续租异常。
  std::cout << "Lease stats: renewals=" << lease.renewals()
            << " renew_errors=" << lease.renew_errors()
            << " last_remaining_ms=" << lease.last_remaining_ms() << "\n";
  try {
    lease.release();
    std::cout << "Lease released\n";
  } catch (const std::exception& err) {
    std::cerr << "Warning: lease release failed: " << err.what() << "\n";
  }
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
    ConnectOptions options;
    options.host = args.host;
    options.port = args.port;
    options.read_only = !args.allow_motion;
    auto client = RobotClient::connect(options);
    ScopeExit close_client{[&] {
      try {
        client->close();
      } catch (const std::exception& err) {
        std::cerr << "Warning: close failed: " << err.what() << "\n";
      }
      std::cout << "Connection closed\n";
    }};

    const RobotClient::Capabilities caps = client->get_capabilities();
    const auto found = caps.group(args.group);
    if (!found.has_value()) {
      std::cout << "Skipped: group " << args.group << " is not reported by the robot\n";
      return 0;
    }
    const RobotClient::GroupCapability group_cap = *found;
    const shidou::v1::RobotGlobalState state = client->get_global_state();
    const std::string health = system_health_name(state.system_health);
    const std::string sys_mode =
        state.motion.has_value() ? system_mode_name(state.motion->system_mode) : "UNSPECIFIED";
    if (health == "ESTOP" || health == "FAULT" || health == "SAFE_STOP" || sys_mode == "ESTOP" ||
        sys_mode == "FAULT") {
      std::cout << "Skipped: robot health=" << health << " system_mode=" << sys_mode << "\n";
      return 0;
    }
    std::optional<std::string> mode;
    if (!args.mode.empty()) {
      const bool supported = std::find(group_cap.supported_modes.begin(),
                                       group_cap.supported_modes.end(), args.mode) !=
                             group_cap.supported_modes.end();
      if (!supported) {
        std::cout << "Skipped: group " << args.group << " does not support mode " << args.mode
                  << " (supported: " << join_modes(group_cap.supported_modes) << ")\n";
        return 0;
      }
      mode = args.mode;
    } else {
      mode = select_mode(group_cap);
      if (!mode.has_value()) {
        std::cout << "Skipped: group " << args.group << " supports none of CSP, MIT, PP\n";
        return 0;
      }
    }
    std::cout << "Preflight: group=" << args.group << " mode=" << *mode
              << " supported=" << join_modes(group_cap.supported_modes)
              << " has_brake=" << (group_cap.has_brake ? "true" : "false") << "\n";
    if (!args.allow_motion) {
      std::cout << "Dry run: pass --allow-motion to enable and stream targets\n";
      return 0;
    }

    // 直控执行器（send_actuators）必须设 delegated = false，确保执行绑定校验与租约匹配。
    // ttl_ms = 1500 配 renew_interval_s = 0.3：后台每 300 ms 续租，断网超时后板端自动失能。
    // stop_before_release = false：本例由 cleanup_lease() 自行控制阻尼缓降顺序。
    LeaseOptions lease_options;
    lease_options.groups = {args.group};
    lease_options.mode = *mode;
    lease_options.delegated = false;
    lease_options.ttl_ms = 1500;
    lease_options.stop_before_release = false;
    lease_options.renew_interval_s = 0.3;
    auto lease = client->acquire_control(lease_options);
    std::cout << "Connected to " << client->sn() << " as " << client->role() << "\n";
    std::cout << "Lease: id=" << lease->lease_id() << " group_mask=0x" << std::hex
              << lease->group_mask() << std::dec << "\n";
    ScopeExit lease_guard{[&] { cleanup_lease(*client, *lease, args.group, group_cap, *mode); }};
    client->enable_motion(*lease, *mode);
    std::cout << "Enable: ok=true\n";
    stream_target(*client, *lease, args.group, group_cap, *mode, args.delta);
    return 0;
  } catch (const SdkError& err) {
    std::cerr << "Error: " << err.what() << "\n";
    return 1;
  } catch (const std::exception& err) {
    std::cerr << "Error: " << err.what() << "\n";
    return 1;
  }
}
