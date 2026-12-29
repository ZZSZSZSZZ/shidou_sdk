/**
 * @file 04_subscribe.cpp
 * @brief 实时订阅全局状态与关节反馈（回调 / 轮询双模式，只读示例）。
 *
 * 适用场景：
 *   - 回调模式（默认）：后台分发线程收到帧后触发 lambda，共享数据需加锁，勿做耗时阻塞；
 *   - 轮询模式（--poll）：自有主循环主动调用 next_message() 拉取，无回调线程竞争。
 *
 * 重要提示：
 *   请勿对同一个订阅对象同时混用回调和轮询；有界队列满时会丢弃最旧帧以免阻塞网络线程。
 *
 * 安全说明：
 *   本示例以 read_only = true（viewer 角色）只读连接，不会抢占控制权或使能电机。
 *
 * 构建与运行（复制即用）：
 *   cmake --build build/host --target shidou_sdk_cpp_example_04_subscribe
 *   ./build/host/bin/shidou_sdk_cpp_example_04_subscribe gateway.local
 *   ./build/host/bin/shidou_sdk_cpp_example_04_subscribe gateway.local --poll --duration 5
 *
 * 退出码：0 = 成功；2 = 命令行参数无效；1 = SDK 或运行时错误。
 */

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "shidou_sdk/errors.hpp"
#include "shidou_sdk/robot.hpp"

using namespace shidou::sdk;

namespace {

struct Args {
  std::string host = "127.0.0.1";
  std::uint16_t port = 7443;
  bool poll = false;
  double duration_s = 2.0;
  bool help = false;
};

void print_help() {
  std::cout << "用法: 04_subscribe [HOST] [--port PORT] [--poll] [--duration SEC]\n"
            << "\n实时订阅全局状态与关节反馈，演示回调模式（默认）与轮询模式（--poll）。\n"
            << "\n参数说明:\n"
            << "  HOST              网关主机名或 IP（默认: 127.0.0.1）\n"
            << "  --port PORT       网关控制面 TLS 端口，范围 1..65535（默认: 7443）\n"
            << "  --poll            改用轮询模式（next_message）接收，适合自有控制主循环\n"
            << "  --duration SEC    监听时长（秒），范围 (0, 30]（默认: 2.0）\n"
            << "  -h, --help        显示本帮助信息\n"
            << "\n使用示例:\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_04_subscribe gateway.local\n"
            << "  ./build/host/bin/shidou_sdk_cpp_example_04_subscribe gateway.local --poll --duration 5\n"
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

bool parse_duration(const std::string& text, double& out) {
  char* end = nullptr;
  const double value = std::strtod(text.c_str(), &end);
  if (end == text.c_str() || *end != '\0' || !(value > 0.0 && value <= 30.0)) {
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
    if (arg == "--poll") {
      args.poll = true;
    } else if (arg == "--port") {
      if (i + 1 >= argc || !parse_port(argv[++i], args.port)) {
        std::cerr << "Error: invalid --port value\n";
        return false;
      }
    } else if (arg == "--duration") {
      if (i + 1 >= argc || !parse_duration(argv[++i], args.duration_s)) {
        std::cerr << "Error: invalid --duration value (must be in (0, 30])\n";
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

void print_summary(std::uint64_t state_count, std::uint64_t feedback_count,
                   const std::optional<shidou::v1::RobotGlobalState>& state,
                   const std::optional<shidou::v1::ActuatorFeedback>& feedback) {
  std::cout << "Global state updates: " << state_count << "\n";
  std::cout << "Motion feedback updates: " << feedback_count << "\n";
  if (!state.has_value()) {
    std::cout << "No global state received\n";
  } else {
    const std::string sys_mode =
        state->motion.has_value() ? system_mode_name(state->motion->system_mode) : "UNSPECIFIED";
    std::cout << "Latest state: health=" << system_health_name(state->system_health)
              << " system_mode=" << sys_mode << "\n";
  }
  if (!feedback.has_value()) {
    std::cout << "No motion feedback received\n";
  } else {
    std::size_t online = 0;
    for (const auto& item : feedback->items) {
      if (item.state != shidou::v1::ActuatorState::ACTUATOR_STATE_COMM_LOST) {
        ++online;
      }
    }
    std::cout << "Latest feedback: tick_seq=" << feedback->tick_seq
              << " items=" << feedback->items.size() << " online=" << online << "\n";
    // pos/vel/torque 已归一化至 URDF 关节方向（旋转关节 rad、rad/s、Nm）。
    for (const auto& item : feedback->items) {
      if (item.state == shidou::v1::ActuatorState::ACTUATOR_STATE_COMM_LOST) {
        continue;
      }
      std::cout << "  " << item.joint_name << ": pos=" << std::fixed << std::setprecision(4)
                << item.position << " vel=" << item.velocity << " torque=" << item.torque << "\n";
    }
    if (online == 0) {
      std::cout << "  No online joints\n";
    }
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
    RobotOptions options;
    options.connect.host = args.host;
    options.connect.port = args.port;
    options.connect.read_only = true;
    auto bot = Robot::connect(options);
    if (args.poll) {
      // 轮询模式：回调传 nullptr，queue_size=64（有界队列，满时丢弃最旧帧）。
      // 切勿对同一订阅对象同时注册回调并调用 next_message()。
      auto state_sub = bot->on_global_state(nullptr, 64);
      auto feedback_sub = bot->on_motion_feedback(nullptr, 64);
      std::cout << "Polling for " << std::fixed << std::setprecision(1) << args.duration_s
                << " seconds...\n";
      const auto deadline =
          std::chrono::steady_clock::now() +
          std::chrono::milliseconds(static_cast<std::int64_t>(args.duration_s * 1000.0));
      std::uint64_t state_count = 0;
      std::uint64_t feedback_count = 0;
      std::optional<shidou::v1::RobotGlobalState> latest_state;
      std::optional<shidou::v1::ActuatorFeedback> latest_feedback;
      while (std::chrono::steady_clock::now() < deadline) {
        if (auto msg = state_sub->next_message(0.05)) {
          ++state_count;
          latest_state = std::move(*msg);
        }
        if (auto fb = feedback_sub->next_message(0.05)) {
          ++feedback_count;
          latest_feedback = std::move(*fb);
        }
      }
      // 收尾顺序：先关闭所有订阅，再关闭连接。
      const std::uint64_t state_dropped = state_sub->dropped();
      const std::uint64_t feedback_dropped = feedback_sub->dropped();
      state_sub->close();
      feedback_sub->close();
      print_summary(state_count, feedback_count, latest_state, latest_feedback);
      // 若 dropped > 0，说明业务消费速度跟不上推送频率，可增大 queue_size 或精简处理逻辑。
      std::cout << "Queue stats: state_dropped=" << state_dropped
                << " feedback_dropped=" << feedback_dropped << "\n";
    } else {
      // 回调模式：回调运行在后台分发线程，访问共享变量需加锁，且勿做耗时操作。
      std::mutex mutex;
      std::uint64_t state_count = 0;
      std::uint64_t feedback_count = 0;
      std::optional<shidou::v1::RobotGlobalState> latest_state;
      std::optional<shidou::v1::ActuatorFeedback> latest_feedback;
      auto state_sub = bot->on_global_state(
          [&](shidou::v1::RobotGlobalState state) {
            std::lock_guard<std::mutex> lock(mutex);
            ++state_count;
            latest_state = std::move(state);
          },
          64);
      auto feedback_sub = bot->on_motion_feedback(
          [&](shidou::v1::ActuatorFeedback feedback) {
            std::lock_guard<std::mutex> lock(mutex);
            ++feedback_count;
            latest_feedback = std::move(feedback);
          },
          64);
      std::cout << "Listening for " << std::fixed << std::setprecision(1) << args.duration_s
                << " seconds...\n";
      std::this_thread::sleep_for(
          std::chrono::milliseconds(static_cast<std::int64_t>(args.duration_s * 1000.0)));
      // 先关闭订阅停止回调线程，再读取统计数据。
      const std::uint64_t state_dropped = state_sub->dropped();
      const std::uint64_t feedback_dropped = feedback_sub->dropped();
      state_sub->close();
      feedback_sub->close();
      {
        std::lock_guard<std::mutex> lock(mutex);
        print_summary(state_count, feedback_count, latest_state, latest_feedback);
      }
      // 若 dropped > 0，说明回调处理耗时偏长或队列偏小，请精简回调逻辑或增大 queue_size。
      std::cout << "Queue stats: state_dropped=" << state_dropped
                << " feedback_dropped=" << feedback_dropped << "\n";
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
