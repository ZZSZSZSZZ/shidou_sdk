#pragma once

#include <chrono>
#include <cstdint>
#include <thread>

namespace shidou::sdk {

/// 单调时钟固定频率循环节拍器（对齐 UR `initPeriod` / `waitPeriod` 用法）。
///
/// 示例：
/// ```cpp
/// shidou::sdk::LoopPacer pacer(50.0);  // 50 Hz (20 ms)
/// pacer.init_period();
/// while (running) {
///   robot->right_arm().stream_joints_nowait(q);
///   pacer.wait_period();
/// }
/// ```
class LoopPacer {
 public:
  /// 以目标频率（Hz，须大于 0）构造节拍器。
  explicit LoopPacer(double hz)
      : period_(hz > 0.0 ? std::chrono::duration_cast<std::chrono::nanoseconds>(
                               std::chrono::duration<double>(1.0 / hz))
                         : std::chrono::nanoseconds(20'000'000)) {}

  /// 使用给定周期（秒）构造节拍器。
  static LoopPacer from_period_s(double period_s) {
    return LoopPacer(period_s > 0.0 ? 1.0 / period_s : 50.0);
  }

  /// 初始化当前周期起点（进入控制循环前调用一次）。
  void init_period() {
    const auto now = std::chrono::steady_clock::now();
    period_start_ = now;
    next_deadline_ = now + period_;
    initialized_ = true;
  }

  /// 休眠至当前周期结束；返回实际超期秒数（未超期返回 0.0）。
  double wait_period() {
    const auto now = std::chrono::steady_clock::now();
    if (!initialized_) {
      period_start_ = now;
      next_deadline_ = now + period_;
      initialized_ = true;
      return 0.0;
    }
    const double work_s = std::chrono::duration<double>(now - period_start_).count();
    last_work_s_ = work_s;
    if (work_s > max_work_s_) {
      max_work_s_ = work_s;
    }
    ++iterations_;
    double overrun_s = 0.0;
    if (now < next_deadline_) {
      std::this_thread::sleep_until(next_deadline_);
      period_start_ = next_deadline_;
      next_deadline_ += period_;
    } else {
      overrun_s = std::chrono::duration<double>(now - next_deadline_).count();
      ++overruns_;
      // 若严重落后则重置基准，避免突发追赶。
      period_start_ = now;
      next_deadline_ = now + period_;
    }
    return overrun_s;
  }

  /// 重置节拍起点与运行统计。
  void reset() {
    next_deadline_ = {};
    period_start_ = {};
    initialized_ = false;
    iterations_ = 0;
    overruns_ = 0;
    last_work_s_ = 0.0;
    max_work_s_ = 0.0;
  }

  /// 返回目标周期时长（秒）。
  double period_s() const noexcept {
    return std::chrono::duration<double>(period_).count();
  }

  /// 返回累计执行的周期次数。
  std::uint64_t iterations() const noexcept { return iterations_; }

  /// 返回累计超期次数。
  std::uint64_t overruns() const noexcept { return overruns_; }

  /// 返回最近一次周期的工作耗时（秒）。
  double last_work_s() const noexcept { return last_work_s_; }

  /// 返回历史最大单周期工作耗时（秒）。
  double max_work_s() const noexcept { return max_work_s_; }

 private:
  std::chrono::nanoseconds period_;
  std::chrono::steady_clock::time_point next_deadline_{};
  std::chrono::steady_clock::time_point period_start_{};
  bool initialized_ = false;
  std::uint64_t iterations_ = 0;
  std::uint64_t overruns_ = 0;
  double last_work_s_ = 0.0;
  double max_work_s_ = 0.0;
};

}  // namespace shidou::sdk
