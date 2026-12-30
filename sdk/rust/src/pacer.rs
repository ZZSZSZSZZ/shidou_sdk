//! 单调时钟固定频率循环节拍器（对齐工业机器人 `initPeriod` / `waitPeriod` 用法）。

use std::time::{Duration, Instant};

/// 单调时钟固定频率循环节拍器。
///
/// 在控制循环前调用 [`LoopPacer::init_period`]，每次循环末尾调用
/// [`LoopPacer::wait_period`] 休眠至下一个固定周期边界。
#[derive(Clone, Debug)]
pub struct LoopPacer {
    period: Duration,
    next_deadline: Option<Instant>,
    period_start: Option<Instant>,
    iterations: u64,
    overruns: u64,
    last_work: Duration,
    max_work: Duration,
}

impl LoopPacer {
    /// 以目标频率（Hz，须大于 0）构造节拍器。
    pub fn new(hz: f64) -> Self {
        let period = if hz.is_finite() && hz > 0.0 {
            Duration::from_secs_f64(1.0 / hz)
        } else {
            Duration::from_millis(20)
        };
        Self {
            period,
            next_deadline: None,
            period_start: None,
            iterations: 0,
            overruns: 0,
            last_work: Duration::ZERO,
            max_work: Duration::ZERO,
        }
    }

    /// 使用给定周期 [`Duration`] 构造节拍器。
    pub fn from_period(period: Duration) -> Self {
        let effective = if period.is_zero() {
            Duration::from_millis(20)
        } else {
            period
        };
        Self {
            period: effective,
            next_deadline: None,
            period_start: None,
            iterations: 0,
            overruns: 0,
            last_work: Duration::ZERO,
            max_work: Duration::ZERO,
        }
    }

    /// 初始化当前周期起点（进入控制循环前调用一次）。
    pub fn init_period(&mut self) {
        let now = Instant::now();
        self.period_start = Some(now);
        self.next_deadline = Some(now + self.period);
    }

    /// 休眠至当前周期边界；若已超期则返回超期时长（未超期返回 [`Duration::ZERO`]）。
    pub fn wait_period(&mut self) -> Duration {
        let now = Instant::now();
        let Some(deadline) = self.next_deadline else {
            self.period_start = Some(now);
            self.next_deadline = Some(now + self.period);
            return Duration::ZERO;
        };
        if let Some(start) = self.period_start {
            let work = now.saturating_duration_since(start);
            self.last_work = work;
            if work > self.max_work {
                self.max_work = work;
            }
        }
        self.iterations += 1;
        if now < deadline {
            std::thread::sleep(deadline - now);
            self.period_start = Some(deadline);
            self.next_deadline = Some(deadline + self.period);
            Duration::ZERO
        } else {
            let overrun = now - deadline;
            self.overruns += 1;
            self.period_start = Some(now);
            self.next_deadline = Some(now + self.period);
            overrun
        }
    }

    /// 重置节拍起点与运行统计。
    pub fn reset(&mut self) {
        self.next_deadline = None;
        self.period_start = None;
        self.iterations = 0;
        self.overruns = 0;
        self.last_work = Duration::ZERO;
        self.max_work = Duration::ZERO;
    }

    /// 返回当前节拍器的目标周期。
    pub fn period(&self) -> Duration {
        self.period
    }

    /// 返回累计执行的周期次数。
    pub fn iterations(&self) -> u64 {
        self.iterations
    }

    /// 返回累计超期次数。
    pub fn overruns(&self) -> u64 {
        self.overruns
    }

    /// 返回最近一次周期的工作耗时。
    pub fn last_work(&self) -> Duration {
        self.last_work
    }

    /// 返回历史最大单周期工作耗时。
    pub fn max_work(&self) -> Duration {
        self.max_work
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn loop_pacer_enforces_period_and_reports_overrun() {
        let mut pacer = LoopPacer::new(200.0);
        assert_eq!(pacer.period(), Duration::from_millis(5));
        pacer.init_period();
        let start = Instant::now();
        let overrun = pacer.wait_period();
        assert_eq!(overrun, Duration::ZERO);
        assert!(start.elapsed() >= Duration::from_millis(3));

        std::thread::sleep(Duration::from_millis(12));
        let late = pacer.wait_period();
        assert!(late > Duration::ZERO);
        assert_eq!(pacer.iterations(), 2);
        assert_eq!(pacer.overruns(), 1);
        assert!(pacer.last_work() > Duration::ZERO);
        assert!(pacer.max_work() >= pacer.last_work());

        pacer.reset();
        assert_eq!(pacer.iterations(), 0);
        assert_eq!(pacer.overruns(), 0);
        assert_eq!(pacer.max_work(), Duration::ZERO);
    }
}
