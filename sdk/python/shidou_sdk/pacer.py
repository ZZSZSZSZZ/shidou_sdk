"""面向高频定频控制循环的单调时钟节拍器。"""

from __future__ import annotations

import time


class LoopPacer:
    """基于单调时钟的固定频率控制循环节拍器（三语言行为一致）。

    用法示例::

        pacer = LoopPacer(50.0)  # 50 Hz（20 ms 周期）
        pacer.init_period()
        while running:
            # ... 读取反馈、计算并下发 control 目标 ...
            overrun_s = pacer.wait_period()
    """

    def __init__(self, frequency_hz: float) -> None:
        freq = float(frequency_hz)
        if not (freq > 0.0):
            raise ValueError("frequency_hz must be > 0")
        self._frequency_hz = freq
        self._period_s = 1.0 / freq
        self._next_deadline: float | None = None
        self._last_start: float | None = None
        self._iterations = 0
        self._overruns = 0
        self._last_work_s = 0.0
        self._max_work_s = 0.0

    @classmethod
    def from_period(cls, period_s: float) -> "LoopPacer":
        """使用目标周期时长（``s``，须大于 0）构造节拍器。"""
        p = float(period_s)
        if not (p > 0.0):
            raise ValueError("period_s must be > 0")
        return cls(1.0 / p)

    @property
    def frequency_hz(self) -> float:
        """目标循环频率（``Hz``）。"""
        return self._frequency_hz

    @property
    def period_s(self) -> float:
        """目标单周期时长（``s``）。"""
        return self._period_s

    @property
    def iterations(self) -> int:
        """累计完成的周期数。"""
        return self._iterations

    @property
    def overruns(self) -> int:
        """工作耗时超过目标周期的超期次数。"""
        return self._overruns

    @property
    def last_work_s(self) -> float:
        """上一周期的实际工作耗时（``s``）。"""
        return self._last_work_s

    @property
    def max_work_s(self) -> float:
        """运行期间记录的最大单周期工作耗时（``s``）。"""
        return self._max_work_s

    def init_period(self) -> None:
        """初始化当前周期起点与截止时刻（单调时钟）。"""
        now = time.monotonic()
        self._last_start = now
        self._next_deadline = now + self._period_s

    def wait_period(self) -> float:
        """休眠至当前周期截止时刻，返回实际超期秒数（未超期返回 ``0.0``）。"""
        now = time.monotonic()
        if self._next_deadline is None or self._last_start is None:
            self._last_start = now
            self._next_deadline = now + self._period_s
            return 0.0
        work_s = max(0.0, now - self._last_start)
        self._last_work_s = work_s
        if work_s > self._max_work_s:
            self._max_work_s = work_s
        self._iterations += 1
        overrun_s = 0.0
        if now < self._next_deadline:
            time.sleep(self._next_deadline - now)
            self._last_start = self._next_deadline
            self._next_deadline = self._next_deadline + self._period_s
        else:
            overrun_s = now - self._next_deadline
            self._overruns += 1
            self._last_start = now
            self._next_deadline = now + self._period_s
        return overrun_s

    def reset(self) -> None:
        """清零统计计数与周期锚点。"""
        self._next_deadline = None
        self._last_start = None
        self._iterations = 0
        self._overruns = 0
        self._last_work_s = 0.0
        self._max_work_s = 0.0
