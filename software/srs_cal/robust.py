# -*- coding: utf-8 -*-
"""稳健聚合 —— 把一组逐周期读数并成一个值，且不被尖峰带偏。

为什么不用均值：
    2026-10-22 的在体归档（COM16，104 秒，68 周期）实测，每个通道有
    **2~6% 的周期是尖峰**，幅度约正常值的 25 倍，且不按周期对齐、逐帧随机命中。
    `online.py` 默认每 10 个周期出一个 TOI 点，**10% 的窗口被尖峰污染**；
    一个 25 倍尖峰落进 10 周期的窗口，会把均值抬高约 2.5 倍，该点彻底作废。

为什么不用中位数：
    中位数在干净数据上要付效率代价。实测对比（同一份在体归档，窗口 N=10）：

        估计量      高斯对照代价   真实噪声代价   尖峰窗口中位偏差   最坏偏差
        mean          基准           基准           77.78%          2071%
        median       +18.1%         −4.1%            1.79%          33.8%
        trim10        +2.4%         −3.4%            1.30%        1208%
        trim20        +5.9%         −6.1%            1.17%          23.4%
        mad_mean      +5.6%         +0.4%            0.00%           9.1%

    （测法自验：纯高斯下 median/mean = 1.181，理论 1.253，N=10 时略低，合理。）

    trim10 最坏到 1208%，因为**一个窗口里有两个尖峰**时，两端各砍一个还剩一个。
    `mad_mean` 两项都最好：真实噪声上效率代价仅 0.4%，尖峰窗口偏差 0%。

判据取 5×MAD：
    高斯下 MAD×1.4826 ≈ σ，故 5×MAD ≈ 3.37σ，正常样本被误剔的概率约 0.08%；
    而实测尖峰是正常值的 25 倍，远在判据之外。两边都留足余量。
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace

import numpy as np

from srs_cal.protocol import (ADC_FULL_SCALE, SAMPLE_RATE_HZ, SAMPLES_PER_SLOT, SLOT_FRAMES_MAX,
                              Frame, is_complete_slot, validate_slot_frames)

MAD_K = 5.0          # 离群判据：|x − 中位| > MAD_K × MAD
MIN_N = 4            # 少于这么多样本时 MAD 不可靠，退回均值

def burst_sizes(slot_frames: int, rate: float = SAMPLE_RATE_HZ) -> tuple[int, int]:
    """返回跳过帧数和组长。取档尾完整工频周期，零头留在切换段。"""
    group = round(rate / 50)
    # 长档沿用 80 ms 保护区。短档优先给 MAD 留 4 组，尽量跳过首个周期。
    guard = min(round(rate * 0.080), max(group, slot_frames - MIN_N * group))
    groups = max(1, (slot_frames - guard) // group)
    return slot_frames - groups * group, group


def burst_method(slot_frames: int) -> str:
    skip, group = burst_sizes(slot_frames)
    # 100 帧保留原标识，旧标定和在线参数仍能直接比对。
    prefix = "" if slot_frames == SAMPLES_PER_SLOT else f"slot{slot_frames}-"
    reducer = f"mad{MAD_K:g}" if slot_frames - skip >= MIN_N * group else "mean"
    return f"{prefix}skip{skip}-group{group}-{reducer}"


def burst_description(slot_frames: int) -> str:
    skip, group = burst_sizes(slot_frames)
    groups = (slot_frames - skip) // group
    method = "按MAD剔除异常组后平均" if groups >= MIN_N else "不足4组，直接平均"
    return f"每档跳过前{skip}帧，每{group}帧取均值，{method}"


BURST_SKIP, BURST_GROUP = burst_sizes(SAMPLES_PER_SLOT)
BURST_METHOD = burst_method(SAMPLES_PER_SLOT)
CYCLE_METHOD = f"joint-mad{MAD_K:g}-positive-no-clip-v2"
MEAN_CLIP_CYCLE_METHOD = f"joint-mad{MAD_K:g}-positive-group-clip-experimental-v1"
BURST_DESCRIPTION = burst_description(SAMPLES_PER_SLOT)


@dataclass(frozen=True)
class Aggregate:
    """一次聚合的结果。`n_rejected` 供质量层使用，不要丢掉。"""

    value: float         # 稳健均值
    std: float           # **保留样本**的标准差（与 value 口径一致）
    n_used: int
    n_rejected: int

    @property
    def sem(self) -> float:
        """标准误。⚠️ 仍假定样本独立 —— 实测逐周期读数有 50~79% 的方差
        来自慢漂移，故此值偏乐观，只能当下界。"""
        return self.std / np.sqrt(self.n_used) if self.n_used > 1 else float("nan")

    @property
    def rel_std_pct(self) -> float:
        return 100.0 * self.std / abs(self.value) if self.value else float("nan")


def _mad_mask(v: np.ndarray, k: float) -> np.ndarray:
    """沿第一维独立筛查每路有限样本，保留原位置供各路求交集。"""
    if len(v) < MIN_N:
        return np.ones(v.shape, dtype=bool)
    delta = np.abs(v - np.median(v, axis=0))
    # 过半读数完全相同时 MAD 为零，给尺度设 1 个 ADC 计数的下限。
    return delta <= k * np.maximum(np.median(delta, axis=0), 1.0)


def aggregate_cycles(values, k: float = MAD_K) -> tuple[np.ndarray, np.ndarray, int]:
    """输入形状 (周期, 波长, 距离)，各路已按同一轮扫描对齐并扣暗。

    返回净光强均值、共同保留的周期掩码、单路异常读数总数。末项供原质量
    阈值使用，不能把一个异常引起的整轮剔除重复算成多路尖峰。
    """
    x = np.asarray(values, dtype=float)
    if x.ndim != 3 or not all(x.shape):
        raise ValueError("需要非空的 周期 × 波长 × 距离 数据")
    good = np.isfinite(x)
    if good.all():
        good = _mad_mask(x, k)
    else:
        # 非有限值只影响该路尺度的估计，不能挤掉时间轴上的一个位置。
        for j, r in np.ndindex(x.shape[1:]):
            ok = good[:, j, r].copy()
            good[ok, j, r] = _mad_mask(x[ok, j, r], k)
    good &= x > 0  # SRS 取对数，短窗口即使不做 MAD 也不能用非正净光强。
    keep = good.all(axis=(1, 2))
    mean = x[keep].mean(axis=0) if keep.any() else np.full(x.shape[1:], np.nan)
    return mean, keep, int(good.size - good.sum())


def aggregate(values, k: float = MAD_K) -> Aggregate:
    """MAD 剔除离群后取均值。

    values : 一维序列（一个通道在若干周期上的读数）
    返回 `Aggregate`；全为非有限值时 value 为 nan。
    """
    v = np.asarray(values, dtype=float)
    v = v[np.isfinite(v)]
    n = v.size
    if n == 0:
        return Aggregate(float("nan"), float("nan"), 0, 0)
    if n < MIN_N:
        # 样本太少，MAD 估不准，强行剔除反而可能剔掉真值
        return Aggregate(float(v.mean()),
                         float(v.std(ddof=1)) if n > 1 else 0.0, n, 0)

    keep = _mad_mask(v, k)
    kv = v[keep]
    if kv.size == 0:                       # 不该发生，兜底
        return Aggregate(float(np.median(v)), float(v.std(ddof=1)), n, 0)
    return Aggregate(float(kv.mean()),
                     float(kv.std(ddof=1)) if kv.size > 1 else 0.0,
                     int(kv.size), int(n - kv.size))


@dataclass
class _PendingBurst:
    """单通道、单探测器的当前档。超长档继续计数，缓存长度有上限。"""

    last: Frame
    values: list = field(default_factory=list)
    times: list = field(default_factory=list)
    count: int = 0

    def append(self, frame: Frame) -> None:
        if self.count < SLOT_FRAMES_MAX:
            self.values.append(frame.adc)
            self.times.append(frame.t_host)
        self.last = frame
        self.count += 1


class BurstAggregator:
    """每个完整档合成一个值，再进入原有按扫描周期计数的链路。

    按通道/距离独立缓存，档码或周期变化才封口，避免把超过设定长度的
    异常长档切成多个扫描周期。不完整的档丢弃并计数；旧帧原样通过。
    暗与信号用同一规则。时间和 sample_count 始终表示完整采集档。
    full_slot 仅用于回放对照，复现旧版对整档逐帧做 MAD 的结果。
    """

    def __init__(self, *, full_slot: bool = False, slot_frames: int = SAMPLES_PER_SLOT):
        self.slot_frames = validate_slot_frames(slot_frames)
        self._full_slot = full_slot
        self._pending: dict[tuple[int, float], _PendingBurst] = {}
        self.n_incomplete = 0
        self.n_rejected = 0       # 被剔除的组所含样本数，不含固定跳过的部分
        self.n_clipped = 0        # 完整档内所有探测器样本，含切换保护区
        self.n_clipped_after_skip = 0

    def _finish(self, last, values, times):
        skip, group = (0, 1) if self._full_slot else burst_sizes(
            self.slot_frames, last.sample_rate_hz or SAMPLE_RATE_HZ)
        raw = np.asarray(values, dtype=float)
        clipped = (raw >= ADC_FULL_SCALE) | (raw <= -ADC_FULL_SCALE - 1)
        total = int(clipped.sum())
        after = int(clipped[skip:].sum())
        self.n_clipped += total
        self.n_clipped_after_skip += after
        # 必须在 MAD 之前检查每一组，避免整组满量程被当作离群值抹掉。
        groups = raw[skip:].reshape(-1, group).mean(axis=1)
        clipped_groups = int(((groups >= ADC_FULL_SCALE) |
                              (groups <= -ADC_FULL_SCALE - 1)).sum()) if after else 0
        ag = aggregate(groups)
        self.n_rejected += ag.n_rejected * group
        return replace(last, adc=ag.value, t_host=float(np.mean(times)),
                       sample_count=len(raw), clipped_count=total,
                       clipped_after_skip=after, clipped_groups=clipped_groups,
                       used_sample_count=len(raw) - skip)

    def feed(self, f):
        if f.is_waiting:
            # 只保留在原始波形与归档里，不能用作全灭参考或亮档样本。
            return []
        if not f.dual_detector or f.sample_count != 1:
            return [f]
        key = (f.channel, f.distance_cm)
        pending = self._pending.get(key)
        out = []
        if pending is not None and pending.last.slot_key != f.slot_key:
            if is_complete_slot(pending.count, self.slot_frames):
                out.append(self._finish(pending.last, pending.values, pending.times))
            else:
                self.n_incomplete += 1
            pending = None
        if pending is None:
            pending = self._pending[key] = _PendingBurst(f)
        pending.append(f)
        return out
