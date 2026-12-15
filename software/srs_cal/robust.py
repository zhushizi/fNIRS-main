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

from dataclasses import dataclass, replace

import numpy as np

from srs_cal.quality import ADC_FULL_SCALE

MAD_K = 5.0          # 离群判据：|x − 中位| > MAD_K × MAD
MIN_N = 4            # 少于这么多样本时 MAD 不可靠，退回均值

# 250 Hz 下 5 帧覆盖一个 50 Hz 周期。前 20 帧是试用的切换保护区。
BURST_SKIP = 20
BURST_GROUP = 5
BURST_METHOD = f"skip{BURST_SKIP}-group{BURST_GROUP}-mad{MAD_K:g}"
CYCLE_METHOD = f"joint-mad{MAD_K:g}-positive-no-clip-v2"
BURST_DESCRIPTION = f"每档跳过前{BURST_SKIP}帧，每{BURST_GROUP}帧取均值，按MAD剔除异常组后平均"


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


class BurstAggregator:
    """新版每档100帧合成一个值，再进入原有按扫描周期计数的链路。

    按通道/距离独立缓存，档码或周期变化才封口，避免把超过100帧的
    异常长档切成多个扫描周期。不完整的档丢弃并计数；旧帧原样通过。
    暗与信号用同一规则。时间和 sample_count 始终表示完整采集档。
    full_slot 仅用于回放对照，复现旧版对整档逐帧做 MAD 的结果。
    """

    def __init__(self, *, full_slot: bool = False):
        self._skip = 0 if full_slot else BURST_SKIP
        self._group = 1 if full_slot else BURST_GROUP
        self._pending = {}
        self.n_incomplete = 0
        self.n_rejected = 0       # 被剔除的组所含样本数，不含固定跳过的部分
        self.n_clipped = 0        # 完整档内所有探测器样本，含切换保护区
        self.n_clipped_after_skip = 0

    def _finish(self, last, values, times):
        raw = np.asarray(values, dtype=float)
        clipped = (raw >= ADC_FULL_SCALE) | (raw <= -ADC_FULL_SCALE - 1)
        total = int(clipped.sum())
        after = int(clipped[self._skip:].sum())
        self.n_clipped += total
        self.n_clipped_after_skip += after
        # 档内不拆散 5 帧组，在线 SRS 根据取样段削顶标记排除整轮。
        groups = raw[self._skip:].reshape(-1, self._group).mean(axis=1)
        ag = aggregate(groups)
        self.n_rejected += ag.n_rejected * self._group
        return replace(last, adc=ag.value, t_host=float(np.mean(times)),
                       sample_count=len(raw), clipped_count=total,
                       clipped_after_skip=after)

    def feed(self, f):
        from srs_cal.protocol import WIRE_PAIRED, SAMPLES_PER_SLOT
        if f.wire_format != WIRE_PAIRED or f.sample_count != 1:
            return [f]
        key = (f.channel, f.distance_cm)
        identity = (f.cycle_id, f.wavelength_nm)
        pending = self._pending.get(key)
        out = []
        if pending is not None and pending[0] != identity:
            _, values, times, last, count = pending
            if count == SAMPLES_PER_SLOT:
                out.append(self._finish(last, values, times))
            else:
                self.n_incomplete += 1
            pending = None
        if pending is None:
            pending = [identity, [], [], f, 0]
            self._pending[key] = pending
        # 异常固件一直不切档时也只存100个样本，长度仍计数以便拒绝整档。
        if pending[4] < SAMPLES_PER_SLOT:
            pending[1].append(f.adc)
            pending[2].append(f.t_host)
        pending[3] = f
        pending[4] += 1
        return out
