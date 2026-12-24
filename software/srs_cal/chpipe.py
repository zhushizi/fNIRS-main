# -*- coding: utf-8 -*-
"""单个采集通道的测量流水线 —— 扣暗 → 滑窗 → 稳健聚合 → SRS 反演 → 派生相对量。

2026-10-29 从 `online.py` 的 `OnlineWindow` 里**原样搬出**，为多通道同时计算
做准备。改造前这些状态是 25 个散落的 `self.*` 属性，一个窗口只能跟一个通道。

默认严格剔除取样段有 ADC 削顶的周期。桌面 online 可显式选择按组均值
判定的实验路径，保留逐帧诊断，并标记使用了原始削顶数据的基线和积分。

分工：
    ChannelPipeline   一个通道的测量态与算法。不碰界面、不碰串口。
    TimeBase          各通道**共享**的时间原点，这样多通道的曲线能叠在一起比。
    OnlineWindow      只负责按 byte10 把帧分发给对应的流水线，以及画图。
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass

import numpy as np

from srs_cal.darksub import DarkSubtractor
from srs_cal.protocol import SAMPLES_PER_SLOT
from srs_cal.quality import Flag, KIND_DATA, QualityMonitor, SEV_FAIL, SEV_WARN
from srs_cal.robust import aggregate_cycles, BurstAggregator


@dataclass
class TimeBase:
    """各通道共享的数据时间轴。

    为什么共享：多通道的 TOI 要叠在同一张图上比左右差异，各通道
    各自取原点的话，两条曲线会错开最多一个扫描周期（约 1.5 s）——
    看起来像真实的时间差，其实只是原点不同。

    为什么用**数据时刻**（帧的 t_host）而不是「反演那一刻」的
    perf_counter：interp 扣暗下两者差约一个扫描周期，而且回放归档时
    后者毫无意义（一瞬间喂完几百秒数据）。自动基线要 60 s 窗、
    AUC 要积分时间，都必须用前者。
    """

    t: float | None = None      # 最近一个样本的 t_host
    t0: float | None = None     # 第一个样本的 t_host，不随清屏重置

    def mark(self, t: float) -> None:
        self.t = float(t)
        if self.t0 is None:
            self.t0 = float(t)

    def now(self) -> float:
        """数据时刻，以第一帧为 0。还没收到帧时退回 0。"""
        if self.t is None or self.t0 is None:
            return 0.0
        return self.t - self.t0


class CycleAssembler:
    """按两次全灭间的扫描号收齐两端。输入已经合成的档，不接受等待帧。"""

    def __init__(self, wl, rho, *, dark_win_len=600, on_gap=lambda: None, mean_clip=False):
        self._rho = list(rho)
        self._keys = [(w, r) for w in wl for r in self._rho]
        self.on_gap = on_gap
        self.cycle_dark = {}
        self.dark_win = {r: deque(maxlen=dark_win_len) for r in self._rho}
        self._darksub = DarkSubtractor()
        self._left_id = {r: None for r in self._rho}
        self._mean_clip = mean_clip
        self._slots = {r: [] for r in self._rho}
        self.last_slots = ()
        self._closed = {}
        self.n_incomplete_cycles = 0
        self._no_dark = 0
        self._starved = []

    def feed(self, f):
        """用相邻两次灭灯解析中间的信号，按扫描编号合并两端，防止缺档后错位。"""
        rho = f.distance_cm
        if rho not in self._left_id:
            return
        prev = self._left_id[rho]
        slots = self._slots[rho]
        if not f.is_dark:
            if f.key not in self._keys:
                return
            if prev is None or (f.cycle_id >= 0 and f.cycle_id != prev):
                self._no_dark += 1
                if prev is not None:
                    self._starved = ["灭灯档"]
                    self.on_gap()
                return
            slots.append(f)
            self._darksub.feed_signal(f.wavelength_nm, rho, f.t_host, float(f.adc))
            return

        # 真实串口、自检和模拟器均由 FrameStream 编号。手工输入未编号帧时按暗档计数。
        cid = f.cycle_id if f.cycle_id >= 0 else (0 if prev is None else prev + 1)
        self._left_id[rho] = cid
        self.cycle_dark[rho] = float(f.adc)
        self.dark_win[rho].append(float(f.adc))
        rows = self._darksub.feed_dark(rho, f.t_host, float(f.adc))
        # 暗档既是上一轮右端点，也是下一轮左端点。削顶信息跟随实际用到的轮次。
        self._slots[rho] = [f]
        if prev is None:
            return
        if cid != prev + 1:
            self._no_dark += len(rows)
            rows = []
        self._closed[rho] = (cid, rows, slots + [f])
        if len(self._closed) != len(self._rho):
            return
        if any(end != cid for end, _, _ in self._closed.values()):
            return  # 失步时每端最多暂存一个周期，绝不跨轮拼接。
        samples = [s for _, batch, _ in self._closed.values() for s in batch]
        self.last_slots = tuple(s for _, _, batch in self._closed.values() for s in batch)
        self._closed.clear()
        net = {(w, r): val for w, r, _, val in samples}
        if len(samples) != len(self._keys) or len(net) != len(self._keys):
            self.n_incomplete_cycles += 1
            self.on_gap()
            self._starved = [f"{w:g}nm/{r:g}cm" for w, r in self._keys
                             if (w, r) not in net] or ["重复档"]
            return
        self._starved = []
        clipped = {}
        for slot in self.last_slots:
            if not slot.clipped_count:
                continue
            # 旧档均值缺少分组信息时保留严格判定。相邻两暗档同键，任一超限都要排除。
            reject = (slot.clipped_groups if self._mean_clip and slot.clipped_groups is not None
                      else slot.clipped_after_skip)
            clipped[slot.key] = clipped.get(slot.key, False) or bool(reject)
        return net, clipped, samples


def aggregate_window(values, clip_flags):
    """在线滑窗和单次体模采集共用。先剔除取样段削顶轮，再做联合 MAD。"""
    window = np.asarray(values, dtype=float)
    eligible = np.array([not any(flags.values()) for flags in clip_flags], dtype=bool)
    keep = np.zeros(len(window), dtype=bool)
    if eligible.any():
        intensity, clean_keep, rejected = aggregate_cycles(window[eligible])
        keep[eligible] = clean_keep
    else:
        intensity, rejected = np.full(window.shape[1:], np.nan), 0
    return intensity, keep, rejected, int((~eligible).sum())


class ChannelPipeline:
    """一个采集通道的完整测量链。geom 由调用方按采集通道分配。"""

    def __init__(self, channel: int, geom, *, wl, rho, need: int,
                 kb_calibrated: bool, timebase: TimeBase,
                 dark_win_len: int = 600, maxpts: int = 3600,
                 slot_frames: int = SAMPLES_PER_SLOT, mean_clip: bool = False) -> None:
        self.channel = int(channel)
        self.mean_clip = mean_clip
        self.slot_frames = slot_frames
        self.geom = geom
        self._wl = list(wl)
        self._rho = list(rho)
        self._maxpts = int(maxpts)
        self._dark_win_len = int(dark_win_len)
        self.tb = timebase
        # L2.5 质量层。只读不改，两条链都读它、都不写它。
        # active_wl 必须给 —— 否则分不清「反演通道坏了」和「监视通道坏了」，
        # 未选入标定的波长只作监视，不参与共同筛选。
        self.quality = QualityMonitor(
            n_rho=len(self._rho), n_wl=len(self._wl),
            kb_calibrated=kb_calibrated,
            active_wl=tuple(float(w) for w in self._wl))
        self._keys = [(w, r) for w in self._wl for r in self._rho]
        self._need = int(need)
        # 本通道**自建起以来**收到的帧数。
        #
        # ⚠️ 刻意放在 `_init_state` 外面 —— 它不随清屏归零。
        #    界面拿它回答的是「这个通道到底发不发帧」（链路事实），
        #    不是「现在屏上有几个点」。清屏后归零会把"刚清掉"
        #    误报成"该通道无数据"（2026-10-29 实测到）。
        self.n_frames = 0
        self._init_state(int(need))

    # ------------------------------------------------------------------
    # 状态
    # ------------------------------------------------------------------
    def _init_state(self, need: int) -> None:
        self.win = {k: deque(maxlen=need) for k in self._keys}
        self._cycles = CycleAssembler(self._wl, self._rho, dark_win_len=self._dark_win_len,
                                      mean_clip=self.mean_clip,
                                      on_gap=lambda: self.bl.auc.break_interval())
        self.cycle_dark = self._cycles.cycle_dark
        self.dark_win = self._cycles.dark_win
        self._darksub = self._cycles._darksub
        self._burst = BurstAggregator(slot_frames=self.slot_frames)
        self._clip_win = deque(maxlen=need)
        self._slot_win = deque(maxlen=need)
        self.last_raw_clipped = self.last_raw_samples = 0
        self.untrusted_toi = False
        self.baseline_has_clipping = False
        self.auc_has_clipping = False
        self.last_window = 0
        self.last_clipped_cycles = 0
        self.last_keep = np.empty(0, dtype=bool)
        self.last_rejected = 0       # 单路异常读数数目，整轮保留情况见 last_keep
        self.last_qflags: list = []
        self._derived_err = ""
        self.last_I = None
        self.last_res = None
        self.last_n = 0
        self.last_flags: list[str] = []
        self._q_net: dict | None = None
        self._q_dark: dict | None = None
        self._last_used = 0
        # 派生相对量：ΔHbO/ΔHbR/ΔtHb/THI/ΔTOI/AUC。SRS 绝对浓度减基线 ——
        # 纯算术，延迟只有 SRS 自身的。基线与 AUC 的**全部判断**在
        # BaselineManager 里（逻辑层），这里只调方法、读状态。
        from fnirs_pipeline.srs import BaselineManager
        self.bl = BaselineManager()
        self.d_hist: dict = {k: deque(maxlen=self._maxpts)
                             for k in ("d_hbo", "d_hbr", "d_thb",
                                       "d_thi", "d_toi")}
        self.td_hist: deque = deque(maxlen=self._maxpts)
        # AUC 与基线解耦，自己一条时间轴：只要有参考点就记，重抓基线时不断档
        self.ta_hist: deque = deque(maxlen=self._maxpts)
        self.auc_hist: deque = deque(maxlen=self._maxpts)
        self.last_derived = None
        self.t_hist: deque = deque(maxlen=self._maxpts)
        self.toi_hist: deque = deque(maxlen=self._maxpts)
        self.untrusted_hist: deque = deque(maxlen=self._maxpts)
        # THI 绝对指数（k·tHb，µM）。不依赖基线，与 TOI 同一条时间轴。
        self.thi_hist: deque = deque(maxlen=self._maxpts)
        self.mua_hist: dict = {w: deque(maxlen=self._maxpts)
                               for w in self._wl}

    def reset(self) -> None:
        """清屏。

        **不**重置 TimeBase 的原点 —— 时间轴要连续。
        **也不**重置 `n_frames` —— 见它的定义，那是链路事实不是测量态。
        """
        need = self._need
        self._init_state(need)

    def resize(self, need: int) -> None:
        """平均窗口长度变了 —— 重建队列，保留已有样本的尾部。"""
        self.win = {k: deque(list(self.win.get(k, ()))[-need:], maxlen=need)
                    for k in self._keys}
        self._clip_win = deque(self._clip_win, maxlen=need)
        self._slot_win = deque(self._slot_win, maxlen=need)
        self._need = need

    # ------------------------------------------------------------------
    # 喂帧
    # ------------------------------------------------------------------
    def feed(self, f, need: int) -> None:
        if need != self._need:
            self.resize(need)
        self.n_frames += int(f.raw_primary)
        for sample in self._burst.feed(f):
            self._feed_sample(sample, need)

    @property
    def _starved(self):
        return self._cycles._starved

    @property
    def _no_dark(self):
        return self._cycles._no_dark

    @property
    def n_incomplete_cycles(self):
        return self._cycles.n_incomplete_cycles

    def _feed_sample(self, f, need: int) -> None:
        cycle = self._cycles.feed(f)
        if cycle is None:
            return
        net, clipped, samples = cycle
        for _, _, t, _ in samples:
            self.tb.mark(t)
        self._push_cycle(net, clipped, need)

    def _push_cycle(self, net, clipped, need: int) -> None:
        """整轮入窗。任一反演路异常，该周期在全部反演路中同步排除。"""
        for key in self._keys:
            self.win[key].append(net[key])
        self._clip_win.append(clipped)
        self._slot_win.append(self._cycles.last_slots)
        if len(self._clip_win) < need:
            return
        # 窗口未满不提前给值；从最近 N 个完整周期筛选，不向更早的历史借样本。
        window = np.array([self.win[k] for k in self._keys], dtype=float).T
        I, keep, self.last_rejected, self.last_clipped_cycles = aggregate_window(
            window.reshape(need, len(self._wl), len(self._rho)), self._clip_win)
        # 尖峰率只统计接受过 MAD 检查的样本，削顶另报。
        self._last_used = (need - self.last_clipped_cycles) * len(self._keys) - self.last_rejected
        self.last_window = need
        self.last_keep = keep
        # 只标记真正进入反演的轮次。被整轮排除、切换段或监视波长的削顶不污染结果。
        self.untrusted_toi = self.mean_clip and any(
            used and any(s.clipped_after_skip for s in slots)
            for used, slots in zip(keep, self._slot_win))
        # 每个探测器独立计数，同一暗档用作两轮端点时只计一次。
        slots = {id(s): s for row in self._slot_win for s in row}.values()
        self.last_raw_clipped = sum(s.clipped_after_skip for s in slots)
        self.last_raw_samples = sum(s.used_sample_count or s.sample_count for s in slots)
        self._q_net = dict(zip(self._keys, I.ravel())) if keep.any() else None
        self._q_dark = self.cycle_dark.copy()
        self.invert(I, int(keep.sum()))

    # ------------------------------------------------------------------
    # 反演
    # ------------------------------------------------------------------
    def invert(self, I: np.ndarray, n_cycles: int, link=None) -> None:
        from fnirs_pipeline.srs import SrsResult, compute_toi

        if n_cycles:
            res = compute_toi(I, self.geom)
        else:
            # 窗口内没有共同有效周期，明确出缺测点，不重复旧值或回退到各路独立平均。
            nan = np.full(len(self._wl), np.nan)
            res = SrsResult(np.nan, np.nan, nan, nan, nan, nan,
                            flags=["无共同有效周期，暂停计算 TOI"])
        t = self.tb.now()
        self.last_I = I
        self.last_res = res
        self.last_n = n_cycles
        self.last_flags = res.flags
        # ⚠️ 物理判据由 compute_toi 产出，这里只转达；质量层不重复计算。
        self.last_qflags = self.quality.update(
            net_by_channel=self._q_net,
            n_used=self._last_used,
            n_rejected=self.last_rejected,
            dark_level=self._q_dark,
            link=link if link is not None else self._link,
            physics_flags=res.flags)   # 现在只含真异常
        clipped = {k for flags in self._clip_win for k in flags}
        if clipped:
            after_skip = self.last_raw_clipped > 0
            labels = [f"{w:g}nm/{r:g}cm" if w else f"灭灯/{r:g}cm" for w, r in sorted(clipped)]
            msg = (f"取样段原始ADC削顶 {self.last_raw_clipped / self.last_raw_samples:.2%}，"
                   f"已排除 {self.last_clipped_cycles}/{self.last_window} 轮"
                   if after_skip else "仅切换段有ADC削顶")
            self.last_qflags.append(Flag("adc_clip", msg + " " + "、".join(labels),
                                         KIND_DATA, SEV_FAIL if after_skip else SEV_WARN))
        if not np.isfinite(res.toi):
            # 无效点不进入趋势、自动基线、相对变化和 AUC。恢复后从新点继续。
            self.bl.auc.break_interval()
            self.last_derived = None
            self.break_line()
            return
        self.t_hist.append(t)
        self.toi_hist.append(res.toi)
        self.untrusted_hist.append(self.untrusted_toi)
        for j, w in enumerate(self._wl):
            self.mua_hist[w].append(res.mua[j])
        self.thi_hist.append(res.thb_uM)
        self.update_derived(res, I, t)

    # 链路对象（有 n_dropped / n_bad_checksum / n_short_cycles）。
    # 由窗口在每次分发前塞进来 —— 流水线自己不碰串口。
    _link = None

    def update_derived(self, res, I, t: float) -> None:
        """每次反演后调用。判断全在 BaselineManager 里，这里只记历史。

        整个包在 try 里 —— 这一格坏掉不能影响 TOI。
        """
        try:
            # 实验模式也由原基线管理器决定是否接纳该点。只给实际收下的基线点留标记。
            collecting = self.mean_clip and self.bl.baseline is None
            before = self.bl.state.n_have if collecting else 0
            had_ref = self.bl.auc.ref_toi is not None
            d = self.bl.push(t, res, I)
            if collecting:
                if self.bl.baseline is not None or self.bl.state.n_have > before:
                    self.baseline_has_clipping |= self.untrusted_toi
                elif not self.bl.state.n_have:
                    self.baseline_has_clipping = False
            self.last_derived = d
            if d is not None:
                self.td_hist.append(t)
                for k in self.d_hist:
                    self.d_hist[k].append(getattr(d, k))
            if self.bl.auc.ref_toi is not None:
                # 首次自动继承基线。后续重抓基线不改变 AUC 已有参考值或历史。
                self.auc_has_clipping |= self.untrusted_toi or (not had_ref and self.baseline_has_clipping)
                self.ta_hist.append(t)
                self.auc_hist.append(self.bl.auc.value_min)
        except Exception as e:                               # noqa: BLE001
            self._derived_err = f"{type(e).__name__}: {e}"

    def break_derived_line(self) -> None:
        """基线换了：在相对量曲线里插一个 NaN，断开前后两段。

        历史**不清掉** —— 旧的那段是相对旧基线算的，本身没错，删了反而丢信息；
        但两段不该连成一条线，否则重抓那一刻会画出一条假的跳变斜线。
        """
        if self.td_hist:
            self.td_hist.append(self.td_hist[-1])
            for d in self.d_hist.values():
                d.append(float("nan"))

    def break_auc_line(self) -> None:
        """AUC 重置：同理在 AUC 曲线里断一刀。"""
        if self.ta_hist:
            self.ta_hist.append(self.ta_hist[-1])
            self.auc_hist.append(float("nan"))

    def break_line(self) -> None:
        """这个通道停了一下又开了：在**所有**曲线里插一道断口。

        为什么不是清屏：停之前那段数据本身没有问题，恰恰常常是操作者
        想留着看的那一段。清掉等于把停它的理由也扔了。
        但两段之间有一段空白时间，直连会画出一条横跨空档的假斜线 ——
        所以插 NaN 断开（曲线侧要 `connect="finite"` 才生效）。

        沿用本项目已有的写法（见 `break_derived_line`）：时间轴重复上一个
        时刻、数值填 NaN。不往 t_hist 里塞 NaN —— x 轴范围是拿
        `ts[0]`/`ts[-1]` 算的，塞了就成 NaN 了。
        """
        if not self.t_hist:
            return
        if self.toi_hist and np.isnan(self.toi_hist[-1]):
            return                      # 已经断过了，别连插几道
        self.t_hist.append(self.t_hist[-1])
        self.toi_hist.append(float("nan"))
        self.untrusted_hist.append(False)
        self.thi_hist.append(float("nan"))
        for d in self.mua_hist.values():
            d.append(float("nan"))
        self.break_derived_line()
        self.break_auc_line()

    def capture_baseline(self) -> None:
        self.bl.capture()
        self.baseline_has_clipping = False
        self.last_derived = None

    def reset_auc(self) -> None:
        self.bl.reset_auc()
        self.auc_has_clipping = self.bl.baseline is not None and self.baseline_has_clipping
        self.break_auc_line()

    def __repr__(self) -> str:                               # pragma: no cover
        toi = "—" if self.last_res is None else f"{self.last_res.toi:.2f}"
        return (f"<ChannelPipeline ch{self.channel} 帧{self.n_frames} "
                f"点{len(self.toi_hist)} TOI={toi}>")
