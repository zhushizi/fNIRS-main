# -*- coding: utf-8 -*-
"""解码器门面 —— 吃原始串口字节，吐每次反演的结果。**这是给安卓的那一层。**

2026-10-30 新增，为交付安卓端（Chaquopy）做的前后端分离。

设计上只有三条原则，每条都有来历：

① **不持有画图历史。**
   `ChannelPipeline` 里挂着 `maxlen=20000` 的 deque，那是**显示决策**
   不是解码决策：安卓有自己的图，不需要两万个点的环形缓冲。
   本类按 `maxpts` 开很小的窗（够 `break_derived_line` 用即可），
   出的点当场交给调用方。**历史归调用方。**

② **不碰界面、不碰串口、不碰文件。**
   整条链实测只依赖 numpy（自检 t22 守着：封死 PyQt5/pyqtgraph/
   matplotlib/pandas/scipy 后仍能完整跑完反演）。
   标定常数走 `calibration_const.py`（代码内常驻），不读 JSON。

③ **线程安全。**
   安卓那边 Java 什么时候、从哪个线程调 `dispatch_message` 我们不知道。
   与其去问，不如加一把锁 —— 代价是一次 `feed_bytes` 的互斥，
   而实测吞吐 25,969 帧/s、设备才 15.6 帧/s，锁的开销完全淹没在余量里。

⚠️ **TOI 是不是绝对血氧值，看 `Point.calibrated`。**
   当前标定 k=1.0 / b=0.0 —— **未标定**，出的是趋势量。
   另外四个通道共用 1 号的标定（`Point.cal_channel`），
   `channel != cal_channel` 时该通道的绝对值不可信，只有相对变化可看。
   这两条必须在界面上显形，否则现场会把趋势量当可信读数用。
"""
from __future__ import annotations

import threading
from dataclasses import dataclass, field

import numpy as np

from srs_cal import calibration_const as CAL
from srs_cal import hardware as hw
from srs_cal.chpipe import ChannelPipeline, TimeBase
from srs_cal.protocol import (CHANNEL_MAX, CHANNEL_MIN, FrameStream,
                              build_cmd, frames_per_cycle)

# 一次 feed_bytes 最多吐多少个点。
#
# ⚠️ 这不是性能优化，是防一次返回过大。安卓侧 `dispatch_message` 的返回是
#    一个 JSON 数组，而协议对单条消息有 4 MB 上限
#    （config.HOST_TCP_MAX_BODY_BYTES）。Java 多久送一次 serial_data、
#    一次多大，我们**不知道**；极端情况（攒了整段才送）会一次解出几百个点。
#    超出的点留在队列里，下次调用继续吐，一个都不丢。
MAX_POINTS_PER_CALL = 64

# 流水线内部保留多少个历史点。只够 `break_derived_line` 回看上一个时刻，
# 不作显示用途 —— 见本模块开头的原则 ①。
PIPE_MAXPTS = 8


def _dedup(items) -> list:
    """保序去重。用在 flags 上 —— 同一条告警出现两遍，看的人会以为出了两次。"""
    seen, out = set(), []
    for x in items:
        if x not in seen:
            seen.add(x)
            out.append(x)
    return out


@dataclass
class Point:
    """一次反演的输出。字段名对齐安卓既有的 `live_analysis_batch`。

    ⚠️ 单位统一 **µM**（旧链路是 mol/L，字段 `unit` 会写明）。
    """

    channel: int
    t: float                      # 数据时刻（秒，相对本次会话第一个样本）
    n_cycles: int                 # 本点平均了几个扫描周期

    # 无物理解时保留时间和告警，绝对量返回 None，JSON 序列化为 null。
    rso2: float | None            # TOI 百分数
    hbo: float | None             # SRS 绝对浓度 µM
    hbr: float | None             # µM
    thb: float | None             # µM，= hbo + hbr
    thi: float | None             # k·tHb 指数 µM，不依赖基线
    mua: tuple                    # 各波长 μa (cm⁻¹)，调试用

    # 相对基线的派生量。没有基线时全为 None。
    d_hbo: float | None = None
    d_hbr: float | None = None
    d_thb: float | None = None
    d_thi: float | None = None
    d_toi: float | None = None
    d_toi_rel: float | None = None
    thi_ratio: float | None = None

    baseline_ready: bool = False
    baseline_rso2_pct: float | None = None
    auc_min: float | None = None
    auc_below_s: float | None = None

    # —— 两条必须显形的限制 ——
    calibrated: bool = CAL.CALIBRATED      # k/b 是否已标定
    cal_channel: int = CAL.CAL_CHANNEL     # 这份标定是按哪个通道标的

    flags: list = field(default_factory=list)      # 物理判据 + 质量标志


class Decoder:
    """多通道 SRS 解码器。

    用法（安卓侧就是这么用的）：

        d = Decoder()
        for pt in d.feed_bytes(chunk):      # chunk = 串口原始字节
            ...                             # pt 是一次反演的结果

    通道**从回传解析**（新版 byte4 // 6 + 1），不按下发推断 —— 下发了不等于
    设备开了（2026-10-28 实测：下发通道 2，292 帧回来全是 01）。
    """

    def __init__(self, *, need: int = 20, geom=None, clock=None,
                 wire_format: str = "paired") -> None:
        wl = np.asarray(CAL.WAVELENGTHS_NM, dtype=float)
        self._wl = wl
        self._rho = np.asarray(CAL.RHO_CM, dtype=float)
        # ⚠️ 不传 dark_level：暗电平已经由 DarkSubtractor 用每个周期的暗时隙
        #    逐帧扣过了，再把标定里的静态暗传进来会扣两次。
        self._geom = geom if geom is not None else hw.geometry(
            gain_correction=np.asarray(CAL.GAIN_CORRECTION, dtype=float),
            k=CAL.K, b=CAL.B, wavelengths_nm=wl)
        self._need = int(need)
        self._lock = threading.RLock()
        self._tb = TimeBase()
        self._stream = (FrameStream(wire_format=wire_format) if clock is None
                        else FrameStream(clock, wire_format=wire_format))
        self._pipes: dict[int, ChannelPipeline] = {}
        self._pending: list[Point] = []       # 超出单次上限的点，下次继续吐
        self._n_frames = 0
        self._n_out_of_range = 0              # 通道号超出 1~4 的帧

    # ------------------------------------------------------------------
    # 喂数据
    # ------------------------------------------------------------------
    def feed_bytes(self, data, t_host: float | None = None) -> list[Point]:
        """喂一段**原始串口字节**（安卓的 serial_data 解 base64 之后就是它）。

        返回这一段里解出的反演点。超过 `MAX_POINTS_PER_CALL` 的留到下次，
        一个都不丢。
        """
        if data is None:
            return self._take()
        if not isinstance(data, (bytes, bytearray, memoryview)):
            data = bytes(data)           # Chaquopy 传进来可能是 jarray
        with self._lock:
            for f in self._stream.feed(bytes(data), t_host=t_host):
                self._feed_frame(f)
            return self._take()

    def feed_frames(self, frames) -> list[Point]:
        """喂已经解好的 `Frame`（回放归档、自检用）。"""
        with self._lock:
            for f in frames:
                self._feed_frame(f)
            return self._take()

    def _feed_frame(self, f) -> None:
        self._n_frames += int(f.raw_primary)
        ch = int(f.channel)
        if ch < CHANNEL_MIN or ch > CHANNEL_MAX:
            self._n_out_of_range += 1      # 协议范围外：帧本身有问题
            return
        p = self._pipes.get(ch)
        if p is None:
            p = self._pipes[ch] = ChannelPipeline(
                ch, self._geom, wl=self._wl, rho=self._rho,
                need=self._need, kb_calibrated=CAL.CALIBRATED,
                timebase=self._tb, maxpts=PIPE_MAXPTS)
        p._link = self._stream
        before = len(p.toi_hist), len(p.td_hist)
        n_res_before = p.last_res
        p.feed(f, self._need)
        # 出没出新点，看 last_res 是不是换了对象 —— toi_hist 在 TOI 非有限
        # 时不会增长（nan 不进历史），不能拿它判。
        if p.last_res is not None and p.last_res is not n_res_before:
            self._pending.append(self._point(ch, p))
        del before

    def _take(self) -> list[Point]:
        out = self._pending[:MAX_POINTS_PER_CALL]
        del self._pending[:MAX_POINTS_PER_CALL]
        return out

    # ------------------------------------------------------------------
    # 把一次反演组装成 Point
    # ------------------------------------------------------------------
    def _point(self, ch: int, p: ChannelPipeline) -> Point:
        res, d = p.last_res, p.last_derived
        bl, auc = p.bl.baseline, p.bl.auc

        def f(x):
            x = float(x)
            return x if np.isfinite(x) else None

        toi = f(res.toi)
        thb = f(res.thb_uM) if toi is not None else None
        pt = Point(
            channel=ch, t=float(p.tb.now()), n_cycles=int(p.last_n),
            rso2=toi,
            hbo=f(res.c_hbo * 1e6) if toi is not None else None,
            hbr=f(res.c_hbr * 1e6) if toi is not None else None,
            thb=thb, thi=thb,
            mua=tuple(f(x) for x in np.asarray(res.mua).ravel()),
            baseline_ready=bl is not None,
            baseline_rso2_pct=f(bl.toi) if bl is not None else None,
            # ⚠️ 去重：`quality.update(physics_flags=res.flags)` 已经把
            #    compute_toi 的物理判据转达进 last_qflags 了，再把 res.flags
            #    拼一遍会让同一条消息在包里出现两次（实测「tHb 13.2 µM 越界」
            #    重复两遍）。两边都取是为了 quality 没跑过时也不丢物理判据。
            flags=_dedup([str(x) for x in p.last_qflags]
                         + [str(x) for x in res.flags]),
        )
        if d is not None:
            pt.d_hbo, pt.d_hbr, pt.d_thb = f(d.d_hbo), f(d.d_hbr), f(d.d_thb)
            pt.d_thi, pt.d_toi = f(d.d_thi), f(d.d_toi)
            pt.d_toi_rel, pt.thi_ratio = f(d.d_toi_rel), f(d.thi)
        if auc.ref_toi is not None:
            pt.auc_min, pt.auc_below_s = f(auc.value_min), f(auc.seconds)
        return pt

    # ------------------------------------------------------------------
    # 命令（基线 / AUC / 窗口长度）—— 语义全部沿用 BaselineManager，
    # **不要在安卓侧另写一套判断逻辑**
    # ------------------------------------------------------------------
    def capture_baseline(self) -> None:
        """各通道各取自己此刻的值当基线。一次操作、各通道各存各算。"""
        with self._lock:
            for p in self._pipes.values():
                p.capture_baseline()
                p.break_derived_line()

    def set_baseline_toi(self, toi: float, channel: int | None = None) -> bool:
        """手填 TOI 基线。

        ⚠️ **只作用在指定通道**（不给就是默认通道）。不广播 —— 操作者填的是
           看着某一路的读数填的，广播给别的通道等于替它们编一个基线。
        """
        with self._lock:
            ch = CHANNEL_MIN if channel is None else int(channel)
            p = self._pipes.get(ch)
            if p is None or not p.bl.set_manual_toi(float(toi)):
                return False
            p.break_derived_line()
            return True

    def reset_auc(self) -> None:
        with self._lock:
            for p in self._pipes.values():
                p.bl.reset_auc()
                p.break_auc_line()

    def set_avg(self, n: int) -> None:
        """改平均窗口长度（周期数）。各通道一起改。"""
        with self._lock:
            self._need = max(1, int(n))
            for p in self._pipes.values():
                p.resize(self._need)

    def reset(self, channels=None) -> None:
        """清掉测量态。不重置时间原点 —— 时间轴要连续。"""
        with self._lock:
            for ch in (list(self._pipes) if channels is None else channels):
                p = self._pipes.get(int(ch))
                if p is not None:
                    p.reset()
            if channels is None:
                self._pending.clear()

    # ------------------------------------------------------------------
    # 状态
    # ------------------------------------------------------------------
    def channels(self) -> tuple:
        """回传里出现过的通道号，升序。"""
        with self._lock:
            return tuple(sorted(self._pipes))

    def stats(self) -> dict:
        """链路与运行状态。安卓侧排障时取它。"""
        import sys
        with self._lock:
            st = self._stream
            return {
                "n_frames": self._n_frames,
                "n_dropped": st.n_dropped,
                "n_bad_checksum": st.n_bad_checksum,
                "n_short_cycles": st.n_short_cycles,
                "n_out_of_range_channel": self._n_out_of_range,
                "channels": list(sorted(self._pipes)),
                "cycles_by_channel": {c: st.cycles_of(c)
                                      for c in sorted(self._pipes)},
                "n_active": st.n_active,
                "frames_per_cycle": frames_per_cycle(st.n_active, st.wire_format),
                "wire_format": st.wire_format,
                "incomplete_detector_slots": sum(p._burst.n_incomplete for p in self._pipes.values()),
                "pending_points": len(self._pending),
                "avg_cycles": self._need,
                # 标定状态：交付时最容易被忽略、后果最重的两条
                "cal_version": CAL.VERSION,
                "calibrated": CAL.CALIBRATED,
                "cal_channel": CAL.CAL_CHANNEL,
                # 这份 G(λ) 属于哪个物理探头。G 是单台器件的装配属性，
                # 不跨机器转移 —— null 表示标定 JSON 没记，现场无法回查
                # 「手机上这份 G 是哪台机器的」。见 calibration_const.CAL_UNIT。
                "cal_unit": CAL.CAL_UNIT,
                # 运行环境：安卓上 numpy 是哪一版，装上就能看见
                "python": sys.version.split()[0],
                "numpy": np.__version__,
            }

    # ------------------------------------------------------------------
    # 指令字节（给 Java 透传用）
    # ------------------------------------------------------------------
    @staticmethod
    def build_command(run: bool, gear: int, channel: int) -> bytes:
        """造一条 26 字节指令帧，交给 Java 往串口写。

        ⚠️ Python 侧**没有下行通路**（安卓那边串口在 Java 手里），所以这里
           只负责造字节、不负责发。提供它是为了避免两边各拼一份 ——
           APK 现有的 `build_command_frame` 把 byte6（通道）恒置 0x00，
           于是没有任何办法单独关掉一个通道，而通道是**累加**的。

        byte4 启/停、byte5 强度、byte6 通道。详见 `protocol.build_cmd`。
        """
        return build_cmd(bool(run), int(gear), int(channel))
