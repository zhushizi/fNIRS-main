# -*- coding: utf-8 -*-
"""测量前按通道试调光强。只处理 FrameStream 的原始帧，不打开串口、不发送指令。

    python software/srs_cal/auto_brightness.py --demo
    python software/srs_cal/auto_brightness.py 记录.srsraw --channel 1 --max-gear 150

每路单独创建 AutoBrightness(channel, max_gear=台架核准上限, slot_frames=实际档长)。
从允许区间的中点 start_gear 起步，写完指令后调用 on_written(gear, time.perf_counter())。
每次排除当前档和不合适的半区，再取未试区间中点。亮档或全灭档峰值超限均降档复测，升档受 ADC 余量限制。
将未经显示滤波的整批 Frame 传给 feed(frames)，无数据时定时调用 check_timeout(now)。
只有 adjust 才有 next_gear。写出该档后再调用 on_written，保留原通道和档长。
调光峰值取档内每 10 帧有符号均值的最大绝对值。单帧削顶不单独触发降档。
亮档或全灭档的组均值超限即降档。信号合格时，偏亮可在一轮后降档，偏暗至少两轮才升档。
locked 表示亮档峰值进入目标区间。limited 表示信号合格但档位受限。两者都要完成全部确认轮。
调光结束后清空试调数据、重新建立测量基线。failed 仅表示试调失败，波形窗口保留采集并提示原因。
手动改档、重连、换档长或重新贴探头时丢弃实例。设备不回读实际光强。

参考 ninjaNIRS 的暗场与分档试测，以及 Brite 的测前调光。
https://pmc.ncbi.nlm.nih.gov/articles/PMC11482177/
https://www.brainproducts.com/support-resources/mobile-eeg-fnirs-liveamp-with-acticap-electrodes-and-artinis-brite/
本机同一通道五波长共用一档。下列阈值是台架试验初值，不能据此确定光照安全上限。
"""
from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Literal

import numpy as np

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from srs_cal import hardware, protocol as p
from srs_cal.quality import DARK_LEVEL_MAX, SATURATION_FRAC
from srs_cal.robust import aggregate, burst_sizes
from srs_cal.serial_io import DEFAULT_SLOT_FRAMES

# 光强控制看未补偿的 ADC，不能先除远端增益。波长均按线上顺序，列为近、远。
_SCAN = (0.0, *p.WAVELENGTHS_NM, 0.0)
_FS = p.ADC_FULL_SCALE
AUTO_MAX_GEAR = 250  # 两个桌面窗口的默认试调上限，实际使用时可按通道调低。
WRITE_TIMEOUT_S = 2.0


@dataclass(frozen=True)
class Criteria:
    """组均值峰值保留余量。弱光要求同时超过计数底限和档内分组波动。"""
    peak_limit: float = SATURATION_FRAC
    min_net: float = 10_000.0
    min_ratio: float = 10.0
    max_spread: float = 0.25   # 同档多轮净值极差 / 中位数
    confirm_cycles: int = 3  # 最终锁定、保留档位或判断弱光所需的完整轮数
    max_changes: int = 10
    peak_target: float = 0.80     # 五个波长、两个距离中最大的 |10 帧均值| / 正满量程
    peak_tolerance: float = 0.05  # 目标两侧各留 5 个百分点，避免频繁试档

    def __post_init__(self):
        if not (0 < self.peak_tolerance < self.peak_target
                and self.peak_target + self.peak_tolerance < self.peak_limit < 1
                and 0 < self.min_net < _FS
                and 0 < self.min_ratio < math.inf and 0 < self.max_spread < 1):
            raise ValueError("调光判据超出范围")
        if not (type(self.confirm_cycles) is int and 2 <= self.confirm_cycles <= 20
                and type(self.max_changes) is int and 1 <= self.max_changes <= 30):
            raise ValueError("确认轮数应为 2～20，调档次数应为 1～30")


@dataclass(frozen=True)
class Decision:
    channel: int
    gear: int
    action: Literal["adjust", "locked", "limited", "failed"]
    reason: str
    next_gear: int | None = None
    dark_warning: bool = False  # 沿用质量层旧暗电平告警，仅诊断


@dataclass
class _Slot:
    t: float
    level: np.ndarray
    noise: np.ndarray


def _slot(samples: list, skip: int, group: int) -> _Slot:
    # 首列接收时间。档内取样、工频分组和 MAD 沿用 robust.BurstAggregator。
    data = np.asarray(samples, dtype=float)
    # 净值和噪声仍剔除切换段。峰值在 feed 里从档首开始分组，覆盖切换段。
    groups = data[skip:, 1:].reshape(-1, group, 2).mean(axis=1)
    levels = [aggregate(col).value for col in groups.T]
    return _Slot(float(data[:, 0].mean()), np.array(levels), groups.std(axis=0))


def middle_gear(low: int, high: int) -> int:
    """含两端的整数档位区间，偶数个可选档时取较低的中点。"""
    return (low + high) // 2


class AutoBrightness:
    """一条物理通道的一次试调。feed 仅在产生新决策时返回，重复查询读 decision。"""

    def __init__(self, channel: int, *, max_gear: int, min_gear: int = 1,
                 slot_frames: int = DEFAULT_SLOT_FRAMES, criteria: Criteria = Criteria(),
                 wavelengths=hardware.DESKTOP_SRS_NM):
        if type(channel) is not int or channel not in p.CHANNELS_ALL:
            raise ValueError("通道号无效")
        if not (type(min_gear) is int and type(max_gear) is int
                and 1 <= min_gear <= max_gear <= p.BRIGHTNESS_MAX):
            raise ValueError("调光范围须为 1～255 内的整数，且下限不超过上限")
        self.channel = channel
        self.slot_frames = p.validate_slot_frames(slot_frames)
        self._skip, self._group = burst_sizes(self.slot_frames, p.SAMPLE_RATE_HZ)
        if self.slot_frames - self._skip < 2 * self._group:
            raise ValueError("自动调光至少需要两组完整的工频均值，请增加每档帧数")
        self.criteria = criteria
        self._active = hardware.srs_wavelengths(wavelengths).copy()
        self._indices = [p.WAVELENGTHS_NM.index(w) for w in self._active]
        self._low, self._high = min_gear, max_gear
        self.start_gear = middle_gear(min_gear, max_gear)
        self._fallback: int | None = None
        self._changes = 0
        self._rise_check = None
        self.gear: int | None = None
        self.decision: Decision | None = None

    @property
    def peak_fraction(self) -> float:
        """供锁定后显示本档的最大亮档组均值幅度（相对满量程）。"""
        return self._peak if self.gear is not None else 0.0

    @property
    def trials(self) -> int:
        """本次试调已写出的档位次数，包含起始档和回退复测。"""
        return self._changes + int(self.gear is not None)

    def on_written(self, gear: int, t_host: float) -> None:
        """收到本通道串口写完事件后开始采样。时钟与 Frame.t_host 一致。"""
        if type(gear) is not int or not self._low <= gear <= self._high:
            raise ValueError("档位超出本次可选范围")
        if not math.isfinite(t_host):
            raise ValueError("写入时刻无效")
        if self.gear is not None:
            if self.decision is None or self.decision.next_gear != gear:
                raise ValueError("非预期写入，手动调整请重新开始")
            if t_host < self._last:
                raise ValueError("写入时刻早于上次决策")
            self._changes += 1
        self.gear = gear
        self.decision = None
        self._written = self._last = t_host
        period = p.grouped_cycle_seconds(len(p.CHANNELS_ALL), self.slot_frames)
        self._deadline = t_host + (self.criteria.confirm_cycles + 3) * period + 1
        self._dark_warning = False
        self._key = None
        self._initial_dark = False
        self._can_resync = True  # 写入后，首个完整亮档结束前允许重新对齐一次
        self._samples = []
        self._slots = []
        self._nets = []
        self._noise = []
        self._peak = 0.0

    def _result(self, action, reason, target=None):
        self.decision = Decision(self.channel, self.gear, action, reason, target,
                                 self._dark_warning)
        return self.decision

    def check_timeout(self, now: float) -> Decision | None:
        """由上层定时轮询，确保单路断流也能结束试调。"""
        if self.gear is None or self.decision is not None:
            return None
        if now > self._deadline or now - self._last > 1.0:
            return self._result("failed", "通道超时，检查回传和档长")
        return None

    def feed(self, frames: Iterable[p.Frame]) -> Decision | None:
        """接收 FrameStream.feed 的完整批次。每个物理帧先 4 cm 后 3 cm。"""
        if self.gear is None or self.decision is not None:
            return None
        pairs = iter(frames)
        for far in pairs:
            near = next(pairs, None)
            if near is None or near.channel != far.channel:
                return self._result("failed", "缺少配对的远近探测器数据")
            if far.channel != self.channel or far.t_host < self._written:
                continue
            if (far.wire_format != p.WIRE_GROUPED or near.wire_format != p.WIRE_GROUPED
                    or far.distance_cm != p.FAR_CM or near.distance_cm != p.NEAR_CM
                    or far.sample_count != 1 or near.sample_count != 1
                    or far.sample_rate_hz != p.SAMPLE_RATE_HZ or near.sample_rate_hz != p.SAMPLE_RATE_HZ
                    or far.raw != near.raw or far.slot_key != near.slot_key
                    or far.t_host != near.t_host or not math.isfinite(far.t_host)
                    or far.t_host < self._last):
                return self._result("failed", "需要按接收顺序输入 500 Hz grouped 原始帧对")
            if self.check_timeout(far.t_host):
                return self.decision
            self._last = far.t_host
            if far.is_waiting:
                continue
            if far.slot_key != self._key:
                # 刚写完可能收到半个全灭档。完整首暗档可以直接用，残档不参与判超限或扣暗。
                if self._samples and (not self._initial_dark or len(self._samples) == self.slot_frames):
                    event = self._finish_slot(far)
                    if event:
                        return event
                self._initial_dark = self._key is None and far.is_dark
                self._key = far.slot_key
                self._samples = []
                if not self._slots and not far.is_dark:
                    continue
                if far.wavelength_nm != _SCAN[len(self._slots)]:
                    return self._result("failed", "波长顺序或扫描轮次异常")
            elif not self._samples:
                continue
            if len(self._samples) >= self.slot_frames:
                if self._can_resync:
                    # 双路启动可能延长首个时隙。丢弃整段，保留 key 以跳过同档余帧，
                    # 从下一次全灭重新取数。不重发指令，也不延长超时。
                    self._can_resync = False
                    self._samples.clear()
                    self._slots.clear()
                    self._peak = 0.0
                    self._dark_warning = False
                    continue
                name = "全灭档" if far.is_dark else f"{far.wavelength_nm:g} nm"
                return self._result("failed", f"实收档过长，{name} 至少 {len(self._samples) + 1} 帧，"
                                              f"设定 {self.slot_frames} 帧")
            if not math.isfinite(near.adc) or not math.isfinite(far.adc):
                return self._result("failed", "ADC 数据无效")
            self._samples.append((far.t_host, near.adc, far.adc))

            # 按档从第 1 帧开始分组，尾部不足一组不跨档。首暗档等边界确认后再算。
            if not self._initial_dark and len(self._samples) % self._group == 0:
                event = self._check_group(far.wavelength_nm, len(self._samples))
                if event:
                    return event
        return None

    def _check_group(self, wl, end: int) -> Decision | None:
        # 先分别平均两路有符号 ADC，再取幅值。单帧触顶只在原始波形中提示。
        group = self._samples[end - self._group:end]
        near = abs(sum(s[1] for s in group) / self._group)
        far = abs(sum(s[2] for s in group) / self._group)
        peak, rho = (near, p.NEAR_CM) if near >= far else (far, p.FAR_CM)
        if peak >= self.criteria.peak_limit * _FS:
            name = f"全灭档 {rho:g} cm" if wl == 0 else f"{wl:g} nm/{rho:g} cm"
            reason = f"{name} {self._group} 帧均值超限（{peak / _FS:.1%}）"
            if wl == 0:
                reason += "，若持续请检查遮光和电路"
            return self._adjust(False, reason)
        if wl != 0:
            self._peak = max(self._peak, peak / _FS)
        return None

    def _finish_slot(self, following: p.Frame) -> Decision | None:
        if len(self._samples) != self.slot_frames:
            return self._result("failed", "实收档缺帧，请核对档长和串口")
        cycle, wl = self._key
        if following.cycle_id != cycle + int(following.is_dark):
            return self._result("failed", "波长顺序或扫描轮次异常")
        if self._initial_dark:
            for end in range(self._group, self.slot_frames + 1, self._group):
                event = self._check_group(wl, end)
                if event:
                    return event
        slot = _slot(self._samples, self._skip, self._group)
        if wl == 0:
            self._dark_warning |= bool((np.abs(slot.level) > DARK_LEVEL_MAX).any())
        else:
            self._can_resync = False
        self._slots.append(slot)
        if len(self._slots) == len(_SCAN):
            event = self._evaluate_cycle()
            self._slots = [slot]  # 共用右侧暗档作为下一轮左侧暗档
            return event
        return None

    def _evaluate_cycle(self) -> Decision | None:
        left, *lights, right = self._slots
        if right.t <= left.t:
            return self._result("failed", "两次全灭时刻无法区分")

        # 仅反演波长参与弱光判定。按实际时刻插值两暗，档内噪声以分组均值的波动估算。
        nets, noise = [], []
        for i in self._indices:
            s = lights[i]
            a = (s.t - left.t) / (right.t - left.t)
            nets.append(s.level - ((1 - a) * left.level + a * right.level))
            noise.append(np.hypot(s.noise, np.maximum(left.noise, right.noise)))
        self._nets.append(nets)
        self._noise.append(noise)
        cfg = self.criteria
        low = round((cfg.peak_target - cfg.peak_tolerance) * _FS)
        high = round((cfg.peak_target + cfg.peak_tolerance) * _FS)
        peak = round(self._peak * _FS)
        confirmed = len(self._nets) >= cfg.confirm_cycles
        if not confirmed:
            # 只提前试下一档。目标区间内、无调档空间或达到次数上限时必须等满确认轮。
            can_raise = (peak < low and len(self._nets) >= 2
                         and self.gear < self._high and self._rise_room() >= 1)
            can_lower = peak > high and self.gear > self._low
            if self._changes >= cfg.max_changes or not (can_raise or can_lower):
                return None

        values = np.asarray(self._nets)
        noise = np.maximum(1.0, np.asarray(self._noise))
        required = np.maximum(cfg.min_net, cfg.min_ratio * noise)
        ratios = values / required
        if not confirmed and (ratios < 1).any():
            return None
        k, i, j = np.unravel_index(ratios.argmin(), ratios.shape)
        weak = f"{self._active[i]:g} nm/{p.DISTANCES_CM[j]:g} cm 净值 {values[k, i, j]:.0f}"
        if (values <= 0).any() or (values < 3 * noise).all(axis=1).any():
            return self._result("failed", "反演波长缺少可靠亮暗响应，请检查探头")
        typical = np.median(values, axis=0)
        if (np.ptp(values, axis=0) > cfg.max_spread * typical).any():
            if not confirmed:
                return None
            return self._result("failed", "轮间净值波动过大，请固定探头后重试")
        # 升档必须有实测响应。越过目标后回退到同一档时，重新验收该档。
        if self._rise_check is not None:
            prior_gear, before, mask = self._rise_check
            if self.gear > prior_gear:
                improved = (np.median(typical / before) > 1 if mask is None
                            else (typical[mask] > before[mask]).all())
                if not improved:
                    if not confirmed:
                        return None
                    return self._result("failed", "升档后净值未增加，请检查指令、光源或贴合")
            self._rise_check = None
        if (ratios >= 1).all():
            info = f"{len(values)} 轮通过，亮档 {self._group} 帧均值最高 {self._peak:.1%}，{weak}"
            if low <= peak <= high:
                return self._result("locked", info)
            if peak < low:
                self._rise_check = (self.gear, typical, None)
            return self._adjust(peak < low, info, usable=True)

        # 同一路持续偏弱才加亮，孤立的高噪声轮次不能被中位数掩盖。
        persistent = (ratios < 1).all(axis=0)
        if not np.array_equal(persistent, (ratios < 1).any(axis=0)):
            return self._result("failed", f"{weak}，信号质量不稳定，请重新试调")
        if peak >= high:
            return self._result("failed", f"{weak} 偏弱，但亮档 {self._group} 帧均值已达 {self._peak:.1%}，请检查贴合")
        self._rise_check = (self.gear, typical, persistent)
        return self._adjust(True, f"{weak}，低于试调目标 {required[k, i, j]:.0f}")

    def _rise_room(self) -> int:
        peak = max(self._peak, 1 / _FS)
        return int(self.gear * (self.criteria.peak_limit - self._peak) / peak)

    def _adjust(self, up: bool, why: str, *, usable: bool = False) -> Decision:
        # 只有经过完整质量检查且低于硬限制的档位，才允许在无法达到目标时保留。
        def exhausted(reason):
            if usable:
                return self._result("limited", f"{reason}，未进入目标区间，{why}")
            return self._result("failed", f"{reason}，{why}")

        g = self.gear
        cfg = self.criteria
        if self._changes >= cfg.max_changes:
            return exhausted("已达到试调次数上限")
        # 二分区间只含尚未测过的档位。合格但偏暗的档位单独保留，以备回退。
        if up:
            if usable:
                self._fallback = g
            self._low = g + 1
        else:
            self._rise_check = None
            self._high = g - 1

        if self._low > self._high:
            if not up and self._fallback is not None and self._fallback < g:
                # 相邻档跨过目标区间。实际写回低档并重新验收，不沿用旧测量。
                target = self._fallback
                self._low = self._high = target
                self._fallback = None
                return self._result("adjust", f"{why}，回退复测", target)
            return exhausted("已达可用档位上限" if up else "已达可用档位下限")

        target = middle_gear(self._low, self._high)
        if up:
            # 若当前最亮一路已接近硬限制，仅收小这一次的升幅。
            # 档位和光强不严格成比例，不用估计值永久裁掉尚未实测的区间。
            room = self._rise_room()
            if room < 1:
                return exhausted("最强一路已无足够升档余量")
            target = min(target, g + room)
        return self._result("adjust", why, target)


def _show(event: Decision) -> None:
    target = "" if event.next_gear is None else f" → {event.next_gear}"
    warning = "（暗电平超过项目告警线，请复核）" if event.dark_warning else ""
    print(f"CH{event.channel}  {event.gear}{target}  {event.action}  {event.reason}{warning}")


def _replay(path: Path, channel: int, gear: int | None, limit: int) -> None:
    """固定光强的归档只能验证第一步，不能假定后面的记录已经换成新档位。"""
    from srs_cal.archive import archive_sample_rate, read_header, read_records

    header = read_header(path)
    if header.get("wire_format") != p.WIRE_GROUPED or archive_sample_rate(header) != p.SAMPLE_RATE_HZ:
        raise ValueError("仅支持当前 500 Hz grouped 归档")
    sent = header.get("channel_sent")
    recorded = header.get("gear") if sent == channel else None
    if gear is None:
        gear = recorded
    if gear is None or (recorded is not None and gear != recorded):
        raise ValueError("请用 --gear 提供该通道的实际下发档位，且不能与记录冲突")
    count = header.get("slot_frames_by_channel", {}).get(str(channel))
    if count is None and sent == channel:
        count = header.get("slot_frames")
    if count is None:
        raise ValueError("缺少该通道的每档帧数")
    controller = AutoBrightness(channel, max_gear=limit, slot_frames=count,
                                wavelengths=header.get("wavelengths_active_nm", hardware.DESKTOP_SRS_NM))
    stream = p.FrameStream(wire_format=p.WIRE_GROUPED)
    stream.set_slot_frames(channel, count)
    for t, raw in read_records(path):
        if controller.gear is None:
            controller.on_written(gear, t)
        event = controller.check_timeout(t) or controller.feed(stream.feed(raw, t_host=t))
        if event:
            _show(event)
            return
    raise ValueError("归档内没有足够的完整轮次")


def _demo() -> None:
    """两个虚拟探头。用协议造帧验证升档、降档和锁定，全程无串口。"""
    for ch, gain in [(1, 18_000), (2, 50_000)]:
        control = AutoBrightness(ch, max_gear=250)
        stream = p.FrameStream(wire_format=p.WIRE_GROUPED)
        stream.set_slot_frames(ch, control.slot_frames)
        gear, t = control.start_gear, 0.0
        while True:
            control.on_written(gear, t)
            while control.decision is None:
                for wl in _SCAN[:-1]:
                    net = gain * gear if wl else 0
                    raw = p.build_grouped_frame(wl, 30_000 + min(net, 8_000_000),
                                                min(_FS, 20_000 + 2 * net), ch)
                    for _ in range(control.slot_frames):
                        t += 1 / p.SAMPLE_RATE_HZ
                        if control.feed(stream.feed(raw, t_host=t)):
                            break
                    if control.decision:
                        break
            _show(control.decision)
            if control.decision.action != "adjust":
                break
            gear = control.decision.next_gear


def main() -> None:
    parser = argparse.ArgumentParser(description="SRS 测前试调，离线演示或只读回放，无串口操作")
    parser.add_argument("archive", nargs="?", type=Path, help="固定档位的 .srsraw 记录")
    parser.add_argument("--demo", action="store_true", help="模拟两个通道的试调流程")
    parser.add_argument("--channel", type=int, choices=p.CHANNELS_ALL)
    parser.add_argument("--gear", type=int, help="回放通道的已知档位，默认读取同通道下发记录")
    parser.add_argument("--max-gear", type=int, help="本次回放允许的档位上限，须自行指定")
    args = parser.parse_args()
    if args.demo and args.archive is None:
        _demo()
    elif args.archive and not args.demo and args.channel is not None and args.max_gear is not None:
        try:
            _replay(args.archive, args.channel, args.gear, args.max_gear)
        except (OSError, ValueError) as exc:
            parser.error(str(exc))
    else:
        parser.error("请选择 --demo 或指定 归档路径 --channel 通道 --max-gear 上限")


if __name__ == "__main__":
    main()
