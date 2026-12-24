"""采集表 → 逐次净光强。档内处理已在 acquire 完成，不能再滤一遍。"""

from __future__ import annotations

import csv
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from openpyxl import load_workbook

from srs_cal import hardware as hw, phantom
from srs_cal.chpipe import CycleAssembler, aggregate_window
from srs_cal.protocol import (ADC_FULL_SCALE, CHANNELS_ALL, CODE_BY_WAVELENGTH, Frame,
                              OLD_SAMPLE_RATE_HZ, SAMPLES_PER_SLOT, SLOTS_PER_CHANNEL, WIRE_GROUPED,
                              validate_slot_frames)
from srs_cal.robust import CYCLE_METHOD, burst_method
from srs_cal.serial_io import DEFAULT_SLOT_FRAMES


@dataclass
class Measurements:
    intensities: dict = field(default_factory=dict)
    records: list = field(default_factory=list)
    dark: dict = field(default_factory=lambda: defaultdict(list))
    warnings: list = field(default_factory=list)
    burst_method: str | None = None
    cycle_method: str = CYCLE_METHOD


def _table(sheet):
    rows = iter(sheet.values)
    header = next(rows, ())
    for row in rows:
        if row and row[0] is not None:
            yield dict(zip(header, row))


def _slots(book, path):
    if "逐帧" in book.sheetnames:
        yield from _table(book["逐帧"])
    else:
        side = path.with_name(path.stem + "_逐帧.csv")
        if not side.exists():
            raise ValueError(f"{path.name} 缺少逐帧表及配套 CSV")
        with side.open(encoding="utf-8-sig", newline="") as src:
            yield from csv.DictReader(src)


def _channel(value):
    if value in (None, "", "未知"):
        return None
    if str(value) not in {str(c) for c in CHANNELS_ALL}:
        raise ValueError(f"无效通道 {value!r}")
    return int(value)


def _read(path, selected, channel, skipped):
    book = load_workbook(path, read_only=True, data_only=True)
    try:
        meta = {r[0]: r[1] for r in book["元信息"].values} if "元信息" in book else {}
        details = {}
        if "明细" in book:
            for row in _table(book["明细"]):
                if row["block"] not in selected:
                    continue
                key = row["block"], int(row["take"])
                desc = (_channel(row.get("channel")), str(row.get("timestamp") or ""),
                        row.get("brightness_gear"))
                if details.setdefault(key, desc) != desc:
                    raise ValueError(f"{path.name} {key} 明细通道、时间或光强冲突")
        grouped = defaultdict(list)
        for row in _slots(book, path):
            if row["block"] not in selected:
                continue
            key = row["block"], int(row["take"])
            declared, stamp, gear = details.get(key, (None, "", None))
            actual = _channel(row.get("channel"))
            if declared and actual and actual != declared:
                raise ValueError(f"{path.name} {key} 逐帧通道与明细不符")
            ch = actual or declared
            if ch != channel:
                skipped.add((path.name, key, ch))
                continue
            grouped[key, stamp, gear].append(row)
        return meta, grouped
    finally:
        book.close()


def _integer(value):
    number = float(value)
    if not number.is_integer() or number < 0:
        raise ValueError(f"非法计数 {value!r}")
    return int(number)


def _frames(rows, channel, timed, slot_frames=SAMPLES_PER_SLOT):
    """旧六档表仅按 0...5 档相对时刻插值。不能对 grouped 猜测时序。"""
    prev_t, prev_id = {}, {}
    dark_id = defaultdict(lambda: -1)
    for i, row in enumerate(rows, 1):
        if _integer(row["seq"]) != i:
            raise ValueError("逐帧序号中断或重复")
        w, r = float(row["wavelength_nm"]), float(row["distance_cm"])
        if r not in hw.RHO_CM or (w != 0 and w not in CODE_BY_WAVELENGTH):
            raise ValueError(f"未知组合 {w}/{r}")
        adc = float(row["adc_raw"])
        if not np.isfinite(adc):
            raise ValueError("adc_raw 非有限值")
        if timed:
            t, cid = float(row["t_host"]), _integer(row["cycle_id"])
            clips = _integer(row["clipped_count"])
            after = _integer(row["clipped_after_skip"])
            if not np.isfinite(t) or t < prev_t.get(r, -np.inf) or cid < prev_id.get(r, 0):
                raise ValueError("接收时间或周期号回退")
            if after > clips or clips > slot_frames:
                raise ValueError("削顶计数异常")
            prev_t[r], prev_id[r] = t, cid
        else:
            # 旧表未保存周期号。要求近远两端的档序完全一致，缺暗时不能错配。
            index, slot = divmod((i - 1) // len(hw.RHO_CM), SLOTS_PER_CHANNEL)
            if CODE_BY_WAVELENGTH.get(w, 0) != slot:
                raise ValueError("旧表缺档或顺序异常，无法恢复六档时间")
            if not w:
                dark_id[r] += 1
            cid = dark_id[r]
            if cid != index or (i % 2 == 0 and float(rows[i - 2]["distance_cm"]) == r):
                raise ValueError("旧表远近端不成对")
            t = (cid * SLOTS_PER_CHANNEL + slot) * SAMPLES_PER_SLOT / OLD_SAMPLE_RATE_HZ
            clips = after = 0
        if not timed and (adc >= ADC_FULL_SCALE or adc <= -ADC_FULL_SCALE - 1):
            clips = after = 1
        yield Frame(w, r, adc, channel, b"", t_host=t, cycle_id=cid,
                    sample_count=slot_frames, clipped_count=clips, clipped_after_skip=after)


def replay_take(frames, wavelengths, window):
    """每次重贴独立回放，取末个完整窗口，短记录保留已有的完整轮并如实标明。"""
    assembler = CycleAssembler(wavelengths, hw.RHO_CM)
    cycles, flags, dark = [], [], defaultdict(list)
    for f in frames:
        if f.is_dark:
            dark[f.distance_cm].append(f.adc)
        result = assembler.feed(f)
        if result is not None:
            net, clips, _ = result
            cycles.append([[net[w, r] for r in hw.RHO_CM] for w in wavelengths])
            flags.append(clips)
    if not cycles:
        raise ValueError("没有两次全灭之间的完整轮，请检查波长、周期号及采集长度")
    mean, keep, rejected, clipped = aggregate_window(cycles[-window:], flags[-window:])
    if not keep.any():
        raise ValueError("取样段削顶或各路没有共同有效轮次")
    counts = dict(complete_cycles=len(cycles), incomplete_cycles=assembler.n_incomplete_cycles,
                  window_cycles=len(keep), kept_cycles=int(keep.sum()), clipped_cycles=clipped,
                  rejected_readings=rejected, kept_indices=np.flatnonzero(keep).tolist())
    return mean, counts, dark


def load_measurements(directory: Path, channel, wavelengths, selected, window):
    result = Measurements()
    skipped, seen, methods = set(), {}, set()
    by_block = defaultdict(list)
    for path in sorted(directory.glob("标定采集_*.xlsx")):
        meta, grouped = _read(path, selected, channel, skipped)
        for ((code, take), stamp, gear), rows in grouped.items():
            label = f"{path.name} {code}#{take}"
            if "adc_raw" not in rows[0]:
                raise ValueError(f"{label} 无 adc_raw，旧表请用 --legacy 单独对照")
            timed = "t_host" in rows[0]
            if not timed and meta.get("wire_format") == WIRE_GROUPED:
                raise ValueError(f"{label} 双组表缺少档时间，请使用新版 acquire 重新采集")
            if not timed and meta.get("ADC削顶次数（整档/取样段）") not in (None, "无"):
                raise ValueError(f"{label} 旧表报告削顶，无法定位到轮次，请重新采集")
            settings = {(validate_slot_frames(_integer(row.get("slot_frames") or SAMPLES_PER_SLOT)),
                         row.get("burst_method") or meta.get("burst_method")) for row in rows}
            if len(settings) != 1:
                raise ValueError(f"{label} 同一次采集中每档帧数或档内处理方式变化")
            slot_frames, method = settings.pop()
            signature = (timed, method, meta.get("wire_format"), meta.get("数据来源"), slot_frames)
            # 累积保存的同一次 take 可重复出现在多份工作簿。数据冲突时不静默覆盖。
            key = (channel, code, take, stamp or path.name)
            if key in seen:
                if seen[key] != (rows, signature, gear):
                    raise ValueError(f"{label} 与同一时间的记录不一致")
                continue
            seen[key] = (rows, signature, gear)
            methods.add(signature)
            if len(methods) != 1:
                raise ValueError("所选记录的时序、协议、数据来源、每档帧数或档内处理方式不一致，请分开标定")
            result.burst_method = method
            try:
                mean, counts, dark = replay_take(_frames(rows, channel, timed, slot_frames), wavelengths, window)
            except (KeyError, ValueError, TypeError) as exc:
                raise ValueError(f"{label} {exc}") from exc
            by_block[code].append(mean)
            for r, values in dark.items():
                result.dark[r].extend(values)
            result.records.append(dict(file=path.name, block=code, take=take, timestamp=stamp,
                                       channel=channel, brightness_gear=gear, slot_frames=slot_frames,
                                       wire_format=meta.get("wire_format"), **counts))
    if not by_block:
        raise ValueError(f"{directory} 没有通道 {channel} 的可用体模记录，请检查目录、通道和块名。"
                         "无通道记录的历史表可用 --legacy 对照。")
    timed, method, wire, source, slot_frames = next(iter(methods))
    if not timed:
        result.cycle_method = "nominal-six-slot-" + CYCLE_METHOD
        result.warnings.append("旧表按单组六档等间隔估算时间，缺少逐档削顶计数。")
    if method != burst_method(slot_frames):
        result.warnings.append("档内处理方法缺失或与当前算法不同，无法用档均值重做原始帧处理。")
    elif slot_frames != DEFAULT_SLOT_FRAMES:
        result.warnings.append(f"标定每档 {slot_frames} 帧，启动 online 时请指定 --slot-frames {slot_frames}。")
    if "模拟" in str(source):
        result.warnings.append("模拟数据，仅供软件测试。")
    if skipped:
        result.warnings.append(f"已跳过其他通道或未记录通道的 {len(skipped)} 条采集记录。")
    if any(r["window_cycles"] < window for r in result.records):
        result.warnings.append(f"部分记录不足 {window} 轮，使用实际可闭合的轮数。")
    result.intensities = {c: np.mean(by_block[c], axis=0) for c in phantom.BLOCK_CODES if c in by_block}
    return result
