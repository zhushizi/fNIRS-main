# -*- coding: utf-8 -*-
"""SRS 体模标定。运行 python -m srs_cal.calibrate_srs --help 查看命令行选项。

每个通道分别标定。同一体模内每次采集等权，体模之间等权。
留一误差使用拟合至器件波长的体模参数，只评价光学反演。
"""
from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path
from zipfile import BadZipFile

import numpy as np

_HERE = Path(__file__).resolve().parent
if not __package__:
    sys.path.insert(0, str(_HERE.parent))

from srs_cal import hardware as hw, phantom
from srs_cal.calibrate import calibrate_gain
from srs_cal.calibration_data import Measurements, load_measurements
from srs_cal.forward import predicted_slope
from srs_cal.protocol import CHANNELS_ALL, EXPECTED_CHANNEL

WL = hw.DESKTOP_SRS_NM
RHO = hw.RHO_CM
N = phantom.REFRACTIVE_INDEX
DATA_DIR = _HERE / "标定采集"
CAL_DIR = _HERE / "标定参数"
DOCS_FIG = _HERE.parent.parent / "docs" / "验证图"


def load_measured(data_dir: Path = DATA_DIR,
                  quiet: bool = False, *,
                  burst_methods: dict | None = None, channel: int | None = None) -> tuple[dict, dict, dict, dict]:
    """把「逐帧」表读成 {块: {(λ,ρ): [逐帧值]}}，暗采单独返回。

    读逐帧而不是汇总，是为了能算批均值标准误 —— 相邻帧相关时
    std/√n 会把不确定度低估几十倍（2026-10-09 实测 r=0.07~0.30）。

    按**列名**取值，不按列号 —— 「逐帧」表的列变过一次（新增 adc_net），
    按列号读会在换固件后静默读错一列。两种格式都要能读：

        A 旧      adc，**无** λ=0 行   ← 原始值；暗来自单独的 DARK 块文件
        B 过渡    adc，**有** λ=0 行   ← 信号已逐周期扣暗（实测与「明细」逐行相等）
        C 新      adc_raw + adc_net    ← 取 adc_net

    判据按这个顺序：有 adc_net 就是 C；否则看有没有 λ=0 行，有就是 B，
    没有就是 A。只按列名判会把 B 当成 A 再扣一次暗。

    返回 (by_era, dark, era, takes)。各块**一律是扣暗后的值**，下游不得再扣。
    可选的 burst_methods 收集每块实际用到的档内处理方法，供导出时核对。
    era 记每个块来自哪个时代：'slot' = 有暗时隙，'legacy' = 旧固件。
    ⚠️ 两个时代**不能混算**：旧固件只能整场扣一次暗，810 的 4cm 因此
       偏 2~7 倍；加暗时隙后同一块的 810 偏离回到 ±0.03。混在一起
       G(810) 的块间离散会被拖到 0.34，整条标定作废。
    """
    import openpyxl

    by_era: dict[str, dict] = {"slot": {}, "legacy": {}}
    dark: dict = {}
    pend: list[tuple[str, dict]] = []     # 旧格式，待全局 DARK 到齐
    era: dict[str, set] = {}              # 块 -> {'slot','legacy'}
    seen: set = set()                     # (块, take, 时间戳) 全局去重
    skipped_blk: set = set()              # 非体模块名（AIR 等诊断采集）
    for fp in sorted(data_dir.glob("标定采集_*.xlsx")):
        wb = openpyxl.load_workbook(fp, read_only=True, data_only=True)
        if "逐帧" not in wb.sheetnames:
            wb.close()
            continue
        rows = list(wb["逐帧"].values)
        method = None
        if burst_methods is not None and "元信息" in wb.sheetnames:
            method = next((r[1] for r in wb["元信息"].values
                           if len(r) > 1 and r[0] == "burst_method"), None)
        # 「明细」给出每个 take 的时间戳 —— 用它做全局去重。
        # ⚠️ 采集软件是**累积保存**：每存一次都把本次会话已有的 take 全写进去，
        #    所以后一个文件常常是前一个的超集。不去重会把同一次采集算好几遍，
        #    均值不变，但批均值标准误会被虚假地缩小 √n 倍。
        stamp, channels = {}, {}
        if "明细" in wb.sheetnames:
            detail = list(wb["明细"].values)
            ch_idx = detail[0].index("channel") if detail and "channel" in detail[0] else None
            for r in detail[1:]:
                if r and r[0] is not None:
                    stamp[(r[0], r[1])] = r[2]
                    if ch_idx is not None:
                        channels[r[0], r[1]] = r[ch_idx]
        wb.close()
        if not rows:
            continue
        hdr = {str(c): i for i, c in enumerate(rows[0]) if c}
        need = ("block", "wavelength_nm", "distance_cm")
        if not all(k in hdr for k in need):
            print(f"  ⚠️ 跳过 {fp.name}：「逐帧」表头不认识 {rows[0]}")
            continue
        # 新表优先用 adc_net（已扣暗）；旧表只有 adc
        col = hdr.get("adc_net", hdr.get("adc"))
        if col is None:
            print(f"  ⚠️ 跳过 {fp.name}：既无 adc_net 也无 adc 列")
            continue
        ib, iw, ir = hdr["block"], hdr["wavelength_nm"], hdr["distance_cm"]
        this: dict[str, dict] = {}
        this_dark: dict = {}
        has_slot = False
        new_takes = set()
        for r in rows[1:]:
            if not r or r[ib] is None:
                continue
            if channel and channels.get((r[ib], r[1])) not in (None, "未知", channel):
                continue
            w = float(r[iw])
            if w == 0.0 or r[ib] == "DARK":
                has_slot = has_slot or w == 0.0
                src = hdr.get("adc_raw", col)
                if r[src] is None:
                    continue
                this_dark.setdefault(float(r[ir]), []).append(float(r[src]))
                continue
            if r[col] is None:
                continue
            if r[ib] not in phantom.BLOCK_CODES:
                # AIR（空测，探头悬空）等诊断用块名：不是体模，绝不能进标定。
                # measured_slopes 会对块名做 BLOCK_CODES.index()，漏过去会抛
                # ValueError；更糟的是若借用了真块名，会被静默当成真数据。
                skipped_blk.add(str(r[ib]))
                continue
            if (r[ib], r[1], stamp.get((r[ib], r[1]))) in seen:
                continue                      # 这一次采集在前面的文件里已经收过
            new_takes.add((r[ib], r[1], stamp.get((r[ib], r[1]))))
            this.setdefault(r[ib], {}).setdefault(
                (w, float(r[ir])), []).append(float(r[col]))

        dup = len(stamp) - len(new_takes)
        seen |= new_takes
        fmt = "C 新" if "adc_net" in hdr else ("B 过渡" if has_slot else "A 旧")
        if fmt == "A 旧":
            # 只有这一种需要在这里扣：暗在**另一个文件**的 DARK 块里，
            # 所以用全局累积的 dark，而不是本文件的。
            pend.append((fp.name, this))
        else:
            for b, combos in this.items():
                if burst_methods is not None:
                    burst_methods.setdefault(b, set()).add(method)
                tgt = by_era["slot"].setdefault(b, {})
                for k, vals in combos.items():
                    tgt.setdefault(k, []).extend(vals)
                era.setdefault(b, set()).add("slot")
        for rho, vals in this_dark.items():
            dark.setdefault(rho, []).extend(vals)
        if not quiet:
            print(f"  {fp.name}  [{fmt}]  新增 {sorted(this)}"
                  + (f"  （跳过 {dup} 个重复 take）" if dup else ""))

    # 旧格式：暗来自单独的 DARK 文件，必须等全部读完才知道
    if pend:
        d = {rho: float(np.mean(v)) for rho, v in dark.items()}
        for name, this in pend:
            if not d:
                print(f"  ⚠️ 跳过 {name}：旧格式且全目录都没有 DARK 块")
                continue
            for b, combos in this.items():
                tgt = by_era["legacy"].setdefault(b, {})
                for (w, rho), vals in combos.items():
                    off = d.get(rho, 0.0)
                    tgt.setdefault((w, rho), []).extend(v - off for v in vals)
                era.setdefault(b, set()).add("legacy")
    if skipped_blk and not quiet:
        print(f"  ℹ️ 已排除非体模块名（不进标定）：{sorted(skipped_blk)}")
    # 每块采了几次（去重后）。标定文件要如实写明有没有重贴合 —— 写死成
    # 「每块 1 次」在 12 块×3 次之后就是假话，而 online.py 会原样显示它。
    takes: dict[str, list] = {}
    for b, t, ts in seen:
        takes.setdefault(b, []).append((t, ts))
    for b in takes:
        takes[b].sort(key=lambda x: str(x[1]))
    # ⚠️ 同一块可能两个时代都有（旧固件采过、换固件后又采了）。
    #    **绝不能合并** —— 旧的 810 是坏的，合进来会把它拖回去。
    #    这里只返回原始的分时代结构，由调用方挑。
    return by_era, dark, era, takes


def batch_se(x, n_batch: int = 10) -> float:
    """批均值法的均值标准误。相邻帧相关时 std/√n 不成立。"""
    x = np.asarray(x, float)
    k = len(x) // n_batch
    if k < 2:
        return float("nan")
    m = x[:k * n_batch].reshape(n_batch, k).mean(axis=1)
    return float(m.std(ddof=1) / np.sqrt(n_batch))


def measured_slopes(blocks: dict, dark: dict) -> tuple[list, np.ndarray, np.ndarray]:
    """→ (块码, 斜率(n_blk,n_wl), 斜率不确定度(n_blk,n_wl))。

    ⚠️ `blocks` 进来时**已经扣过暗**（由 load_measured 按文件格式完成）。
       这里不能再扣 —— 对新格式会扣两次。`dark` 只用于留档/报告。
    """
    codes = sorted(blocks, key=lambda c: phantom.BLOCK_CODES.index(c))
    S = np.full((len(codes), WL.size), np.nan)
    U = np.full_like(S, np.nan)
    for i, c in enumerate(codes):
        for j, w in enumerate(WL):
            a3 = np.asarray(blocks[c][(w, RHO[0])], float)
            a4 = np.asarray(blocks[c][(w, RHO[1])], float)
            S[i, j] = np.log10(a3.mean() / a4.mean()) / (RHO[1] - RHO[0])
            U[i, j] = np.hypot(batch_se(a3) / (a3.mean() * np.log(10)),
                               batch_se(a4) / (a4.mean() * np.log(10)))
    return codes, S, U


# ---------------------------------------------------------------------------
def recover_mua(slope: np.ndarray, musp: np.ndarray, gain=None) -> np.ndarray:
    """斜率 → μeff → μa。用产品代码本身，不是复制品。

    μs′ 取体模认证值 —— 体模上 μs′ 是已知的，用它可以把「斜率测得准不准」
    与「μs′ 假设对不对」分开。在体时 μs′ 要靠先验，那是另一个误差源。
    """
    from fnirs_pipeline.srs import mua_from_mueff, slope_to_mueff

    s = np.asarray(slope, float)
    if gain is not None:
        s = s - np.asarray(gain, float)
    return mua_from_mueff(slope_to_mueff(s, RHO), musp)


def _fit(per, mueff, target):
    if target is None:
        return per.mean(axis=0)
    # 保留旧的可选经验修正。留一时同样重拟合，不能借用留出体模。
    if len(per) < 3 or np.ptp(mueff) <= 0:
        raise ValueError("μeff 趋势拟合需要至少三个训练块且 μeff 有变化")
    coef = np.polyfit(mueff, per, 1)
    return coef[0] * target + coef[1]


def _validate(codes, per, reference, scattering, mueff, target):
    errors, relative = [], []
    for i, code in enumerate(codes):
        train = np.arange(len(per)) != i
        delta = per[i] - _fit(per[train], mueff[train], target)
        slope = predicted_slope(reference[i], scattering[i], RHO, N) + delta
        estimate = recover_mua(slope, scattering[i])
        if not np.isfinite(estimate).all():
            raise ValueError(f"{code} 留一反演失败，检查净光强、削顶及体模选择")
        errors.append(delta)
        relative.append((estimate / reference[i] - 1) * 100)

    def rms(x, axis=None):
        return np.sqrt(np.mean(np.square(x), axis=axis))

    return {
        "method": "leave-one-phantom-out", "blocks": codes,
        "slope_rmse_per_wl": rms(errors, 0).tolist(),
        "slope_rmse": float(rms(errors)),
        "mua_relative_rmse_pct_per_wl": rms(relative, 0).tolist(),
        "mua_relative_rmse_pct": float(rms(relative)),
        "mua_max_abs_relative_error_pct": float(np.max(np.abs(relative))),
        "mua_signed_relative_error_pct_by_block": dict(zip(codes, np.asarray(relative).tolist())),
    }


def fit_calibration(data, wl, channel, window, dropped, target=None):
    codes = list(data.intensities)
    if len(codes) < 2:
        raise ValueError("至少需要两块不同体模才能逐块留一验证。"
                         "请用 --data 指向直接包含标定采集_*.xlsx 的单批目录。")
    if target is not None and (not np.isfinite(target) or target <= 0 or len(codes) < 4):
        raise ValueError("--at-mueff 要求正的有限值和至少四块体模")
    I = np.array(list(data.intensities.values()))
    if not np.isfinite(I).all() or not (I > 0).all():
        raise ValueError("净光强必须是正的有限值")
    result = calibrate_gain(I, wl, RHO, block_codes=tuple(codes), refractive_index=N)
    per = result.per_block_gain
    sel = [phantom.BLOCK_CODES.index(c) for c in codes]
    mua, musp = (table[sel] for table in phantom.interpolate_to(wl))
    mueff = np.sqrt(3 * mua * (mua + musp))[:, 1]
    gain = _fit(per, mueff, target)
    validation = _validate(codes, per, mua, musp, mueff, target)
    offset = per.mean(axis=1) - per.mean()
    residual = per - offset[:, None] - per.mean(axis=0)
    counts = {c: sum(row["block"] == c for row in data.records) for c in codes}
    warnings = list(data.warnings)
    if 950 in wl:
        warnings.append("950 nm 通常只作参考，本次显式纳入，仅用于工程对照。")
    if target is not None:
        warnings.append(f"按 {wl[1]:g} nm 的 μeff 趋势推算 G，目标 {target:g} cm⁻¹，属经验修正。")
    warnings.extend(result.flags)
    warnings.append("k/b 未标定。体模 μa 参考值由厂家参数拟合，误差不能换算为人体血氧误差。")
    dark = [float(np.mean(data.dark[r])) if data.dark.get(r) else 0.0 for r in RHO]
    return {
        "version": "srs-phantom-v2", "created": datetime.now().isoformat(timespec="seconds"),
        "channel": channel, "wavelengths_nm": wl.tolist(), "rho_cm": RHO.tolist(),
        "refractive_index_phantom": float(N), "gain_correction": gain.tolist(),
        "dark_level_archive_only": [dark for _ in wl], "k": 1.0, "b": 0.0,
        "source_blocks": codes, "excluded_blocks": sorted(dropped),
        "n_takes_per_block": min(counts.values()), "source_takes_by_block": counts,
        "source_records": data.records, "burst_method": data.burst_method,
        "calibration_cycle_method": data.cycle_method, "window_cycles": window,
        "at_mueff": target, "dispersion_per_wl": result.dispersion.tolist(),
        "sigma_flat": float(offset.std(ddof=1)), "sigma_spectral": float(residual.std(ddof=1)),
        "per_block_gain": dict(zip(codes, per.tolist())),
        "mean_net_adc_by_block": dict(zip(codes, I.tolist())),
        "validation": validation, "caveats": warnings,
    }


def validation_report(doc):
    wls = doc["wavelengths_nm"]
    labels = [f"{w:g} nm" for w in wls]
    v = doc["validation"]
    lines = [f"# 通道 {doc['channel']} 体模标定验证", "",
             f"采用 {'、'.join(doc['source_blocks'])}。排除 {', '.join(doc['excluded_blocks']) or '无'}。",
             f"档内处理 {doc['burst_method'] or '未知'}，轮次处理 {doc['calibration_cycle_method']}。",
             f"留一验证 μa 相对 RMSE 为 {v['mua_relative_rmse_pct']:.2f}%，"
             f"最大绝对相对误差为 {v['mua_max_abs_relative_error_pct']:.2f}%。", "",
             "| 波长 | G | 块间标准差 | 留一 μa 相对 RMSE |", "|---|---:|---:|---:|"]
    for w, g, sd, e in zip(labels, doc["gain_correction"], doc["dispersion_per_wl"],
                           v["mua_relative_rmse_pct_per_wl"]):
        lines.append(f"| {w} | {g:+.6f} | {sd:.6f} | {e:.2f}% |")
    lines += ["", "## 各体模留一反演相对误差", "", "| 体模 | " + " | ".join(labels) + " |",
              "|---|" + "---:|" * len(wls)]
    for code, errors in v["mua_signed_relative_error_pct_by_block"].items():
        lines.append(f"| {code} | " + " | ".join(f"{e:+.2f}%" for e in errors) + " |")
    lines += ["", "## 采集记录", "", "| 体模 | 次序 | 光强 | 保留 / 窗口 | 削顶轮 | 来源 |",
              "|---|---:|---:|---:|---:|---|"]
    for rec in doc["source_records"]:
        gear = rec.get("brightness_gear")
        lines.append(f"| {rec['block']} | {rec['take']} | {gear if gear is not None else '—'} | "
                     f"{rec['kept_cycles']} / {rec['window_cycles']} | {rec['clipped_cycles']} | "
                     f"{rec['file']} |")
    lines += ["", "## 使用限制", ""] + [f"- {w}" for w in doc["caveats"]]
    return "\n".join(lines) + "\n"


def _codes(text):
    codes = {v.strip().upper() for v in text.split(",") if v.strip()}
    unknown = codes.difference(phantom.BLOCK_CODES)
    if unknown:
        raise ValueError(f"体模编号不存在 {sorted(unknown)}")
    return codes


def _legacy_data(directory, wl, selected, channel):
    # 旧格式可能没有通道列。只作历史对照，不能标成某个探头的在线参数。
    eras, dark, _, takes = load_measured(directory, channel=channel)
    blocks = eras["slot"] or eras["legacy"]
    data = Measurements(dark=dark, cycle_method="legacy-independent-means")
    for c in phantom.BLOCK_CODES:
        if c not in selected or c not in blocks:
            continue
        data.intensities[c] = np.array([[np.mean(blocks[c][w, r]) for r in RHO] for w in wl])
        for take, stamp in takes.get(c, []):
            data.records.append(dict(block=c, take=take, timestamp=stamp, file="旧表",
                                     kept_cycles="—", window_cycles="—", clipped_cycles="—"))
    data.warnings.append("历史对照可能包含未知通道，按各路独立均值处理。")
    return data


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="SRS 体模标定与逐块留一验证")
    ap.add_argument("--data", type=Path, default=DATA_DIR, help="直接包含标定采集_*.xlsx 的目录")
    ap.add_argument("--channel", type=int, choices=CHANNELS_ALL, default=EXPECTED_CHANNEL)
    ap.add_argument("--wavelengths", "--wl", nargs="+", help="按升序指定波长，逗号或空格分隔。默认 770,810,850")
    ap.add_argument("--include", "--blocks", default="", help="只使用指定体模，如 A2,A3,A4,B3")
    ap.add_argument("--exclude", default="", help="排除指定体模，如 C2,D4")
    ap.add_argument("--window", type=int, default=hw.DESKTOP_AVG_CYCLES, help="每次采集取末尾的完整轮数，默认 20")
    ap.add_argument("--legacy", action="store_true", help="历史表独立均值对照，不导出在线参数")
    ap.add_argument("--at-mueff", type=float, help="可选的 μeff 趋势修正，至少四块")
    ap.add_argument("--fig", action="store_true", help="另出验证图到 docs/验证图/")
    ap.add_argument("--emit-cal", nargs="?", const="auto", metavar="PATH",
                    help="导出 JSON 和同名验证报告。省略路径时自动命名")
    ap.add_argument("--report", type=Path, help="指定 Markdown 验证报告路径，也可单独使用")
    a = ap.parse_args(argv)
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    try:
        wl = hw.srs_wavelengths([float(w) for v in a.wavelengths for w in v.split(",") if w]
                                if a.wavelengths else WL)
        if not 1 <= a.window <= 300:
            raise ValueError("--window 须在 1～300 轮之间")
        include, drop = _codes(a.include), _codes(a.exclude)
        if include & drop:
            raise ValueError("同一体模不能同时选入和排除")
        selected = (include or set(phantom.BLOCK_CODES)) - drop
        if a.legacy:
            if a.emit_cal:
                raise ValueError("--legacy 只支持历史对照，可用 --report 保存报告")
            data = _legacy_data(a.data, wl, selected, a.channel)
        else:
            data = load_measurements(a.data, a.channel, wl, selected, a.window)
        missing = include.difference(data.intensities)
        if missing:
            raise ValueError(f"当前通道缺少指定体模 {sorted(missing)}")
        doc = fit_calibration(data, wl, a.channel, a.window, drop, a.at_mueff)
        report = validation_report(doc)
        print(report)
        path = None
        if a.emit_cal:
            name = f"标定_ch{a.channel}_" + "-".join(f"{w:g}" for w in wl)
            path = (CAL_DIR / f"{name}_{datetime.now():%Y%m%d_%H%M%S_%f}.json"
                    if a.emit_cal == "auto" else Path(a.emit_cal))
            if path.suffix.lower() != ".json":
                raise ValueError("--emit-cal 要求 .json 路径")
        report_path = a.report or (path.with_suffix(".md") if path else None)
        if report_path and report_path.suffix.lower() != ".md":
            raise ValueError("--report 要求 .md 路径")
        if a.fig:
            make_figure(doc)
        if path:
            payload = json.dumps(doc, ensure_ascii=False, indent=2, allow_nan=False)
            path.parent.mkdir(exist_ok=True, parents=True)
            path.write_text(payload + "\n", encoding="utf-8")
            slot_frames = data.records[0]["slot_frames"]
            print(f'在线加载命令  python -m srs_cal.online --cal "{path.resolve()}" --slot-frames {slot_frames}')
        if report_path:
            report_path.parent.mkdir(exist_ok=True, parents=True)
            report_path.write_text(report, encoding="utf-8")
            print(f"验证报告  {report_path}")
    except (ValueError, KeyError, TypeError, OSError, BadZipFile) as exc:
        print(f"标定失败，{exc}", file=sys.stderr)
        return 1
    return 0


def so2_cost(n_mc: int = 4000, sigma_slope: float = 0.01,
             so2_true: float = 70.0, thb_uM: float = 60.0) -> list:
    """同一斜率噪声下，四波长 vs 三波长的 SO₂ 离散。

    只比**相对**放大倍数，所以 sigma_slope 取多少不影响结论 ——
    反演在这个量级上近似线性。
    """
    from fnirs_pipeline.srs import (hemoglobin_extinctions, mua_to_toi,
                                    musp_power_law, slope_to_mueff)
    from srs_cal.forward import predicted_slope as fwd

    rng = np.random.default_rng(0)
    out = []
    for name, wl in (("670/770/810/850（设计）", np.array([670., 770., 810., 850.])),
                     ("670/770/850（若弃 810）", np.array([670., 770., 850.])),
                     ("670/850（最少两路）", np.array([670., 850.]))):
        E = hemoglobin_extinctions(list(map(float, wl)), hw.EXTINCTION_TABLE)
        c = np.array([thb_uM * so2_true / 100, thb_uM * (1 - so2_true / 100)]) * 1e-6
        mua = np.log(10) * (E @ c)
        musp = musp_power_law(wl, hw.MUSP_REF_800, hw.MUSP_EXPONENT)
        s0 = fwd(mua, musp, RHO, hw.N_TISSUE)
        vals = []
        for _ in range(n_mc):
            s = s0 + rng.normal(0, sigma_slope, wl.size)
            m = slope_to_mueff(s, RHO)
            if np.any(m <= 0):
                continue
            t, _ = mua_to_toi(m ** 2 / (3 * musp), wl, hw.EXTINCTION_TABLE)
            if np.isfinite(t):
                vals.append(t)
        out.append((name, float(np.std(vals, ddof=1)), 0.0))
    base = out[0][1]
    return [(n, sd, sd / base) for n, sd, _ in out]


def _toi_at(so2: float, d, wl=WL):
    """给定 SO₂ 真值与斜率扰动 d，反演回来的 TOI。"""
    from fnirs_pipeline.srs import (hemoglobin_extinctions, mua_to_toi,
                                    musp_power_law, slope_to_mueff)
    from srs_cal.forward import predicted_slope as fwd

    E = hemoglobin_extinctions(list(map(float, wl)), hw.EXTINCTION_TABLE)
    musp = musp_power_law(wl, hw.MUSP_REF_800, hw.MUSP_EXPONENT)
    c = np.array([60 * so2 / 100, 60 * (1 - so2 / 100)]) * 1e-6
    m = slope_to_mueff(fwd(np.log(10) * (E @ c), musp, RHO, hw.N_TISSUE) + d, RHO)
    if np.any(m <= 0):
        return np.nan
    return mua_to_toi(m ** 2 / (3 * musp), wl, hw.EXTINCTION_TABLE)[0]


def toi_cost(s_flat: float, s_spec: float, n_mc: int = 4000, *, wl=WL) -> list:
    """平坦偏移与波长相关残差各自造成多少 TOI 离散。"""
    rng = np.random.default_rng(0)
    out = []
    for name, sf, sw in ((f"只有平坦偏移 σ={s_flat:.4f}", s_flat, 0.0),
                         (f"只有波长相关 σ={s_spec:.4f}", 0.0, s_spec),
                         ("实测的组合", s_flat, s_spec)):
        v = [t for t in (_toi_at(70.0, rng.normal(0, sf)
                                 + rng.normal(0, sw, wl.size), wl)
                         for _ in range(n_mc)) if np.isfinite(t)]
        out.append((name, float(np.std(v, ddof=1))))
    return out


def flat_is_linear(d: float = 0.058) -> tuple[float, float, float]:
    """平坦偏移造成的 TOI 偏差对 SO₂ 是否线性 → 能否被 k/b 吸收。

    返回仿真拟合的 (k, b, 最大残差)，不能证明实际误差可由 k/b 消除。
    """
    xs = np.arange(40.0, 95.0, 5.0)
    bias = np.array([_toi_at(s, d) - _toi_at(s, 0.0) for s in xs])
    k, b = np.polyfit(xs, bias, 1)
    resid = float(np.abs(bias - (k * xs + b)).max())
    return 1.0 / (1.0 + k), -b / (1.0 + k), resid


def make_figure(doc):
    """用实际入选波长和留一数据绘图，体模上不报告人体 TOI。"""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    codes = doc["source_blocks"]
    wl = np.asarray(doc["wavelengths_nm"])
    gains = np.array([doc["per_block_gain"][c] for c in codes])
    val = doc["validation"]["mua_signed_relative_error_pct_by_block"]
    errors = np.array([val[c] for c in codes])
    ref = phantom.interpolate_to(wl)[0][[phantom.BLOCK_CODES.index(c) for c in codes]]
    recovered = ref * (1 + errors / 100)
    fig, axes = plt.subplots(1, 3, figsize=(14, 4.6))
    top = 1.05 * max(ref.max(), recovered.max())
    axes[0].plot([0, top], [0, top], "--", color="grey")
    for j, w in enumerate(wl):
        axes[0].scatter(ref[:, j], recovered[:, j], label=f"{w:g} nm")
        axes[2].plot(codes, errors[:, j], "o-", label=f"{w:g} nm")
    for c, vec in zip(codes, gains):
        axes[1].plot(wl, vec, "o-", label=c)
    axes[0].set(xlabel="Fitted reference μa (1/cm)", ylabel="Leave-one-out μa (1/cm)")
    axes[1].set(xlabel="Wavelength (nm)", ylabel="G", xticks=wl)
    axes[2].axhline(0, color="grey", linestyle="--")
    axes[2].set(xlabel="Held-out phantom", ylabel="Relative μa error (%)")
    for ax in axes:
        ax.grid(alpha=.25)
        ax.legend(fontsize=8, ncol=2)
    fig.tight_layout()
    DOCS_FIG.mkdir(parents=True, exist_ok=True)
    out = DOCS_FIG / f"SRS_ch{doc['channel']}_体模验证_{datetime.now():%Y%m%d_%H%M%S_%f}.png"
    fig.savefig(out, dpi=140)
    plt.close(fig)
    print(f"验证图  {out}")


if __name__ == "__main__":
    raise SystemExit(main())
