# -*- coding: utf-8 -*-
"""srs_cal 自检 —— 无需硬件，全部在仿真闭环里跑。

    python -m srs_cal.selftest          （在 software/ 目录下）

自检项目（保留原编号，便于对照历史报告）：
  1 正演与 tools/srs_reference.py 是否仍然一致
  2 光谱插值质量（留一交叉验证）
  3 12 块在 3.0/4.0 cm 下的信号是否落在可测范围
  4 闭环：注入已知 G(λ)，标定能否原样恢复
  5 插值误差 → TOI 的误差地板
  6 验收判据能否抓住串扰
  7 剔除 950 nm 的量化依据（在体实测）
  8 采集链路：造帧 → 解析 → xlsx → 标定
  9 帧级时间戳 t_host 与周期号 cycle_id（含丢帧检出、跨 feed 边界、回放）
  10 原始帧归档：往返、轮转、总量上限、截断容错、出错不中断测量
  11 稳健聚合：MAD 剔除离群后取均值（尖峰免疫、干净数据不损效率）
  12 浓度/光谱残差补回、物理判据（tHb/TOI/非负）、标定波长集校验
  13 L2.5 质量层：链路/饱和/非正/尖峰率/暗电平/停用波长监视，配置项与异常分离
  14 插值扣暗：按时刻在前后两暗间插值，消掉 0.0868Hz 干扰的相位残留
  17–21 派生量、基线、在线监测与多通道处理
  22–23 独立解码与安卓打包
  24–36 协议、采集与回放、双通道波形、硬件增益补偿与削顶判定
  37 双探测器波形窗口的分通道自动调光
  38 在线双通道自动调光、测量隔离与归档

⚠️ 本自检证明的是【代码链路自洽】，不证明【模型对真实头部成立】。
   真实头部为分层结构，本包全部基于均匀半无限假设。
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

_HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(_HERE.parent))
# ⚠️ 这里曾经还有一行 `sys.path.insert(0, _HERE.parent / "tools")`，
#    配合 t1 里的裸名 `from srs_reference import ...`。运行没问题，但编辑器
#    做静态分析时不会执行它，于是那个导入一直挂着波浪线 —— 一条长期的假警告
#    会把真警告淹掉。2026-10-30 改成 `from tools.srs_reference import ...`
#    （tools 已加 __init__.py 成为正经的包），这行就不需要了。
if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8")

from fnirs_pipeline.mbll_core import hemoglobin_extinctions      # noqa: E402
from fnirs_pipeline.srs import MIN_COUNTS, compute_toi           # noqa: E402
from srs_cal import hardware as hw                               # noqa: E402
from srs_cal import phantom                                      # noqa: E402
from srs_cal.calibrate import calibrate_gain                     # noqa: E402
from srs_cal.forward import attenuation_matrix, intensity_matrix # noqa: E402

LN10 = np.log(10.0)
WL = hw.WAVELENGTHS_NM
RHO = hw.RHO_CM
N_PH = phantom.REFRACTIVE_INDEX
_RESULTS: list[tuple[str, bool]] = []


def _check(name: str, ok: bool, detail: str = "") -> None:
    _RESULTS.append((name, ok))
    print(f"      {'[通过]' if ok else '[未通过]'} {name}" + (f" —— {detail}" if detail else ""))


def tissue_intensity(so2: float = 0.70, thb: float = 60e-6, gain=None):
    """组织的模拟光强。gain: 斜率域真实增益误差 (n_wl,)。"""
    E = hemoglobin_extinctions(list(map(float, WL)), hw.EXTINCTION_TABLE)
    mua = (E[:, 0] * so2 + E[:, 1] * (1 - so2)) * thb * LN10
    musp = hw.MUSP_REF_800 * (WL / 800.0) ** (-hw.MUSP_EXPONENT)
    A = attenuation_matrix(mua, musp, RHO, hw.N_TISSUE)
    if gain is not None:
        A = A + np.asarray(gain)[:, None] * (RHO - RHO.mean())[None, :]
    return 10 ** (-A) * 1e12


# ---------------------------------------------------------------------------
def t1_forward_matches_reference() -> None:
    print("\n  1  正演 vs tools/srs_reference.py")
    from srs_cal.forward import reflectance as ours
    from tools.srs_reference import reflectance as ref
    worst = 0.0
    for mua in (0.05, 0.10, 0.15):
        for musp in (5.0, 12.0, 25.0):
            for n in (1.4, 1.54):
                a = np.asarray(ours(RHO, mua, musp, n), float)
                b = np.asarray(ref(RHO, mua, musp, n), float)
                worst = max(worst, float(np.abs(a / b - 1).max()))
    _check("1 两份正演逐点一致", worst < 1e-12, f"最大相对差 {worst:.2e}")


def t2_interpolation_quality() -> None:
    print("\n  2  光谱插值质量（留一交叉验证，12 块中位）")
    loo = phantom.loocv_error()
    print("      认证λ      μa 误差     μs′ 误差")
    worst_a = worst_s = 0.0
    for w, (ea, es) in loo.items():
        print(f"      {w:6.0f}    {ea*100:7.2f}%    {es*100:8.2f}%")
        worst_a, worst_s = max(worst_a, ea), max(worst_s, es)
    _check("2 插值误差在 10% 以内", worst_a < 0.10 and worst_s < 0.10,
           f"μa 最差 {worst_a*100:.2f}%，μs′ 最差 {worst_s*100:.2f}%")
    print("      器件λ 的插值状态：", end="")
    print("、".join(f"{w:.0f}={phantom.interpolation_mode(w)}" for w in WL))


def t3_signal_range() -> None:
    print("\n  3  12 块在 3.0/4.0 cm 下的信号范围")
    mua, musp = phantom.interpolate_to(WL)
    A4_lo, A4_hi, cnt_min = 9e9, 0.0, 9e9
    for i, code in enumerate(phantom.BLOCK_CODES):
        A = attenuation_matrix(mua[i], musp[i], RHO, N_PH)
        I = intensity_matrix(mua[i], musp[i], RHO, N_PH)
        A4_lo, A4_hi = min(A4_lo, A[:, -1].min()), max(A4_hi, A[:, -1].max())
        cnt_min = min(cnt_min, I[:, -1].min())
    print(f"      A(4cm) 跨度 {A4_lo:.2f} ~ {A4_hi:.2f} OD"
          f"（最暗/最亮差 {10**(A4_hi-A4_lo):.0f} 倍）")
    print(f"      最暗块在 scale=1e12 下的最远端计数 {cnt_min:.3g}"
          f"（MIN_COUNTS={MIN_COUNTS}）")
    _check("3 最暗块仍高于计数下限（按仿真 scale）", cnt_min > MIN_COUNTS,
           f"{cnt_min:.3g} > {MIN_COUNTS}")
    print("      ⚠️ scale 为仿真假设值，真机动态范围须实测 A2（最亮）与 D4（最暗）")


def t4_closed_loop() -> None:
    print("\n  4  闭环：注入已知 G(λ)，标定能否恢复")
    rng = np.random.default_rng(0)
    G_true = np.array([0.020, -0.012, 0.008, -0.018])
    mua, musp = phantom.interpolate_to(WL)
    I = np.zeros((12, WL.size, RHO.size))
    for i in range(12):
        A = attenuation_matrix(mua[i], musp[i], RHO, N_PH)
        A = A + G_true[:, None] * (RHO - RHO.mean())[None, :]
        A = A + rng.normal(0, 0.002, A.shape)
        I[i] = 10 ** (-A) * 1e12
    res = calibrate_gain(I, WL, RHO, refractive_index=N_PH,
                         baseline_dispersion=np.full(WL.size, 0.004))
    err = np.abs(res.gain_correction - G_true).max()
    print("      " + res.report().replace("\n", "\n      "))
    _check("4 G(λ) 恢复误差 < 0.002", err < 0.002, f"最大 {err:.5f}")
    # 注入的是常数 G，一次干净标定不该报任何异常。这一条专抓判据误报 ——
    # 最初 TREND_T_CRITICAL 用裸 2.228 时，这里稳定报 670/810 两处假漂移。
    _check("4 干净标定不触发任何验收异常", res.passed,
           "；".join(res.flags) if res.flags else "")
    toi_un = compute_toi(tissue_intensity(gain=G_true), hw.geometry()).toi_raw
    toi_cal = compute_toi(tissue_intensity(gain=G_true),
                          hw.geometry(gain_correction=res.gain_correction)).toi_raw
    toi_ref = compute_toi(tissue_intensity(), hw.geometry()).toi_raw
    print(f"      组织 TOI：真值链路 {toi_ref:.2f}，不校正 {toi_un:.2f}，"
          f"校正后 {toi_cal:.2f} %O₂")
    _check("4 校正把 TOI 拉回真值链路 0.3 %O₂ 内",
           abs(toi_cal - toi_ref) < 0.3, f"残差 {toi_cal-toi_ref:+.3f} %O₂")


def t5_interpolation_floor() -> None:
    print("\n  5  插值误差 → TOI 的误差地板")
    rng = np.random.default_rng(1)
    G_true = np.array([0.020, -0.012, 0.008, -0.018])
    mua, musp = phantom.interpolate_to(WL)
    toi_ref = compute_toi(tissue_intensity(), hw.geometry()).toi_raw
    print("      插值误差    标定后 TOI 偏差（中位，60 次）")
    floor = {}
    for lvl in (0.0, 0.02, 0.05):
        errs = []
        for _ in range(60):
            I = np.zeros((12, WL.size, RHO.size))
            for i in range(12):
                A = attenuation_matrix(mua[i], musp[i], RHO, N_PH)
                A = A + G_true[:, None] * (RHO - RHO.mean())[None, :]
                A = A + rng.normal(0, 0.002, A.shape)
                I[i] = 10 ** (-A) * 1e12
            # 认证值带误差 ⇒ 预测斜率带误差 ⇒ G 带误差
            saved = phantom.MUA_CERT.copy(), phantom.MUSP_CERT.copy()
            phantom.MUA_CERT[:] = saved[0] * (1 + lvl * rng.normal(0, 1, saved[0].shape))
            phantom.MUSP_CERT[:] = saved[1] * (1 + lvl * rng.normal(0, 1, saved[1].shape))
            try:
                res = calibrate_gain(I, WL, RHO, refractive_index=N_PH,
                                     baseline_dispersion=np.full(WL.size, 1e9))
            finally:
                phantom.MUA_CERT[:], phantom.MUSP_CERT[:] = saved
            t = compute_toi(tissue_intensity(gain=G_true),
                            hw.geometry(gain_correction=res.gain_correction)).toi_raw
            errs.append(abs(t - toi_ref))
        floor[lvl] = float(np.median(errs))
        print(f"      {lvl*100:7.0f}%    {floor[lvl]:.3f} %O₂")
    _check("5 认证不确定度 2% 下误差地板 < 1 %O₂", floor[0.02] < 1.0,
           f"{floor[0.02]:.3f} %O₂")


def t6_qc_catches_crosstalk() -> None:
    print("\n  6  验收判据能否抓住串扰（近→远）")
    rng = np.random.default_rng(2)
    G_true = np.array([0.020, -0.012, 0.008, -0.018])
    mua, musp = phantom.interpolate_to(WL)

    def run(c: float) -> float:
        I = np.zeros((12, WL.size, RHO.size))
        for i in range(12):
            A = attenuation_matrix(mua[i], musp[i], RHO, N_PH)
            A = A + G_true[:, None] * (RHO - RHO.mean())[None, :]
            A = A + rng.normal(0, 0.002, A.shape)
            J = 10 ** (-A) * 1e12
            J[:, 1] = J[:, 1] + c * J[:, 0]          # 近端漏进远端
            I[i] = J
        return float(calibrate_gain(I, WL, RHO, refractive_index=N_PH,
                                    baseline_dispersion=np.full(WL.size, 1e9)
                                    ).dispersion.max())

    base = run(0.0)
    print(f"      无串扰基线离散 {base:.5f}")
    print("      串扰      块间离散     倍数     3× 判据")
    ok = True
    for c in (0.001, 0.005, 0.01):
        d = run(c)
        hit = d > 3.0 * base
        print(f"      {c*100:5.2f}%   {d:9.5f}   {d/base:6.1f}x   "
              f"{'抓住' if hit else '漏掉'}")
        if c >= 0.005 and not hit:
            ok = False
    _check("6 ≥0.5% 串扰被 3× 判据抓住", ok)
    print("      注：0.1% 串扰低于判据灵敏度，但其 TOI 影响本身也 <0.05 %O₂")

    # 族系误报率 —— 判据必须不冤枉好机器
    n_fp = 0
    for _ in range(120):
        I = np.zeros((12, WL.size, RHO.size))
        for i in range(12):
            A = attenuation_matrix(mua[i], musp[i], RHO, N_PH)
            A = A + G_true[:, None] * (RHO - RHO.mean())[None, :]
            A = A + rng.normal(0, 0.002, A.shape)
            I[i] = 10 ** (-A) * 1e12
        r = calibrate_gain(I, WL, RHO, refractive_index=N_PH,
                           baseline_dispersion=np.full(WL.size, 3.0 * base))
        n_fp += 0 if r.passed else 1
    rate = n_fp / 120.0
    _check("6 干净系统的族系误报率 < 15%", rate < 0.15, f"{rate*100:.1f}%（120 次）")


# 10 名成人前额时域 DOS 实测（Zenodo 10.5281/zenodo.15828014）导出的结论：
# 用本器件四波长拟纯 HbO/HbR，各波长残差 =（实测 − 预测）/ 实测。
# 由 `validate_950.py` 从原始数据集复现；此处作为常量固化，使自检不依赖数据集。
INVIVO_RESIDUAL = {670.0: (-0.1, 0.4), 770.0: (+0.3, 1.3),
                   810.0: (-0.5, 0.7), 850.0: (+0.2, 0.5), 950.0: (+40.0, 2.5)}
INVIVO_SO2_4WL = (77.6, 3.6)
INVIVO_SO2_5WL = (87.2, 3.1)


def t7_why_drop_950() -> None:
    print("\n  7  剔除 950 nm 的量化依据（10 人前额在体实测）")
    print("      λ(nm)   纯血红蛋白模型残差")
    for w in hw.WAVELENGTHS_ALL_NM:
        m, s = INVIVO_RESIDUAL[float(w)]
        tag = "   <- 带外" if w in hw.WL_REFERENCE_ONLY_NM else ""
        print(f"      {w:5.0f}   {m:+6.1f}% ± {s:4.1f}%{tag}")
    inband = max(abs(INVIVO_RESIDUAL[float(w)][0]) for w in WL)
    out = INVIVO_RESIDUAL[950.0][0]
    _check("7 在用四波长的纯血红蛋白残差均 <2%", inband < 2.0, f"最大 {inband:.1f}%")
    _check("7 950nm 带外残差比带内大一个量级以上", out / max(inband, 1e-9) > 10,
           f"{out:.1f}% vs {inband:.1f}%")
    d = INVIVO_SO2_5WL[0] - INVIVO_SO2_4WL[0]
    print(f"      四波长 SO2 {INVIVO_SO2_4WL[0]:.1f} ± {INVIVO_SO2_4WL[1]:.1f} %"
          f"  →  加 950 后 {INVIVO_SO2_5WL[0]:.1f} ± {INVIVO_SO2_5WL[1]:.1f} %"
          f"（{d:+.1f}）")
    _check("7 加入 950 会显著抬高 SO2，故剔除", d > 5.0, f"{d:+.1f} %O2")


def t8_acquisition_chain() -> None:
    """协议 → xlsx → 标定 的端到端链路。守住采集软件与标定之间的接口。"""
    print("\n  8  采集链路：造帧 → 解析 → xlsx → 标定")
    import os
    import tempfile
    from datetime import datetime

    from srs_cal.acquire import RHOS, WLS, Take, write_workbook
    from srs_cal.protocol import FrameStream, build_frame
    from srs_cal.run_calibration import load_xlsx

    G_true = np.array([0.020, -0.012, 0.008, -0.018])
    wl5, rho = np.array(WLS), np.array(RHOS)
    mua5, musp5 = phantom.interpolate_to(wl5)
    G5 = np.append(G_true, 0.0)                    # 950 不注入
    rng = np.random.default_rng(42)

    takes = []
    for i, code in enumerate(phantom.BLOCK_CODES):
        A = attenuation_matrix(mua5[i], musp5[i], rho, N_PH)
        A = A + G5[:, None] * (rho - rho.mean())[None, :]
        I0 = 10 ** (-A) * 4e11
        blob = b""
        for _ in range(20):
            for a, w in enumerate(WLS):
                for b, r in enumerate(RHOS):
                    v = I0[a, b] * (1 + 0.004 * rng.standard_normal())
                    blob += build_frame(w, r, int(np.clip(v, 0, 2 ** 32 - 1)))
        st = FrameStream()
        frames = st.feed(blob)
        buf: dict = {}
        for f in frames:
            buf.setdefault(f.key, []).append(f.adc)
        tk = Take(block=code, index=1, timestamp=datetime.now().strftime("%F %T"))
        for k, v in buf.items():
            a_ = np.asarray(v, float)
            tk.mean[k], tk.std[k], tk.count[k] = a_.mean(), a_.std(ddof=1), a_.size
        takes.append(tk)
    _check("8 解析出的帧覆盖全部 10 个波长×距离组合",
           all(t.complete() for t in takes))
    _check("8 流式拆包无丢弃、无校验错",
           st.n_dropped == 0 and st.n_bad_checksum == 0,
           f"丢弃 {st.n_dropped}B，校验错 {st.n_bad_checksum}")

    path = Path(tempfile.gettempdir()) / "_srs_cal_chain.xlsx"
    try:
        n = write_workbook(path, takes, simulate=True)
        I, codes = load_xlsx(path)
        _check("8 xlsx 往返：块数与波长数正确（950 自动跳过）",
               I.shape == (12, WL.size, 2) and len(codes) == 12, f"{I.shape}，{n} 行明细")
        res = calibrate_gain(I, WL, RHO, block_codes=codes, refractive_index=N_PH,
                             baseline_dispersion=np.full(WL.size, 0.004))
        err = np.abs(res.gain_correction - G_true).max()
        _check("8 端到端恢复 G(λ)，误差 < 0.001", err < 0.001, f"最大 {err:.5f}")
        _check("8 链路数据不触发验收异常", res.passed,
               "；".join(res.flags) if res.flags else "")
    finally:
        if path.exists():
            os.unlink(path)


def t9_frame_timing() -> None:
    """9 帧级时间戳与周期号（2026-10-22 新增）。

    验的是 `protocol.Frame.t_host` / `cycle_id` 这条链路，不涉及光学。
    八项判据覆盖：正常流、跨 feed 边界、丢帧检出、回放、向后兼容。
    """
    print("\n[9] 帧级时间戳与周期号")
    from srs_cal.acquire import FRAMES_PER_CYCLE as ACQ_FPC
    from srs_cal.protocol import (CYCLE_START_DISTANCE_CM, FRAME_LEN,
                                  FRAMES_PER_CYCLE, WAVELENGTH_BY_CODE,
                                  FrameStream, build_frame, parse_frame)
    FRAME_LEN_ = FRAME_LEN

    _check("9 协议层与采集层的周期长度一致",
           FRAMES_PER_CYCLE == ACQ_FPC == 12,
           f"protocol={FRAMES_PER_CYCLE} acquire={ACQ_FPC}")

    wls = [0.0] + sorted(WAVELENGTH_BY_CODE.values())      # 暗时隙排最前
    rhos = sorted(hw.RHO_CM.tolist())

    def one_cycle() -> bytes:
        return b"".join(build_frame(w, r, 1000 + int(w))
                        for w in wls for r in rhos)

    # --- 确定性时钟：每次调用 +1.0，便于逐帧核对 ---------------------------
    ticks = iter(range(1, 10_000))
    st = FrameStream(clock=lambda: float(next(ticks)))

    N = 5
    frames = st.feed(one_cycle() * N)
    _check("9 帧数正确", len(frames) == N * FRAMES_PER_CYCLE,
           f"{len(frames)} 帧")
    _check("9 同一批 feed 内 t_host 相同",
           len({f.t_host for f in frames}) == 1,
           f"{sorted({f.t_host for f in frames})}")
    _check("9 cycle_id 从 0 开始、逐周期递增",
           [f.cycle_id for f in frames] ==
           [i for i in range(N) for _ in range(FRAMES_PER_CYCLE)])
    _check("9 每周期帧数齐全（n_short_cycles == 0）",
           st.n_short_cycles == 0 and st.n_cycles == N,
           f"短周期 {st.n_short_cycles}，周期 {st.n_cycles}")

    # --- 跨 feed 边界：把一帧切成两半分两次喂 ------------------------------
    st2 = FrameStream(clock=lambda: 7.0)
    blob = one_cycle() * 2
    cut = len(blob) // 2 + 3                      # 落在某帧中间
    got = st2.feed(blob[:cut]) + st2.feed(blob[cut:])
    _check("9 帧被切在两次 feed 之间仍能正确拼回",
           len(got) == 2 * FRAMES_PER_CYCLE and st2.n_dropped == 0,
           f"{len(got)} 帧，丢弃 {st2.n_dropped}B")
    _check("9 跨边界后周期号不乱",
           [f.cycle_id for f in got] ==
           [i for i in range(2) for _ in range(FRAMES_PER_CYCLE)])

    # --- 丢帧必须被检出（这是 cycle_id 存在的首要理由）---------------------
    st3 = FrameStream(clock=lambda: 0.0)
    full = one_cycle()
    hole = full[:FRAME_LEN_] + full[2 * FRAME_LEN_:]      # 删掉第 2 帧
    st3.feed(one_cycle() + hole + one_cycle())
    _check("9 周期内丢帧被 n_short_cycles 记录",
           st3.n_short_cycles >= 1,
           f"短周期 {st3.n_short_cycles}（应 ≥1）")

    # --- 回放：显式传 t_host 必须覆盖内部时钟 ------------------------------
    st4 = FrameStream(clock=lambda: 999.0)
    rp = st4.feed(one_cycle(), t_host=12.5)
    _check("9 回放时显式 t_host 生效（不被内部时钟覆盖）",
           all(f.t_host == 12.5 for f in rp))

    # --- 向后兼容：parse_frame 单独调用仍可用 ------------------------------
    f0 = parse_frame(build_frame(670.0, 3.0, 123))
    _check("9 向后兼容：parse_frame 默认值正确",
           f0 is not None and f0.t_host == 0.0 and f0.cycle_id == -1
           and f0.adc == 123)

    # --- 周期起点确实是「暗时隙 + 最近距离」-------------------------------
    starts = [f for f in frames if f.cycle_id != -1
              and f.is_dark and f.distance_cm == CYCLE_START_DISTANCE_CM]
    _check("9 周期起点 = 暗时隙@最近距离，每周期恰好一次",
           len(starts) == N and CYCLE_START_DISTANCE_CM == min(rhos),
           f"{len(starts)} 个起点，起点距离 {CYCLE_START_DISTANCE_CM}cm")

    # --- 多通道：周期要按通道各记一套（2026-10-29）------------------------
    # 真机实测：开通道 2 后通道**累加**，串口上一周期 24 帧、按波长交错。
    # 改造前用一个全局计数器与 12 相比，几乎每个周期都被记成短周期
    # （实测 51/52、127/128、93/94、129/130）—— 质量层持续报假警。
    from srs_cal.protocol import frames_per_cycle

    def one_cycle_ch(ch: int) -> bytes:
        return b"".join(build_frame(w, r, 1000 + int(w), ch)
                        for w in wls for r in rhos)

    def interleaved(n: int) -> bytes:
        """两个通道交错，逐波长/距离轮流 —— 与真机帧序一致。"""
        out = []
        for _ in range(n):
            for w in wls:
                for r in rhos:
                    out.append(build_frame(w, r, 1000 + int(w), 1))
                    out.append(build_frame(w, r, 2000 + int(w), 2))
        return b"".join(out)

    st5 = FrameStream(clock=lambda: 0.0)
    fr5 = st5.feed(interleaved(4))
    _check("9 多通道：总帧数 = 周期 × 12 × 通道数",
           len(fr5) == 4 * FRAMES_PER_CYCLE * 2, f"{len(fr5)} 帧")
    _check("9 多通道：不再误报短周期（改造前几乎每周期都报）",
           st5.n_short_cycles == 0, f"短周期 {st5.n_short_cycles}（应 0）")
    _check("9 多通道：每通道各自数满 4 个周期",
           st5.cycles_of(1) == 4 and st5.cycles_of(2) == 4,
           f"ch1={st5.cycles_of(1)} ch2={st5.cycles_of(2)}")
    _check("9 多通道：cycle_id 按本通道递增，两通道各自从 0 起",
           [f.cycle_id for f in fr5 if f.channel == 1] ==
           [f.cycle_id for f in fr5 if f.channel == 2] ==
           [i for i in range(4) for _ in range(FRAMES_PER_CYCLE)])
    _check("9 多通道：channels_seen 以回传为准",
           st5.channels_seen == (1, 2), f"{st5.channels_seen}")
    _check("9 多通道：n_active 数出 2 个活跃通道",
           st5.n_active == 2, f"{st5.n_active}")
    _check("9 frames_per_cycle 随通道数成倍 —— 周期率换算要用它",
           frames_per_cycle(1) == 12 and frames_per_cycle(2) == 24
           and frames_per_cycle(4) == 48 and frames_per_cycle(0) == 12,
           f"{[frames_per_cycle(i) for i in (0, 1, 2, 4)]}")
    # 静默的通道不该再计入活跃数：否则关掉一个通道后周期率会一直偏低
    st5.feed(one_cycle_ch(1), t_host=1000.0)
    _check("9 多通道：静默超时的通道不再计入 n_active",
           st5.n_active == 1, f"{st5.n_active}")
    # 单通道口径必须与改造前**逐位相同**
    _check("9 单通道时 n_cycles / cycle_id 口径不变",
           st.n_cycles == N and st.cycles_of(1) == N and st.n_active == 1
           and frames[-1].cycle_id == N - 1,
           f"n_cycles={st.n_cycles} 末帧 cycle_id={frames[-1].cycle_id}")


def t10_raw_archive() -> None:
    """10 原始帧归档：往返、轮转、总量上限、截断容错、出错不中断。

    验的是 `archive.RawArchive` 这条链路。重点在后两项 ——
    医疗设备上「归档失败不得中断测量」「掉电后已写部分必须可读」
    比「正常情况写得对」更关键。
    """
    print("\n[10] 原始帧归档")
    import shutil
    import tempfile

    from srs_cal.archive import (MAGIC, REC_LEN, RawArchive, list_archives,
                                 read_header, read_records, replay)
    from srs_cal.protocol import (FRAME_LEN, FRAMES_PER_CYCLE,
                                  WAVELENGTH_BY_CODE, build_frame)

    wls = [0.0] + sorted(hw.WAVELENGTHS_ALL_NM.tolist())
    rhos = sorted(hw.RHO_CM.tolist())

    def cycle_frames(stream, t):
        blob = b"".join(build_frame(w, r, 1000 + int(w) + int(10 * r))
                        for w in wls for r in rhos)
        return stream.feed(blob, t_host=t)

    root = Path(tempfile.mkdtemp(prefix="_srs_archive_"))
    try:
        # --- 往返 ---------------------------------------------------------
        from srs_cal.protocol import FrameStream
        st = FrameStream()
        ar = RawArchive(root / "a", rotate_s=1e9, meta={"port": "SIM"})
        sent = []
        for i in range(5):
            fr = cycle_frames(st, 100.0 + i * 1.5)
            sent += fr
            ar.write(fr)
        ar.close()

        files = list_archives(root / "a")
        _check("10 归档文件已生成", len(files) == 1, f"{len(files)} 个")

        h = read_header(files[0])
        _check("10 文件头自描述且可独立解析",
               h["magic"] == MAGIC and h["rec_len"] == REC_LEN
               and h["frame_len"] == FRAME_LEN,
               f"version={h['version']} rec_len={h['rec_len']}")

        recs = list(read_records(files[0]))
        _check("10 记录条数 = 写入帧数",
               len(recs) == len(sent), f"{len(recs)} vs {len(sent)}")
        _check("10 原始字节逐帧一致（归档无损）",
               all(r[1] == f.raw for r, f in zip(recs, sent)))

        back = replay(files[0])
        _check("10 重放还原帧数与内容",
               len(back) == len(sent)
               and all(a.raw == b.raw and a.adc == b.adc
                       for a, b in zip(back, sent)))
        dt = max(abs(a.t_host - b.t_host) for a, b in zip(back, sent))
        _check("10 重放还原 t_host（误差 < 1 µs）", dt < 1e-6, f"最大 {dt:.2e} s")
        _check("10 重放重建 cycle_id",
               [f.cycle_id for f in back] ==
               [i for i in range(5) for _ in range(FRAMES_PER_CYCLE)])

        # --- 离线通道闸（2026-10-29）--------------------------------------
        # 双通道归档里两通道的帧是交错的，而 DarkSubtractor 只认 (λ, ρ)、
        # 不认通道 —— 不筛就会把 ch2 的暗（实测峰峰 786,447）扣到 ch1 的
        # 信号上（ch1 的暗峰峰只有 11,461）。在线那两条链在处理前按 byte10
        # 过滤过，离线没有那道闸，`replay(channel=)` 就是那道闸。
        from srs_cal.archive import replay_channels
        ar_mc = RawArchive(root / "mc", clock=lambda: 0.0)
        st_mc = FrameStream()
        wls_mc = [0.0] + sorted(WAVELENGTH_BY_CODE.values())
        blob = b"".join(build_frame(w, r, (ch * 1000) + int(w), ch)
                        for w in wls_mc for r in (3.0, 4.0) for ch in (1, 2))
        ar_mc.write(st_mc.feed(blob, t_host=0.0))
        ar_mc.close()
        mc = list_archives(root / "mc")[0]
        _check("10 replay 默认不筛通道（既有调用方的行为不变）",
               len(replay(mc)) == FRAMES_PER_CYCLE * 2,
               f"{len(replay(mc))} 帧")
        r1, r2 = replay(mc, channel=1), replay(mc, channel=2)
        _check("10 replay(channel=) 只给该通道的帧",
               len(r1) == len(r2) == FRAMES_PER_CYCLE
               and all(f.channel == 1 for f in r1)
               and all(f.channel == 2 for f in r2),
               f"ch1={len(r1)} ch2={len(r2)}")
        _check("10 筛出来的是各自通道的 ADC，没有串台",
               all(f.adc < 2000 for f in r1) and all(f.adc >= 2000 for f in r2))
        grp = replay_channels(mc)
        _check("10 replay_channels 按回传的 byte10 分组",
               sorted(grp) == [1, 2]
               and all(len(v) == FRAMES_PER_CYCLE for v in grp.values()),
               f"{ {k: len(v) for k, v in grp.items()} }")

        # --- 离线链路不筛通道会错多少（2026-10-29 实测抓到的真 bug）------
        # 旧离线流程把 replay() 的全部帧喂进**一个**
        # DarkSubtractor，并按 cycle_id 建键。多通道下两件事同时错：
        #   ① 另一通道的暗被扣到这一通道的信号上；
        #   ② cycle_id 是按通道各自编号的，两个通道的同号周期撞进同一个键。
        # 实测 20261029_162520：670nm 得 −2,613,581，而 ch1 真值 667,664
        # —— 偏 491% 且**符号是反的**。这里用合成数据把这条钉住。
        from srs_cal.darksub import DarkSubtractor as _DS

        def _net_by_cycle(fs):
            ds, per = _DS(), {}
            for f in fs:
                if f.cycle_id < 0:
                    continue
                got = (ds.feed_dark(f.distance_cm, f.t_host, float(f.adc))
                       if f.is_dark else
                       ds.feed_signal(f.wavelength_nm, f.distance_cm,
                                      f.t_host, float(f.adc)))
                for w, r, _t, v in got:
                    if r == 3.0 and w == 670.0:
                        per.setdefault(f.cycle_id, []).append(v)
            return per

        # ch1 暗 1000 / 信号 51000；ch2 暗 900000 / 信号 50000（像真机那样
        # 量级完全不同），不筛通道必然串台
        mix = RawArchive(root / "mix", clock=lambda: 0.0)
        st_mx = FrameStream()
        blob2 = b"".join(
            build_frame(w, r, (1000 if ch == 1 else 900_000) if w == 0.0
                        else ((51_000 if ch == 1 else 950_000)), ch)
            for _cyc in range(3)
            for w in wls_mc for r in (3.0, 4.0) for ch in (1, 2))
        mix.write(st_mx.feed(blob2, t_host=0.0))
        mix.close()
        mixp = list_archives(root / "mix")[0]
        pure = _net_by_cycle(replay(mixp, channel=1))
        dirty = _net_by_cycle(replay(mixp))
        v_pure = [v for vs in pure.values() for v in vs]
        v_dirty = [v for vs in dirty.values() for v in vs]
        _check("10 不筛通道会把另一通道的暗扣进来（这就是那条离线 bug）",
               v_pure and v_dirty and max(abs(a - b) for a, b in
                                          zip(v_dirty, v_pure)) > 1e5,
               f"只 ch1 净值 {v_pure[0]:,.0f}　不筛 {v_dirty[0]:,.0f}")
        _check("10 筛了通道之后净值就对了（= 信号 − 本通道的暗）",
               v_pure and all(abs(v - (51_000 - 1000)) < 1e-6
                              for v in v_pure),
               f"{v_pure[:3]}，应全为 {51_000 - 1000:,}")

        # --- 轮转 ---------------------------------------------------------
        ticks = iter([0.0] + [i * 10.0 for i in range(1, 50)])
        ar2 = RawArchive(root / "b", rotate_s=5.0, clock=lambda: next(ticks))
        st2 = FrameStream()
        for i in range(4):
            ar2.write(cycle_frames(st2, 200.0 + i))
        ar2.close()
        _check("10 按时间轮转生成多个文件",
               len(list_archives(root / "b")) >= 2,
               f"{len(list_archives(root / 'b'))} 个")

        # --- 总量上限：超限删最旧，当前文件不删 ----------------------------
        ticks3 = iter([i * 100.0 for i in range(200)])
        # 单文件 ≈ JSON 头 + 12×REC_LEN ≈ 800 B，阈值取 1500 B 可容 1~2 个
        ar3 = RawArchive(root / "c", rotate_s=1.0, max_bytes=1500,
                         clock=lambda: next(ticks3))
        st3 = FrameStream()
        for i in range(6):
            ar3.write(cycle_frames(st3, 300.0 + i))
        ar3.close()
        total = sum(f.stat().st_size for f in list_archives(root / "c"))
        _check("10 总量上限生效（删最旧）",
               ar3.stats.purged_files > 0,
               f"清理 {ar3.stats.purged_files} 个，剩 {total} B")

        # --- 截断容错：掉电模拟 --------------------------------------------
        victim = list_archives(root / "a")[0]
        cut = victim.read_bytes()[:-(REC_LEN // 2)]      # 砍掉半条记录
        trunc = root / "trunc.srsraw"
        trunc.write_bytes(cut)
        got = list(read_records(trunc))
        _check("10 截断文件仍可读出前面全部完整记录",
               len(got) == len(recs) - 1
               and all(a[1] == b[1] for a, b in zip(got, recs)),
               f"{len(got)}/{len(recs)} 条")

        # --- 写盘出错不得中断测量 ------------------------------------------
        ar4 = RawArchive(root / "d", rotate_s=1e9)
        st4 = FrameStream()
        ar4.write(cycle_frames(st4, 400.0))
        ar4._fh.close()                       # 背着它把句柄关掉，模拟拔盘
        n = ar4.write(cycle_frames(st4, 401.0))      # 不得抛异常
        _check("10 写盘出错不抛异常、被计数",
               n == 0 and ar4.stats.n_errors == 1,
               f"返回 {n}，错误计数 {ar4.stats.n_errors}，{ar4.stats.last_error}")
        ar4.close()

        # --- 关闭开关后不写 -------------------------------------------------
        ar5 = RawArchive(root / "e", rotate_s=1e9)
        ar5.enabled = False
        st5 = FrameStream()
        ar5.write(cycle_frames(st5, 500.0))
        ar5.close()
        _check("10 关闭归档后不产生文件", len(list_archives(root / "e")) == 0)
    finally:
        shutil.rmtree(root, ignore_errors=True)


def t11_robust_aggregate() -> None:
    """11 稳健聚合：尖峰免疫、干净数据不损效率、退化情形不崩。"""
    print("\n[11] 稳健聚合（MAD 剔除离群后取均值）")
    from srs_cal.robust import MAD_K, MIN_N, aggregate

    rng = np.random.default_rng(7)

    # --- 干净数据：结果应与均值几乎一致，且不误剔 -------------------------
    clean = 1000.0 + rng.normal(0, 20.0, 50)
    a = aggregate(clean)
    _check("11 干净数据不误剔样本", a.n_rejected == 0, f"剔除 {a.n_rejected}")
    _check("11 干净数据的值与均值一致（相对差 < 0.1%）",
           abs(a.value - clean.mean()) / abs(clean.mean()) < 1e-3,
           f"{a.value:.2f} vs {clean.mean():.2f}")

    # --- 单个尖峰：这是本模块存在的理由 -----------------------------------
    w = np.full(10, 1000.0) + rng.normal(0, 5.0, 10)
    truth = float(w.mean())
    w[4] = 25_000.0                                   # 实测尖峰约 25 倍
    a = aggregate(w)
    err_mean = abs(float(w.mean()) - truth) / truth
    err_rob = abs(a.value - truth) / truth
    _check("11 单个 25 倍尖峰被剔除", a.n_rejected == 1, f"剔除 {a.n_rejected}")
    _check("11 稳健值几乎不受尖峰影响（< 0.5%），而均值错 > 100%",
           err_rob < 0.005 and err_mean > 1.0,
           f"稳健 {err_rob*100:.2f}%　均值 {err_mean*100:.0f}%")

    # --- 两个尖峰：截尾均值在此失效，MAD 法不应失效 ------------------------
    w2 = np.full(10, 1000.0) + rng.normal(0, 5.0, 10)
    truth2 = float(w2.mean())
    w2[2] = 25_000.0
    w2[7] = 30_000.0
    a2 = aggregate(w2)
    _check("11 一个窗口里两个尖峰也能全剔（trim10 在此会漏一个）",
           a2.n_rejected == 2 and abs(a2.value - truth2) / truth2 < 0.005,
           f"剔除 {a2.n_rejected}，偏差 {abs(a2.value-truth2)/truth2*100:.2f}%")

    # --- std 与 value 同口径（都基于保留样本）------------------------------
    _check("11 std 基于保留样本，不含尖峰",
           a2.std < 50.0, f"std {a2.std:.1f}（含尖峰时会上万）")

    # --- 退化情形不崩 ------------------------------------------------------
    _check("11 空输入返回 nan 不抛异常",
           not np.isfinite(aggregate([]).value))
    a3 = aggregate([5.0, 7.0])
    _check(f"11 样本数 < {MIN_N} 时退回均值（MAD 不可靠）",
           a3.n_rejected == 0 and abs(a3.value - 6.0) < 1e-9,
           f"n={a3.n_used} value={a3.value}")
    a4 = aggregate([3.0] * 10)
    _check("11 全相同（MAD=0，如饱和削顶）不崩、如实报告未剔除",
           a4.n_rejected == 0 and a4.value == 3.0 and a4.std == 0.0)

    # --- MAD=0 且含尖峰：早先版本会算对值却报告「剔除 0」-------------------
    a6 = aggregate([1000.0] * 9 + [25_000.0])
    _check("11 样本几乎全同且含尖峰时，既剔对也**如实计数**",
           a6.n_rejected == 1 and abs(a6.value - 1000.0) < 1e-9,
           f"value={a6.value:.0f} 剔除={a6.n_rejected}（MAD 下限 1 counts）")
    a5 = aggregate([1.0, 2.0, np.nan, 3.0, np.inf, 4.0, 5.0])
    _check("11 非有限值被忽略", a5.n_used == 5 and np.isfinite(a5.value),
           f"n_used={a5.n_used}")

    # --- 判据余量：正常样本误剔率应极低 ------------------------------------
    rej = sum(aggregate(rng.normal(1000, 20, 20)).n_rejected for _ in range(500))
    rate = rej / (500 * 20)
    _check("11 高斯数据的误剔率 < 1%",
           rate < 0.01, f"{rate*100:.3f}%（判据 {MAD_K}×MAD ≈ 3.37σ）")


def t12_hb_and_physics() -> None:
    """12 浓度/残差补回 + 物理判据 + 标定波长集校验（2026-10-22）。"""
    print("\n[12] 浓度、光谱残差、物理判据、波长集校验")
    from fnirs_pipeline.srs import (SPECTRAL_RESIDUAL_MAX, THB_MAX_uM,
                                    THB_MIN_uM, mua_to_hb, mua_to_toi,
                                    musp_power_law)

    TAB = hw.EXTINCTION_TABLE

    def mua_of(c_hbo, c_hbr, wl):
        E = hemoglobin_extinctions([float(w) for w in wl], TAB)
        return LN10 * (E @ np.array([c_hbo, c_hbr]))

    def intensities_for(mua, wl, rho=hw.RHO_CM):
        """反推能产出给定 μa 的光强（I3 固定，I4 由目标斜率定）。"""
        musp = musp_power_law(np.asarray(wl, float), hw.MUSP_REF_800,
                              hw.MUSP_EXPONENT)
        mueff = np.sqrt(3.0 * mua * musp)          # mua_from_mueff 的逆
        slope = (mueff + 2.0 / float(np.mean(rho))) / LN10
        I3 = np.full(len(wl), 1e6)
        return np.column_stack([I3, I3 / 10.0 ** slope])

    # --- 浓度往返 ---------------------------------------------------------
    wl2 = hw.WAVELENGTHS_ACTIVE_NM
    c_true = (42.0e-6, 18.0e-6)                     # tHb 60 µM, SO₂ 70%
    f = mua_to_hb(mua_of(*c_true, wl2), wl2, TAB)
    _check("12 浓度往返（相对误差 < 0.1%）",
           abs(f.c_hbo - c_true[0]) / c_true[0] < 1e-3
           and abs(f.c_hbr - c_true[1]) / c_true[1] < 1e-3,
           f"HbO {f.c_hbo*1e6:.2f} HbR {f.c_hbr*1e6:.2f} µM")
    _check("12 tHb 与 TOI 自洽",
           abs(f.thb - 60.0) < 0.1 and abs(f.toi - 70.0) < 0.1,
           f"tHb {f.thb:.2f} µM　TOI {f.toi:.2f}")

    # --- dof=0 时残差恒零，这正是「零自检」------------------------------
    _check("12 两波长时 dof=0 且残差为机器精度（**不是拟合好**）",
           f.dof == 0 and f.resid_rms < 1e-12, f"dof={f.dof} rms={f.resid_rms:.1e}")

    # --- dof>0 时残差能抓到谱失配 ----------------------------------------
    wl3 = np.array([670.0, 770.0, 850.0])
    m3 = mua_of(*c_true, wl3)
    f3 = mua_to_hb(m3, wl3, TAB)
    _check("12 三波长时 dof=1，干净数据残差仍极小",
           f3.dof == 1 and f3.resid_rms < 1e-12, f"rms={f3.resid_rms:.1e}")

    # ⚠️ 灵敏度取决于**失配落在哪一路**：同样 +30%，落在 850 上只给 0.0104，
    #    落在最敏感的那一路给 0.0188。所以分开验「最易检出」与「最难检出」，
    #    并把最难那一路的实际下限记在案 —— 「未超阈」不等于「没有失配」。
    def worst_best(pct):
        rs = []
        for i in range(wl3.size):
            m = m3.copy(); m[i] *= (1 + pct / 100.0)
            rs.append(mua_to_hb(m, wl3, TAB).resid_rms)
        return max(rs), min(rs)

    w30, b30 = worst_best(30)
    _check("12 +30% 谱失配：最敏感的一路必被抓到",
           w30 > SPECTRAL_RESIDUAL_MAX,
           f"最大 rms={w30:.4f} vs 阈 {SPECTRAL_RESIDUAL_MAX}")
    _check("12 +10% 谱失配：确实抓不到（记录灵敏度边界，非缺陷）",
           worst_best(10)[0] < SPECTRAL_RESIDUAL_MAX,
           f"最大 rms={worst_best(10)[0]:.4f}")
    lim = next((p for p in range(5, 101, 5) if worst_best(p)[1] >
                SPECTRAL_RESIDUAL_MAX), None)
    _check("12 最难检出的一路，下限落在 25~45% 区间内",
           lim is not None and 25 <= lim <= 45, f"最难一路下限 {lim}%")

    # --- 向后兼容 ---------------------------------------------------------
    t, c = mua_to_toi(mua_of(*c_true, wl2), wl2, TAB)      # 2 元组解包
    _check("12 mua_to_toi 仍返回 2 元组（既有调用方不受影响）",
           isinstance(c, np.ndarray) and c.size == 2 and abs(t - 70.0) < 0.1)

    # --- compute_toi 带出新字段 -------------------------------------------
    geom = hw.geometry(wavelengths_nm=wl2)
    r = compute_toi(intensities_for(mua_of(*c_true, wl2), wl2), geom)
    _check("12 SrsResult 带出 c_hbo/c_hbr/tHb",
           abs(r.thb_uM - 60.0) < 1.0 and np.isfinite(r.c_hbo),
           f"tHb {r.thb_uM:.2f} µM")

    # --- 物理判据：三条都要能抓到 ----------------------------------------
    r_lo = compute_toi(intensities_for(mua_of(3.5e-6, 1.5e-6, wl2), wl2), geom)
    _check(f"12 tHb 过低（< {THB_MIN_uM:.0f} µM）被标记",
           any("tHb" in s for s in r_lo.flags), f"tHb {r_lo.thb_uM:.1f}；{r_lo.flags}")
    r_hi = compute_toi(intensities_for(mua_of(140e-6, 60e-6, wl2), wl2), geom)
    _check(f"12 tHb 过高（> {THB_MAX_uM:.0f} µM）被标记",
           any("tHb" in s for s in r_hi.flags), f"tHb {r_hi.thb_uM:.1f}；{r_hi.flags}")
    r_neg = compute_toi(intensities_for(mua_of(60e-6, -8e-6, wl2), wl2), geom)
    _check("12 TOI 越界或浓度为负被标记",
           any(("TOI_raw" in s) or ("负值" in s) for s in r_neg.flags),
           f"TOI_raw {r_neg.toi_raw:.1f}；{r_neg.flags}")
    from dataclasses import replace
    r_below = compute_toi(intensities_for(mua_of(-5e-6, 45e-6, wl2), wl2), geom)
    _check("12 原始 TOI 越界保留诊断值，正负两端都不输出",
           r_neg.toi_raw > 100 and np.isnan(r_neg.toi)
           and r_below.toi_raw < 0 and np.isnan(r_below.toi))
    i_ok = intensities_for(mua_of(*c_true, wl2), wl2)
    adjusted = [compute_toi(i_ok, replace(geom, b=b)) for b in (-80., 50.)]
    _check("12 原始值正常但 k/b 校正越界不输出，不截成 0 或 100",
           all(0 < z.toi_raw < 100 and np.isnan(z.toi)
               and any("校正后" in flag for flag in z.flags) for z in adjusted))
    masked = compute_toi(intensities_for(mua_of(60e-6, -8e-6, wl2), wl2),
                         replace(geom, k=0.5))
    _check("12 线性校正不能把负浓度包装成正常读数",
           0 < masked.toi_raw * 0.5 < 100 and np.isnan(masked.toi))

    # --- 正常值不应误报 ---------------------------------------------------
    _check("12 正常生理值不触发物理判据",
           not any(("tHb" in s) or ("TOI_raw" in s) or ("负值" in s)
                   for s in r.flags), f"{r.flags}")

    # --- 配置状态与异常必须分离（告警疲劳）--------------------------------
    _check("12 正常测量 flags 为空、配置状态另放 config_notes",
           r.flags == [] and len(r.config_notes) == 1
           and "自检" in r.config_notes[0],
           f"flags={r.flags} notes={r.config_notes}")
    _check("12 valid 对正常测量为 True（此前因常驻项恒为 False）", r.valid)
    _check("12 异常时 flags 非空且 valid 转 False",
           bool(r_lo.flags) and not r_lo.valid)

    # --- 标定波长集校验（R8）----------------------------------------------
    from srs_cal.online import Calibration
    cur = [float(w) for w in hw.WAVELENGTHS_ACTIVE_NM]
    good = Calibration({"wavelengths_nm": cur,
                        "gain_correction": [0.0] * len(cur)})
    _check("12 波长集匹配时正常加载", good.calibrated and not good.wl_error)
    diff_len = Calibration({"wavelengths_nm": cur + [850.0],
                            "gain_correction": [0.0] * (len(cur) + 1)})
    _check("12 波长数不符 → 拒绝加载",
           not diff_len.calibrated and "波长数不符" in diff_len.wl_error)
    same_len = Calibration({"wavelengths_nm": [cur[0], 850.0],
                            "gain_correction": [0.0, 0.0]})
    _check("12 **长度相同而波长不同** → 拒绝（旧代码会静默算错）",
           not same_len.calibrated and "波长集不符" in same_len.wl_error,
           same_len.wl_error[:46])
    no_wl = Calibration({"gain_correction": [0.0] * len(cur)})
    _check("12 缺 wavelengths_nm 字段 → 拒绝", not no_wl.calibrated)


def t13_quality_layer() -> None:
    """13 L2.5 质量层：各判据能抓、不误报、配置项与异常项分开。"""
    print("\n[13] L2.5 质量层")
    from srs_cal.quality import (ADC_FULL_SCALE, DARK_LEVEL_MAX, KIND_CONFIG,
                                 KIND_DATA, KIND_LINK, KIND_MONITOR,
                                 MONITOR_DEV_MAX, MONITOR_MIN_WINDOWS,
                                 REJECT_RATE_FAIL, REJECT_RATE_WARN, SEV_FAIL,
                                 QualityMonitor, summarize)

    WL2 = [float(w) for w in hw.WAVELENGTHS_ACTIVE_NM]
    clean_net = {(WL2[0], 3.0): 1.0e5, (WL2[0], 4.0): 1.5e4,
                 (WL2[1], 3.0): 3.3e5, (WL2[1], 4.0): 5.5e4}
    clean_raw = {k: v - 4.3e4 for k, v in clean_net.items()}

    # --- 干净输入不应产出任何「本次异常」---------------------------------
    q = QualityMonitor(n_rho=2, n_wl=2, kb_calibrated=False,
                       active_wl=tuple(WL2))
    f = q.update(raw_by_channel=clean_raw, net_by_channel=clean_net,
                 n_used=10, n_rejected=0, dark_level={3.0: -4.3e4, 4.0: 8.2e3})
    _check("13 干净输入无异常标志", not f, f"{[x.code for x in f]}")

    # --- 配置项与异常项分开（告警疲劳）------------------------------------
    cfg = q.config_flags()
    _check("13 配置项单独产出且全为 config 类",
           cfg and all(x.kind == KIND_CONFIG for x in cfg),
           "；".join(x.code for x in cfg))
    _check("13 两距离+两波长时报「均不可用」",
           any(x.code == "no_selfcheck" for x in cfg))
    _check("13 k/b 未标定被标出",
           any(x.code == "kb_uncalibrated" for x in cfg))
    _check("13 summarize 不把配置项混进本次异常行（避免告警疲劳）",
           summarize(cfg) == "", f"'{summarize(cfg)}'")

    # --- 链路 -------------------------------------------------------------
    class _L:
        n_dropped, n_bad_checksum, n_short_cycles = 12, 0, 3
    f = q.update(link=_L())
    _check("13 链路丢字节/短周期被抓到",
           {x.code for x in f} == {"link_dropped", "link_short_cycle"}
           and all(x.kind == KIND_LINK for x in f))

    # --- 饱和 -------------------------------------------------------------
    sat = dict(clean_raw); sat[(WL2[0], 3.0)] = ADC_FULL_SCALE * 0.95
    f = q.update(raw_by_channel=sat)
    _check("13 接近满量程被抓到（severity=fail）",
           any(x.code == "saturation" and x.severity == SEV_FAIL for x in f))

    # --- 非正 -------------------------------------------------------------
    neg = dict(clean_net); neg[(WL2[0], 4.0)] = -800.0
    f = q.update(net_by_channel=neg)
    _check("13 **反演**通道扣暗后非正 → fail",
           any(x.code == "nonpositive" and x.severity == SEV_FAIL for x in f))

    # ⚠️ 监视通道（停用波长）坏掉**不得**否决整次测量。
    #    首版一视同仁，在体回放时稳定段 95% 的窗口被误判为 fail。
    mon_bad = dict(clean_net); mon_bad[(850.0, 4.0)] = -500.0
    f = q.update(net_by_channel=mon_bad)
    _check("13 **监视**通道非正只标 info，不判 fail",
           any(x.code == "nonpositive_monitor" for x in f)
           and not any(x.severity == SEV_FAIL for x in f))
    _check("13 监视通道非正不进异常行（summarize 为空）",
           summarize(f) == "", f"'{summarize(f)}'")

    # --- 尖峰剔除率两级 ---------------------------------------------------
    f_ok = q.update(n_used=100, n_rejected=10)          # 9.1%
    f_w = q.update(n_used=100, n_rejected=20)           # 16.7%
    f_f = q.update(n_used=100, n_rejected=40)           # 28.6%
    _check(f"13 剔除率 9% 不报（稳定段实测 0~15%）", not f_ok)
    _check(f"13 剔除率 17% 报 warn（阈 {REJECT_RATE_WARN:.0%}）",
           any(x.code == "reject_warn" for x in f_w))
    _check(f"13 剔除率 29% 报 fail（阈 {REJECT_RATE_FAIL:.0%}）",
           any(x.code == "reject_high" and x.severity == SEV_FAIL for x in f_f))

    # --- 暗电平 -----------------------------------------------------------
    f = q.update(dark_level={3.0: -4.3e4, 4.0: DARK_LEVEL_MAX * 1.5})
    _check("13 暗电平量级异常被抓到",
           any(x.code == "dark_level" for x in f))
    f = q.update(dark_level={3.0: -4.9e4, 4.0: 1.25e4})   # 实测正常范围
    _check("13 实测正常暗电平不误报", not f)

    # --- 停用波长监视：建基线 → 偏离才报 ----------------------------------
    q2 = QualityMonitor()
    base = {(670.0, 3.0): 1.0e5, (770.0, 3.0): 3.3e5, (810.0, 3.0): 3.3e5}
    for _ in range(MONITOR_MIN_WINDOWS + 2):
        q2.update(net_by_channel=base)
    f = q2.update(net_by_channel=base)
    _check("13 监视：比值稳定时不报", not f)
    drift = dict(base); drift[(810.0, 3.0)] = 3.3e5 * (1 + MONITOR_DEV_MAX * 2)
    f = q2.update(net_by_channel=drift)
    _check(f"13 监视：比值偏离基线 {MONITOR_DEV_MAX*2:.0%} 被抓到",
           any(x.code == "monitor_810" and x.kind == KIND_MONITOR for x in f),
           "；".join(x.text[:40] for x in f))

    q3 = QualityMonitor()
    f = q3.update(net_by_channel=drift)
    _check(f"13 监视：基线不足 {MONITOR_MIN_WINDOWS} 窗口时不报（避免开机误报）",
           not f)
    q2.reset()
    _check("13 reset 清空基线（换受试者/换档位后必须）",
           not q2.update(net_by_channel=drift))

    # --- 物理判据原样转达 -------------------------------------------------
    f = q.update(physics_flags=["tHb 2.7 µM 越界（生理 20~120）"])
    _check("13 物理判据原样转达且标为 fail",
           len(f) == 1 and f[0].severity == SEV_FAIL and "tHb" in f[0].text)

    # --- summarize 优先显示 fail ------------------------------------------
    mixed = q.update(net_by_channel=neg, n_used=100, n_rejected=20)
    s = summarize(mixed)
    _check("13 summarize 以 fail 优先",
           s.startswith("✗") and "非正" in s, s[:50])


def t14_dark_subtraction() -> None:
    """14 按时刻插值扣暗：正确性、延迟、退化情形、对周期干扰的抑制。"""
    print("\n[14] 插值扣暗")
    from srs_cal.darksub import (MAX_GAP_S, MODE_INTERP, MODE_PREV,
                                 DarkSubtractor)

    # --- 构造：暗电平线性上升，信号恒定。插值后应得到恒定净值 ------------
    ds = DarkSubtractor()
    out = ds.feed_dark(3.0, 0.0, 100.0)
    _check("14 第一个暗之前无法解析，返回空", out == [])
    # 周期内：暗在 t=0，信号在 t=0.5/1.0，下一个暗在 t=1.5
    ds.feed_signal(670.0, 3.0, 0.5, 1000.0 + 110.0)    # 该时刻暗应为 110
    ds.feed_signal(770.0, 3.0, 1.0, 2000.0 + 120.0)    # 该时刻暗应为 120
    got = ds.feed_dark(3.0, 1.5, 130.0)                # 暗 100→130 线性
    vals = {int(w): v for w, _, _, v in got}
    _check("14 下一个暗到达时才吐出（延迟 1 周期）", len(got) == 2)
    _check("14 插值扣暗得到正确净值",
           abs(vals[670] - 1000.0) < 1e-9 and abs(vals[770] - 2000.0) < 1e-9,
           f"670→{vals[670]:.3f}　770→{vals[770]:.3f}")

    # --- 对照：用上一个暗（旧行为）会残留相位误差 -------------------------
    ds2 = DarkSubtractor(mode=MODE_PREV)
    ds2.feed_dark(3.0, 0.0, 100.0)
    g = ds2.feed_signal(670.0, 3.0, 0.5, 1000.0 + 110.0)
    _check("14 prev 模式当场返回（无延迟）", len(g) == 1)
    _check("14 prev 模式残留相位误差（此处 10 counts）",
           abs(g[0][3] - 1010.0) < 1e-9, f"净值 {g[0][3]:.1f}（真值 1000）")

    # --- 对周期干扰的实际抑制：合成一段 0.0868 Hz 干扰 --------------------
    CPS, F_INT = 0.657, 0.0868
    rng = np.random.default_rng(3)
    n = 400
    true_sig = 5000.0
    ti, tp, va = [], [], []
    for c in range(n):
        t0 = c / CPS
        base = 40000.0
        for k, (lbl, dt) in enumerate((("dark", 0.0), ("sig", 0.76))):
            t = t0 + dt
            interf = 800.0 * np.sin(2 * np.pi * F_INT * t)
            if lbl == "dark":
                ti.append((t, base + interf + rng.normal(0, 20)))
            else:
                tp.append((t, true_sig + base + interf + rng.normal(0, 20)))
    for mode, store in ((MODE_INTERP, []), (MODE_PREV, [])):
        d = DarkSubtractor(mode=mode)
        di, si = 0, 0
        while di < len(ti) or si < len(tp):
            if di < len(ti) and (si >= len(tp) or ti[di][0] <= tp[si][0]):
                for _, _, _, v in d.feed_dark(3.0, *ti[di]):
                    store.append(v)
                di += 1
            else:
                for _, _, _, v in d.feed_signal(670.0, 3.0, *tp[si]):
                    store.append(v)
                si += 1
        va.append(float(np.std(store, ddof=1)))
    _check("14 合成 0.0868Hz 干扰下，插值比 prev 的逐帧 std 小 ≥2 倍",
           va[1] / va[0] >= 2.0,
           f"插值 {va[0]:.1f}　prev {va[1]:.1f}　比 {va[1]/va[0]:.2f}×")

    # --- 退化情形 ---------------------------------------------------------
    ds3 = DarkSubtractor()
    ds3.feed_dark(3.0, 0.0, 100.0)
    ds3.feed_signal(670.0, 3.0, 0.5, 1000.0)
    got = ds3.feed_dark(3.0, MAX_GAP_S + 5.0, 999.0)      # 间隔过大
    _check("14 暗间隔过大时退回用左端点，不跨洞插值",
           ds3.n_wide_gap == 1 and abs(got[0][3] - 900.0) < 1e-9,
           f"净值 {got[0][3]:.1f}（左端点 100 → 900）")

    ds4 = DarkSubtractor()
    ds4.feed_signal(670.0, 3.0, 0.5, 1000.0)              # 还没有任何暗
    ds4.feed_dark(3.0, 1.0, 100.0)
    _check("14 无左端点的帧被丢弃并计数", ds4.n_dropped_nodark == 1)

    ds5 = DarkSubtractor()
    ds5.feed_dark(3.0, 0.0, 100.0)
    for i in range(300):                                   # 暗一直不来
        ds5.feed_signal(670.0, 3.0, 0.1 * i, 1000.0)
    _check("14 待解析帧有上限，不会无限涨",
           ds5.n_pending <= 200 and ds5.n_dropped_nodark > 0,
           f"pending={ds5.n_pending} dropped={ds5.n_dropped_nodark}")

    ds6 = DarkSubtractor()
    ds6.feed_dark(3.0, 0.0, 100.0); ds6.feed_dark(4.0, 0.1, 50.0)
    ds6.feed_signal(670.0, 3.0, 0.5, 1000.0)
    ds6.feed_signal(670.0, 4.0, 0.6, 2000.0)
    a = ds6.feed_dark(3.0, 1.5, 130.0)
    b = ds6.feed_dark(4.0, 1.6, 80.0)
    _check("14 两个距离各自独立插值",
           len(a) == 1 and len(b) == 1
           and abs(a[0][3] - 890.0) < 1e-9 and abs(b[0][3] - 1940.0) < 1e-9,
           f"3cm→{a[0][3]:.1f}　4cm→{b[0][3]:.1f}")

    ds6.reset()
    _check("14 reset 清空状态",
           ds6.n_pending == 0 and not ds6._prev and ds6.n_wide_gap == 0)


def t17_derived_quantities() -> None:
    """17 派生相对量：基线、ΔHb/THI/AUC、以及「没设基线」这个状态。"""
    print("\n[17] 派生相对量（SRS 绝对浓度 − 基线）")
    from fnirs_pipeline.srs import (AucAccumulator, Baseline, SrsResult,
                                    derive, make_baseline)

    def mk(hbo_uM, hbr_uM, toi):
        return SrsResult(toi=toi, toi_raw=toi, mua=np.zeros(2),
                         mueff=np.zeros(2), slope=np.zeros(2),
                         residual=np.zeros(2),
                         c_hbo=hbo_uM * 1e-6, c_hbr=hbr_uM * 1e-6)

    base = [mk(60.0, 10.0, 85.0), mk(62.0, 10.0, 85.0), mk(61.0, 10.0, 85.0)]
    bl = make_baseline(base, t=5.0)
    _check("17 基线取算术均值", bl is not None and abs(bl.hbo - 61.0) < 1e-9
           and abs(bl.thb - 71.0) < 1e-9, f"HbO {bl.hbo:.2f} tHb {bl.thb:.2f}")
    _check("17 基线记下点数与时刻", bl.n == 3 and bl.t == 5.0)

    # --- 非有限值被跳过 ----------------------------------------------------
    bl2 = make_baseline(base + [mk(np.nan, 10.0, 85.0),
                                mk(60.0, 10.0, np.nan)], t=0.0)
    _check("17 非有限的点被跳过，不污染基线",
           bl2 is not None and bl2.n == 3 and abs(bl2.hbo - 61.0) < 1e-9)
    _check("17 一个有效点都没有时返回 None",
           make_baseline([mk(np.nan, np.nan, np.nan)]) is None)

    # --- 派生 --------------------------------------------------------------
    d = derive(mk(120.0, 20.0, 80.0), bl)
    _check("17 ΔHbO/ΔHbR/ΔtHb 是减法",
           abs(d.d_hbo - 59.0) < 1e-9 and abs(d.d_hbr - 10.0) < 1e-9
           and abs(d.d_thb - 69.0) < 1e-9,
           f"{d.d_hbo:.1f} / {d.d_hbr:.1f} / {d.d_thb:.1f} µM")
    # 2026-10-26：THI 改比值口径（基线 = 1.00），对齐 MOC400（其 THI 2.83 / ΔTHI 1.83）
    _check("17 THI = tHb/基线tHb（基线 = 1.00，MOC400 口径）",
           abs(d.thi - 140.0 / 71.0) < 1e-9
           and abs(d.d_thi - (d.thi - 1.0)) < 1e-12,
           f"THI {d.thi:.3f}　ΔTHI {d.d_thi:+.3f}")
    _check("17 基线处 THI 恰为 1.00、其余全为 0",
           (lambda z: abs(z.thi - 1.0) < 1e-12 and abs(z.d_thi) < 1e-12
            and abs(z.d_hbo) < 1e-9 and abs(z.d_thb) < 1e-9
            and abs(z.d_toi) < 1e-9)
           (derive(mk(61.0, 10.0, 85.0), bl)))
    _check("17 ΔTOI 是减法", abs(d.d_toi - (-5.0)) < 1e-9, f"{d.d_toi:.1f}")
    _check("17 ΔTOI% = ΔTOI / 基线 TOI（BRS-100「差值比率」口径）",
           abs(d.d_toi_rel - 100.0 * (-5.0) / 85.0) < 1e-9,
           f"{d.d_toi_rel:.2f}%")

    # --- 「还没设基线」必须显式返回 None，不能画 NaN ------------------------
    _check("17 没有基线时返回 None（而不是 NaN）",
           derive(mk(60.0, 10.0, 85.0), None) is None)
    _check("17 tHb=0 的基线被拒（THI 无定义）",
           not Baseline(0, 1, 0.0, 0.0, 0.0, 0.0).ok
           and derive(mk(60.0, 10.0, 85.0),
                      Baseline(0, 1, 0.0, 0.0, 0.0, 85.0)) is None)
    _check("17 本次反演无效时返回 None",
           derive(mk(np.nan, 10.0, 85.0), bl) is None
           and derive(mk(60.0, 10.0, np.nan), bl) is None)

    # --- AUC ---------------------------------------------------------------
    # 2026-10-26 改语义：喂**绝对** TOI，警戒线 = 参考 × (1 − 0.20)。
    # 旧语义（低于基线即累计）在体模上 10 分钟凭空攒 662~1013 %·s，见 t18。
    a = AucAccumulator()
    a.reset(80.0)                           # 警戒线 64
    for i in range(11):
        a.push(float(i), 60.0)              # 低于警戒线 4 个点，共 10 秒
    _check("17 AUC = (警戒线 − TOI) × 时长", abs(a.value - 40.0) < 1e-9
           and abs(a.seconds - 10.0) < 1e-9,
           f"{a.value:.1f} %O₂·s，低于警戒线 {a.seconds:.0f} s")
    a2 = AucAccumulator()
    a2.reset(80.0)
    for i in range(11):
        a2.push(float(i), 70.0)             # 低于基线、但高于警戒线 64
    _check("17 低于基线但高于警戒线不累加（警戒线本身就是死区）",
           a2.value == 0.0)
    a3 = AucAccumulator()
    a3.reset(80.0)
    a3.push(0.0, 60.0); a3.push(100.0, 60.0)   # 中间 100 秒空洞
    _check("17 间隔超过上限时跳过，不把空洞算成持续去饱和",
           a3.value == 0.0, f"gap 100s > {AucAccumulator.MAX_GAP_S}s")
    a3.reset()
    _check("17 reset 清零且清掉参考点", a3.value == 0.0 and a3.seconds == 0.0
           and a3._t_prev is None and a3.ref_toi is None)


def t18_baseline_manager() -> None:
    """18 基线状态机：自动基线等稳定、抓取、手填 TOI、AUC 与 BL 解耦（2026-10-26）。"""
    print("\n[18] 基线状态机 / 稳定判据 / AUC 解耦")
    from fnirs_pipeline.srs import (AUC_REL_DROP, BASELINE_N, SETTLE_WIN_S,
                                    AucAccumulator, BaselineManager,
                                    SettleGate, SrsResult,
                                    baseline_reject_reason, musp_power_law)

    DT = 1.5213                             # 实测扫描周期

    def mk(toi, hbo=60.0, hbr=10.0, flags=()):
        return SrsResult(toi=toi, toi_raw=toi, mua=np.zeros(2),
                         mueff=np.zeros(2), slope=np.zeros(2),
                         residual=np.zeros(2), flags=list(flags),
                         c_hbo=hbo * 1e-6, c_hbr=hbr * 1e-6)

    def I_const(level=1.0):
        # 四路：强的一路 1e6，弱的一路 2e3（模仿 770/3 与 670/4 的量级差）
        return np.array([[3e5, 2e3], [1e6, 3e4]]) * level

    # --- AUC：噪声不再凭空累积 ---------------------------------------------
    rng = np.random.default_rng(0)
    a = AucAccumulator()
    a.reset(80.0)
    for i in range(400):                    # 约 10 分钟，σ 取实测最差的 2.42
        a.push(i * DT, 80.0 + rng.normal(0.0, 2.42))
    _check("18 基线处只有噪声（σ 2.42）时 10 分钟 AUC 为 0",
           a.value == 0.0, f"警戒线 {a.threshold:.1f}，旧语义下会攒约 1000 %·s")
    _check("18 警戒线 = 参考 × (1 − AUC_REL_DROP)，value_min = value/60",
           abs(a.threshold - 80.0 * (1 - AUC_REL_DROP)) < 1e-9
           and AucAccumulator().threshold is None)

    # --- 进基线的筛选：用 compute_toi 真产出的 flag，措辞改了这里会报 --------
    wl2 = hw.WAVELENGTHS_ACTIVE_NM
    geom = hw.geometry(wavelengths_nm=wl2)

    def intensities_for(c_hbo, c_hbr):
        """反推能产出给定浓度的光强（I3 固定，I4 由目标斜率定）。同 t12。"""
        E = hemoglobin_extinctions([float(w) for w in wl2], hw.EXTINCTION_TABLE)
        mua = LN10 * (E @ np.array([c_hbo, c_hbr]))
        musp = musp_power_law(np.asarray(wl2, float), hw.MUSP_REF_800,
                              hw.MUSP_EXPONENT)
        mueff = np.sqrt(3.0 * mua * musp)
        slope = (mueff + 2.0 / float(np.mean(hw.RHO_CM))) / LN10
        I3 = np.full(len(wl2), 1e6)
        return np.column_stack([I3, I3 / 10.0 ** slope])

    I_ok = intensities_for(42e-6, 18e-6)
    r_ok = compute_toi(I_ok, geom)
    r_neg = compute_toi(intensities_for(60e-6, -8e-6), geom)
    r_low_thb = compute_toi(intensities_for(3.5e-6, 1.5e-6), geom)
    # 整体缩放到最远探测器只剩 MIN_COUNTS 的 75%：斜率不变 → TOI 不变，
    # 只多一条「计数不足」
    r_dim = compute_toi(I_ok * (0.75 * MIN_COUNTS / I_ok[:, -1].min()), geom)
    _check("18 正常点可进基线", baseline_reject_reason(r_ok) == "")
    _check("18 浓度为负 / TOI 越界的点被挡",
           baseline_reject_reason(r_neg) != "", baseline_reject_reason(r_neg)[:30])
    _check("18 tHb 越界**不挡**（体模上恒触发，挡了永远设不上基线）",
           any("tHb" in f for f in r_low_thb.flags)
           and baseline_reject_reason(r_low_thb) == "")
    _check("18 计数不足**不挡**（前额可能一直如此），但会被识别",
           any("计数不足" in f for f in r_dim.flags)
           and baseline_reject_reason(r_dim) == ""
           and abs(r_dim.toi - r_ok.toi) < 1e-6,
           f"TOI {r_dim.toi:.2f} vs {r_ok.toi:.2f}")

    # --- 稳定判据 ------------------------------------------------------------
    g = SettleGate()
    t = 0.0
    while t < SETTLE_WIN_S - DT:
        g.push(t, I_const()); t += DT
    _check("18 不满 60 s 时判据未就绪（不放行）", not g.ready and not g.stable)
    for _ in range(5):
        g.push(t, I_const()); t += DT
    _check("18 恒定光强满 60 s 后放行", g.stable, f"metric {g.metric:.4f}")
    g2 = SettleGate()
    for i in range(80):                     # 强的一路每分钟涨 10%
        g2.push(i * DT, I_const(1.0 + 0.10 * i * DT / 60.0))
    _check("18 每分钟变 10% 判为不稳", g2.ready and not g2.stable
           and abs(g2.metric - 0.10) < 0.02, f"metric {g2.metric:.3f}")
    g3 = SettleGate()
    for i in range(80):                     # 弱的一路 ±20% 乱跳，强的一路不动
        I = I_const(); I[0, 1] *= 1.0 + 0.2 * rng.standard_normal()
        g3.push(i * DT, I)
    _check("18 只看最强一路：弱通道自身噪声不阻止放行", g3.stable,
           f"metric {g3.metric:.4f}")
    # 光强平、TOI 在爬：103952 的实际情形（TOI 60 s 内爬 10~20 点，光强判据已放行）
    g4, g5 = SettleGate(), SettleGate()
    for i in range(80):
        g4.push(i * DT, I_const(), 60.0 + 15.0 * i * DT / 60.0)
        g5.push(i * DT, I_const(), 80.0 + 0.5 * np.sin(i))
    _check("18 光强平但 TOI 每分钟爬 15 点 → 不稳（光强稳 ≠ TOI 稳）",
           g4.metric < 0.02 and not g4.stable,
           f"光强 {g4.metric:.3f}，TOI {g4.metric_toi:.1f} 点/60s")
    _check("18 光强平且 TOI 只在 ±0.5 内抖 → 稳", g5.stable,
           f"TOI {g5.metric_toi:.2f} 点/60s")

    # --- 状态机：自动基线 ----------------------------------------------------
    # 2026-10-26 第二轮：判据是指示灯不是闸门 —— 攒够 N 点就设，不等稳定。
    m = BaselineManager()
    t = 0.0
    while m.phase != m.SET and t < 200:
        m.push(t, mk(80.0), I_const()); t += DT
    bl = m.baseline
    _check("18 攒够 N 点立刻设基线，不等稳定判据（N 点 ≈ 30 s）",
           bl is not None and bl.source == "auto" and bl.n == BASELINE_N
           and abs(bl.toi - 80.0) < 1e-9 and t < SETTLE_WIN_S,
           f"t={t:.0f}s < 判据窗 {SETTLE_WIN_S:.0f}s")
    _check("18 判据窗还没攒满 → **不**标 unstable（没判过 ≠ 不稳，否则恒亮）",
           not bl.unstable and not m.gate.ready and not m.state.gate_ready)
    # 继续喂稳定信号：判据窗攒满并通过 → 实时状态转「稳定」，基线一动不动
    bl_before = m.baseline
    while not m.gate.stable and t < 300:
        m.push(t, mk(80.0), I_const()); t += DT
    _check("18 判据是实时指示灯：信号转稳后 state 跟着变，基线不动",
           m.state.gate_ready and m.state.gate_stable
           and m.baseline is bl_before and not m.state.suggest_recapture,
           f"t={t:.0f}s")
    _check("18 首次设基线时 AUC 继承其 TOI 为参考点",
           m.auc.ref_toi is not None and abs(m.auc.ref_toi - 80.0) < 1e-9)

    # --- 抓取：BL 立即作废，AUC 不断档 ---------------------------------------
    for _ in range(5):                      # 先去饱和到 50（警戒线 64 以下）
        m.push(t, mk(50.0), I_const()); t += DT
    v0 = m.auc.value
    m.capture()
    _check("18 抓取：旧基线立即作废，进入采集（captured）",
           m.baseline is None and m.phase == m.COLLECTING
           and m.state.collecting_mode == "captured")
    for _ in range(3):
        m.push(t, mk(50.0), I_const()); t += DT
    _check("18 重抓 BL 期间 AUC 照常累计（与 BL 解耦）",
           m.auc.value > v0 and m.auc.value > 0, f"{v0:.0f} → {m.auc.value:.0f}")
    while m.phase != m.SET:
        m.push(t, mk(70.0), I_const()); t += DT
    _check("18 抓取完成后 AUC 参考点不变（不随 BL 改）",
           abs(m.auc.ref_toi - 80.0) < 1e-9 and m.baseline.source == "captured")

    # --- 手填 TOI ------------------------------------------------------------
    hbo_before = m.baseline.hbo
    ok = m.set_manual_toi(65.0)
    _check("18 手填只改 TOI，浓度基线不动，source=manual",
           ok and abs(m.baseline.toi - 65.0) < 1e-9
           and m.baseline.hbo == hbo_before and m.baseline.source == "manual")
    _check("18 手填不动 AUC 参考点", abs(m.auc.ref_toi - 80.0) < 1e-9)
    _check("18 手填非法值被拒", not m.set_manual_toi(float("nan"))
           and not m.set_manual_toi(0.0) and not m.set_manual_toi(120.0))
    m2 = BaselineManager()
    _check("18 还没有浓度基线时手填被拒", not m2.set_manual_toi(70.0))

    # --- AUC 复位：参考点取当前 BL，BL 不动 ----------------------------------
    m.reset_auc()
    _check("18 AUC复位：清零，参考点 = 当前 BL 的 TOI，BL 不动",
           m.auc.value == 0.0 and abs(m.auc.ref_toi - 65.0) < 1e-9
           and abs(m.baseline.toi - 65.0) < 1e-9)

    # --- 带 flag 的点：挡 / 收但标低信号 -------------------------------------
    m3 = BaselineManager()
    m3.capture()
    t = 0.0
    for i in range(BASELINE_N + 5):
        fl = ["TOI_raw 120.0% 越界（物理上限 0~100）"] if i < 5 else ["最远探测器计数不足"]
        m3.push(t, mk(80.0, flags=fl), I_const()); t += DT
    _check("18 物理越界的点被跳过并计数，低信号点收下并标 low_signal",
           m3.phase == m3.SET and m3.baseline.low_signal
           and m3.baseline.n == BASELINE_N and m3.state.n_skipped == 5,
           f"跳过 {m3.state.n_skipped}（{m3.state.last_skip[:12]}…），"
           f"基线 n={m3.baseline.n if m3.baseline else '—'}")

    # --- 信号一直不稳：照样设上，不再阻塞 ------------------------------------
    m4 = BaselineManager()
    t = 0.0
    while m4.phase != m4.SET and t < 300:
        m4.push(t, mk(80.0), I_const(1.0 + 0.10 * t / 60.0)); t += DT
    _check("18 信号一直不稳也照设上（不再阻塞），~30 s 就有基线",
           m4.baseline is not None and t < 60.0, f"t={t:.0f}s")

    # --- 判据已能判且判为不稳时重抓 → 这次才标 unstable ----------------------
    while not m4.gate.ready:                # 先把判据窗喂满（仍在变）
        m4.push(t, mk(80.0), I_const(1.0 + 0.10 * t / 60.0)); t += DT
    m4.capture()
    while m4.phase != m4.SET:
        m4.push(t, mk(80.0), I_const(1.0 + 0.10 * t / 60.0)); t += DT
    _check("18 判过且判为不稳时设的基线 → 标 unstable",
           m4.baseline.unstable and m4.gate.ready and not m4.gate.stable,
           f"t={t:.0f}s，光强判据 {m4.gate.metric:.3f}")
    _check("18 仍然不稳时不建议重抓（重抓也白搭）",
           not m4.state.suggest_recapture)
    bl4 = m4.baseline
    while not m4.gate.stable and t < 1000:  # 信号稳下来（光强不再变）
        m4.push(t, mk(80.0), I_const(1.10)); t += DT
    _check("18 不稳的基线 + 信号已稳 → 建议重抓，但基线仍不自动改",
           m4.state.suggest_recapture and m4.baseline is bl4, f"t={t:.0f}s")

    m.reset()
    _check("18 reset：基线、AUC、参考点全部清掉",
           m.baseline is None and m.phase == m.COLLECTING
           and m.auc.value == 0.0 and m.auc.ref_toi is None)


def t19_online_ui() -> None:
    """19 online 界面（2026-10-26 改版）：真窗口、真 _on_frames，离屏运行。"""
    print("\n[19] online 界面：自动基线 / 抓取 / 手填 / AUC 复位 / 事件 / 时间窗")
    import os
    import shutil
    import tempfile

    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5 import QtWidgets

    from srs_cal.online import (CAL_DIR, SPAN_CHOICES,
                                Calibration, OnlineWindow)
    from srs_cal.protocol import Frame

    def npts(curve) -> int:
        """曲线上有几个**有限**点。⚠️ 不能写 `len(arr or [])`：
        非空 ndarray 参与 `or` 会抛「真值歧义」。"""
        y = curve.getData()[1]
        return 0 if y is None else int(np.isfinite(y).sum())

    # 净光强取 150943（手臂）的实测中位数，v5 标定下 TOI 约 88，不触发物理越界
    NET = {(670.0, 3.0): 113641, (670.0, 4.0): 18108,
           (770.0, 3.0): 343269, (770.0, 4.0): 56690}
    DARK, DT = 1000, 1.5213

    def frames(c0, n, scale=1.0, channel=1):
        """channel 默认 1 —— 真机数据帧的 byte10 实测恒为 0x01。"""
        out = []
        for cyc in range(c0, c0 + n):
            base = cyc * DT
            for rho in (3.0, 4.0):
                out.append(Frame(wavelength_nm=0.0, distance_cm=rho, adc=DARK,
                                 channel=channel, raw=b"", t_host=base,
                                 cycle_id=cyc))
                for j, wlx in enumerate(hw.WAVELENGTHS_ACTIVE_NM):
                    out.append(Frame(
                        wavelength_nm=float(wlx), distance_cm=rho,
                        adc=int(NET[(float(wlx), rho)] * scale) + DARK,
                        channel=channel, raw=b"", t_host=base + 0.1 * (j + 1),
                        cycle_id=cyc))
        return out

    tmp = Path(tempfile.mkdtemp(prefix="online_t19_"))
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    cal = Calibration.load(CAL_DIR / "标定_v5_探头优化_双波长.json")
    win = OnlineWindow(cal, archive_dir=tmp)
    try:
        _check("19 MBLL 已不挂载；主页 / 调试两页",
               not hasattr(win, "_mbll") and win.tabs.count() == 2
               and [win.tabs.tabText(i) for i in range(2)] == ["主页", "调试"])

        # --- 第一个窗口攒满前：画进度，不出半成品 -----------------------------
        win._start_record()                 # 事件要写到归档旁，先开归档
        win._on_frames(frames(0, 3))
        win._refresh()
        _check("19 窗口没攒满时不出 TOI 点，图里画进度（不出半成品）",
               len(win.toi_hist) == 0 and win.txt_toi.isVisible()
               and "攒第一个平均窗" in win.txt_toi.toPlainText(),
               win.txt_toi.toPlainText().replace("\n", " ")[:34])

        # --- 自动基线：恒定信号 150 周期（≈228 s）---------------------------
        win._on_frames(frames(3, 147))
        win._refresh()
        b = win.bl.baseline
        _check("19 攒满后进度撤掉，曲线接管", not win.txt_toi.isVisible()
               and len(win.toi_hist) > 0)
        _check("19 THI 指数有曲线，且不依赖基线（与 TOI 同时出，早于相对量）",
               npts(win.c_thi) > 0
               and len(win.thi_hist) == len(win.toi_hist)
               and win.t_hist[0] < b.t,
               f"{npts(win.c_thi)} 点，首点 t={win.t_hist[0]:.0f}s，"
               f"基线 t={b.t:.0f}s，tHb {win.thi_hist[-1]:.1f} µM")
        _check("19 THI 指数与 THI 比值各占一格，标题自带限定词（不再挤一行）",
               win.cells["thi_abs"].text() not in ("—", "")
               and win.cells["thi"].text() not in ("—", "")
               and [t for k, t, _ in win.CELLS if k == "thi_abs"] == ["THI 指数 (µM)"]
               and [t for k, t, _ in win.CELLS if k == "thi"] == ["THI 比值"],
               f"指数 {win.cells['thi_abs'].text()}　"
               f"比值 {win.cells['thi'].text()}")
        _check("19 TOI 出点，时间轴是数据时刻（从 0 起）",
               len(win.toi_hist) > 0 and win.t_hist[0] >= 0.0
               and win.t_hist[-1] > 150.0,
               f"{len(win.toi_hist)} 点，t {win.t_hist[0]:.0f}~{win.t_hist[-1]:.0f}s，"
               f"TOI {win.toi_hist[-1]:.1f}")
        _check("19 攒够点就自动设基线，不等稳定判据",
               b is not None and b.source == "auto"
               and "已设" in win.lbl_bl.text() and b.t < 70.0,
               f"t={b.t:.0f}s｜{win.lbl_bl.text()[:40]}")
        _check("19 基线由 N 个 TOI 点组成，设定时刻 = 第 N 个点的时刻",
               b.n == win._need and abs(b.t - win.t_hist[win._need - 1]) < 1e-6,
               f"n={b.n}，t={b.t:.1f}s = 第 {win._need} 个 TOI 点")
        _check("19 基线虚线与 AUC 警戒线画在 TOI 图上",
               npts(win.c_bl_line) == 2 and npts(win.c_auc_line) == 2)
        _check("19 ΔHbO/ΔHbR/ΔtHb/ΔTHI/ΔTOI/AUC 六条曲线都有点",
               all(npts(c) > 0 for c in win.c_rel.values())
               and npts(win.c_auc) > 0,
               "、".join(f"{k}:{npts(c)}" for k, c in win.c_rel.items()))
        _check("19 八个量各占一格，ΔTOI 同时给点数与 %",
               all(win.cells[k].text() not in ("—", "")
                   for k, _, _ in win.CELLS)
               and "%）" in win.cells["d_toi"].text(),
               "　".join(f"{t}={win.cells[k].text()}"
                         for k, t, _ in win.CELLS)[:78])

        # --- 手填 TOI -------------------------------------------------------
        hbo0, ref0 = b.hbo, win.bl.auc.ref_toi
        win.spn_bl_toi.setValue(70.0)
        win.btn_bl_apply.click()
        b2 = win.bl.baseline
        _check("19 手填只改 TOI 基线，AUC 参考点不动",
               b2.toi == 70.0 and b2.source == "manual" and b2.hbo == hbo0
               and win.bl.auc.ref_toi == ref0)

        # --- 抓取：立即作废 → 采集 → 设上；曲线在切换处断开 ----------------
        n_before = len(win.td_hist)
        win.btn_capture.click()
        win._refresh()
        _check("19 抓取：旧基线立即作废，状态行显示采集中",
               win.bl.baseline is None and "采集中" in win.lbl_bl.text())
        win._on_frames(frames(150, 30))
        win._refresh()
        d_toi = np.fromiter(win.d_hist["d_toi"], float)
        _check("19 抓取完成（source=captured），新旧两段之间用 NaN 断开",
               win.bl.baseline is not None
               and win.bl.baseline.source == "captured"
               and len(win.td_hist) > n_before
               and np.isnan(d_toi[n_before]),
               f"断点在第 {n_before} 点")

        # --- AUC 复位 -------------------------------------------------------
        win.btn_auc_reset.click()
        _check("19 AUC复位：清零，参考点 = 当前基线 TOI",
               win.bl.auc.value == 0.0
               and win.bl.auc.ref_toi == win.bl.baseline.toi)

        # --- 事件标记：竖线 + 写进归档旁的 .events.csv ----------------------
        win.txt_event.setText("袖带充气")
        win.btn_mark.click()
        ev = sorted(tmp.glob("*.events.csv"))
        body = ev[0].read_text(encoding="utf-8-sig") if ev else ""
        _check("19 事件标记覆盖双通道主页和调试曲线，写入 <归档名>.events.csv",
               len(win.events) == 1 and len(win._event_lines[0]) == 5 + len(win.trend_plots)
               and set(win.trend_plots) <= {plot for plot, _ in win._event_lines[0]}
               and len(ev) == 1 and "袖带充气" in body
               and body.startswith("wall_time,t_host,t_rel_s,label"),
               ev[0].name if ev else "未写出")

        # --- 时间窗 ----------------------------------------------------------
        names = [n for n, _ in SPAN_CHOICES]
        win.cmb_span.setCurrentIndex(names.index("全程"))
        win._refresh()
        x0, x1 = win.p_toi.viewRange()[0]
        _check("19 时间窗「全程」覆盖整段数据",
               x0 <= win.t_hist[0] + 1.0 and x1 >= win.t_hist[-1] - 1.0,
               f"view {x0:.0f}~{x1:.0f}s，数据 {win.t_hist[0]:.0f}~{win.t_hist[-1]:.0f}s")
        win.cmb_span.setCurrentIndex(names.index("1 分钟"))
        win._refresh()
        x0, x1 = win.p_toi.viewRange()[0]
        _check("19 时间窗「1 分钟」只看最近 60 s，右端钉在最新点",
               abs((x1 - x0) - 60.0) < 8.0 and abs(x1 - win.t_hist[-1]) < 8.0,
               f"view {x0:.0f}~{x1:.0f}s（跨度 {x1-x0:.0f}）")
        # 记录比窗口短时不留空白，否则曲线被挤到左边一小块
        win.cmb_span.setCurrentIndex(names.index("1 小时"))
        win._refresh()
        x0, x1 = win.p_toi.viewRange()[0]
        _check("19 记录比时间窗短时显示全部，不往后留空白",
               x1 - win.t_hist[-1] < 30.0,
               f"view 右端 {x1:.0f}s，数据末 {win.t_hist[-1]:.0f}s")

        # --- 派生量这一格出错不能拖垮 TOI ----------------------------------
        def _boom(*a, **k):
            raise RuntimeError("故意炸")
        win.bl.push = _boom
        n_toi = len(win.toi_hist)
        win._on_frames(frames(180, 10))
        win._refresh()
        _check("19 派生量出错时 TOI 照常出点，且界面明示",
               len(win.toi_hist) > n_toi and "派生量出错" in win.lbl_sub.text(),
               f"{n_toi} → {len(win.toi_hist)}")
        del win.bl.push                      # 还原成类上的方法

        # --- 通道选择（2026-10-28）------------------------------------------
        from srs_cal.protocol import (CHANNEL_MAX, CHANNEL_MIN,
                                      build_brightness, format_frame)
        _check("19 通道下拉框有 CHANNEL_MIN~CHANNEL_MAX 共 4 项",
               win.cmb_chan.count() == CHANNEL_MAX - CHANNEL_MIN + 1
               and [win.cmb_chan.itemData(i) for i in range(win.cmb_chan.count())]
               == list(range(CHANNEL_MIN, CHANNEL_MAX + 1)),
               f"{win.cmb_chan.count()} 项")
        sent: list = []
        win.worker = type("W", (), {"send": lambda self, b: sent.append(b)})()
        _check("19 在线窗口和各通道初始光强均为 50",
               win.spn_bright.value() == 50 and set(win._gear_by_ch.values()) == {50})
        win.spn_bright.setValue(15)
        # 档位走防抖定时器，自检里没有事件循环等它 —— 直接调一次。
        win._send_brightness()
        _check("19 改档位立即下发，byte5=档位、byte6=当前查看的通道",
               sent and sent[-1][5] == 15 and sent[-1][6] == win.channel(),
               format_frame(sent[-1])[:26] if sent else "没发")
        # ⚠️ 2026-10-29 改口：「查看」下拉是**纯视角切换**，不下发也不清屏。
        #    改造前它会走 _send_brightness → 末尾清屏，于是"看一眼 2 号
        #    再看回 1 号"会把两边的曲线都清掉、每次都要重新攒窗口。
        #    多通道同时计算的意义就是数据已经在后台算着，切过去该立刻就有。
        #    设备控制已经归开关复选框（启停）和档位框（光强）了。
        n_before = len(sent)
        win.cmb_chan.setCurrentIndex(2)          # 通道 3
        _check("19 切换「查看」通道**不下发**（设备控制归开关与档位框）",
               len(sent) == n_before and win.channel() == 3,
               f"切视角后又发了 {len(sent) - n_before} 帧")
        # 标定警告要在**该通道真有数据**时出现 —— 那才是会误导人的情况
        # （屏上有一个像模像样的 TOI，但它是拿 1 号的 G(λ) 算的）。
        # 没数据时优先报「无数据」，那条更要紧，见 _refresh_chan_label。
        win._on_frames(frames(0, 5, channel=3))
        win._refresh_chan_label()
        _check("19 非 1 号通道**且有数据**时，提示标定不适用（共用 1 号的标定）",
               "标定" in win.lbl_chan.text() and "通道 3" in win.lbl_chan.text(),
               win.lbl_chan.text()[:44])
        win.pipes[3].reset()
        win.pipes[3].n_frames = 0        # 还原，后面还要验「通道 3 无数据」

        # --- 以回传为准：byte10 不符就当没有，不拿来充数 --------------------
        win._on_frames(frames(0, 40))            # 这些帧 byte10 恒为 1
        win._refresh()
        # 看的是**每条流水线自己的**帧数（_chan_counts），不是窗口级累计 ——
        # 后者切换查看通道时不归零，会把别的通道的帧算到这一个头上。
        mine, other = win._chan_counts()
        _check("19 选通道 3 却只收到标着通道 1 的帧 → 一个点都不出",
               len(win.toi_hist) == 0 and mine == 0 and other > 0,
               f"本通道 {mine} 帧，其他通道 {other} 帧")
        # 提示的口径 2026-10-29 改过：原先说「设备未切换」，但通道其实是
        # 累加的、切换也确实生效了，收不到只说明该通道没在回传（没发启动帧／
        # 被停止帧关了／无硬件）。判据跟着改成「没有回传」。
        _check("19 界面明说「没有」，不是「在攒」",
               "没有数据" in win.txt_toi.toPlainText()
               and "✗" in win.lbl_chan.text()
               and "没有回传" in win.lbl_chan.text(),
               win.lbl_chan.text()[:44])

        win.cmb_chan.setCurrentIndex(0)          # 回通道 1
        win._on_frames(frames(40, 40))
        win._refresh()
        mine, other = win._chan_counts()
        _check("19 回到通道 1：帧被收下，提示撤掉",
               mine > 0 and other == 0 and win.lbl_chan.text() == "",
               f"本通道收下 {mine} 帧，其他通道 {other} 帧")
        _check("19 调光指令默认带100帧（档位0、通道1）",
               build_brightness(0x00) == bytes.fromhex(
                   "55AA1A0101000164" + "00" * 17 + "81"),
               format_frame(build_brightness(0x00)))

        # 桌面快捷启动使用默认光强 50、每档 50 帧。停止仍写光强 0。
        n0 = len(sent)
        win._on_cmd_start_ch2()
        _check("19 「启动通道2」送出的字节与指定值逐字节相同",
               sent[-1] == bytes.fromhex(
                   "55AA1A0101320232" + "00" * 17 + "82")
               and win.spn_bright.value() == 50 and win.channel() == 2
               and len(sent) == n0 + 1,
               f"档位 {win.spn_bright.value()}　通道 {win.channel()}　"
               f"本次发 {len(sent) - n0} 帧")
        win._on_cmd_stop_ch1()
        _check("19 「关闭通道一」byte4=00，不被重造成启动帧",
               sent[-1] == bytes.fromhex(
                   "55AA1A0100000132" + "00" * 17 + "4E")
               and sent[-1][4] == 0x00 and len(sent) == n0 + 2,
               f"末帧 byte4={sent[-1][4]:02X}，共发 {len(sent) - n0} 帧")
        win.cmb_chan.setCurrentIndex(0)          # 回通道 1，别影响后面的清屏断言
        win.worker = None

        # --- 清屏 -----------------------------------------------------------
        win._reset()
        _check("19 清屏：基线、AUC、事件线、THI 与相对量历史全清，重新开始采集",
               win.bl.baseline is None and win.bl.phase == win.bl.COLLECTING
               and not win.events and not win._event_lines
               and len(win.td_hist) == 0 and len(win.auc_hist) == 0
               and len(win.thi_hist) == 0)
        win._refresh()
        _check("19 清屏后读数也清掉、进度条回来（不能停在旧值装作还在测）",
               win.lbl_toi.text() == "—"
               and all(l.text() == "—" for l in win.cells.values())
               and win.txt_toi.isVisible(),
               f"大数 {win.lbl_toi.text()}　"
               f"格子 {win.cells['thi_abs'].text()}　"
               f"进度 {win.txt_toi.isVisible()}")
    finally:
        win._stop_record()
        win.close()
        shutil.rmtree(tmp, ignore_errors=True)


def t20_acquire_channel() -> None:
    """20 acquire 的通道选择（2026-10-29）：下发、以回传校验、入库记录。"""
    print("\n[20] acquire 通道：下发 byte6 / 回传 byte10 校验 / 写进 xlsx")
    import os
    import tempfile

    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from PyQt5 import QtWidgets

    from srs_cal import acquire as acq
    from srs_cal.protocol import (CHANNEL_MAX, CHANNEL_MIN, EXPECTED_CHANNEL,
                                  Frame, build_brightness, build_frame)
    from srs_cal.run_calibration import load_xlsx

    class _FakeWorker:
        """只记下发出去的字节，不碰串口。"""

        def __init__(self) -> None:
            self.sent: list[bytes] = []

        def send(self, payload: bytes) -> None:
            self.sent.append(payload)

        def stop(self) -> None:
            pass

    def frames(channel: int, n_cycles: int = 1):
        """一个完整扫描周期 = (1 暗 + 5 波长) × 2 距离。

        `raw` 用 `build_frame` 造真字节 —— acquire 的终端打印会去校验它，
        给 `b""` 会在打印那一行抛 IndexError（本块第一版就是这么挂的）。
        """
        out = []
        for _ in range(n_cycles):
            for rho in acq.RHOS:
                for w, adc in [(0.0, 850_000)] + [(x, 880_000) for x in acq.WLS]:
                    out.append(Frame(wavelength_nm=w, distance_cm=rho, adc=adc,
                                     channel=channel,
                                     raw=build_frame(w, rho, adc, channel)))
        return out

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    win = acq.MainWindow(simulate=True)
    win.chk_print.setChecked(False)          # 否则 144 帧全打到自检输出里
    try:
        _check("20 下拉框有 CHANNEL_MIN~CHANNEL_MAX 共 4 项，默认 1",
               win.cmb_chan.count() == CHANNEL_MAX - CHANNEL_MIN + 1
               and win.channel() == EXPECTED_CHANNEL,
               f"{win.cmb_chan.count()} 项，当前 {win.channel()}")

        # --- 下发：档位与通道同一帧 -----------------------------------------
        win.worker = _FakeWorker()
        _check("20 未下发的通道显示默认值，保留未知光强",
               win.spn_bright.value() == win.gear_in_effect() == 50
               and not win._gear_by_ch and win.lbl_gearhex.text() == "= 0x32")
        win.spn_bright.setValue(100)
        win._send_brightness()
        win.spn_bright.setValue(101)
        win.cmb_chan.setCurrentIndex(win.cmb_chan.findData(3))
        _check("20 切换通道取消未发送调光，通道 3 不继承通道 1 光强",
               win.worker.sent == [build_brightness(100, 1)] and not win._bright_timer.isActive()
               and win.spn_bright.value() == 50 and win.lbl_gearhex.text() == "= 0x32"
               and not win.chk_ch[3].isChecked() and win.channel_in_effect() == 1)
        win.spn_bright.setValue(0x0F)
        win._send_brightness()
        sent = win.worker.sent[-1]
        _check("20 仅显式调光后下发，byte5=档位、byte6=通道",
               sent == build_brightness(0x0F, 3)
               and sent[5] == 0x0F and sent[6] == 3,
               sent.hex(" ").upper()[:29])
        _check("20 下发后 channel_in_effect 跟上（未连接时不乱报）",
               win.channel_in_effect() == 3)

        # --- 回传校验：说好的通道 3，来的却都是通道 1 -------------------------
        win.on_frames(frames(1, n_cycles=4))
        win._refresh_chan_label()
        _check("20 选通道 3 却只收到标着通道 1 的帧 → 一帧都不收",
               win._n_chan_ok == 0 and win._n_chan_bad == 48
               and win.latest == {},
               f"收 {win._n_chan_bad} 帧全部丢弃，实时表 {len(win.latest)} 项")
        _check("20 界面明说「没有」，不是「在攒」",
               "无数据" in win.lbl_chan.text()
               and "没有回传" in win.lbl_chan.text(),
               win.lbl_chan.text()[:34])
        _check("20 原始帧窗口仍留着这些帧（丢的只是显示与入库，不是证据）",
               len(win.raw_buf) == 48)

        # --- 这种状态下不许开采：进度条停在 0% 比报错更难查 -------------------
        n_takes = len(win.takes)
        win.start_capture("A2")
        _check("20 本通道没有数据时拦住采集，不让进度条空转",
               win.capturing is None and len(win.takes) == n_takes
               and "没开始采集" in win.lbl_banner.text(),
               win.lbl_banner.text()[:30])

        # --- 回到通道 1：帧被收下 ---------------------------------------------
        win.cmb_chan.setCurrentIndex(win.cmb_chan.findData(1))
        _check("20 切回通道 1 恢复光强 100，通道 3 仍是 15",
               win.spn_bright.value() == win.gear_in_effect() == 100
               and win.lbl_gearhex.text() == "= 0x64" and win._gear_by_ch[3] == 15
               and len(win.worker.sent) == 2 and not win._bright_timer.isActive())
        _check("20 换通道清掉实时读数（旧通道的数字不能留在屏上）",
               win.latest == {} and win._n_chan_bad == 0
               and all(l.text() == "—" for l in win.live_lbl.values()))
        win.on_frames(frames(1, n_cycles=4))
        win._refresh_chan_label()
        _check("20 回到通道 1：帧被收下，提示撤掉",
               win._n_chan_ok == 48 and win._n_chan_bad == 0
               and win.lbl_chan.text() == "",
               f"收下 {win._n_chan_ok} 帧")

        # --- 采集一次，通道要进 Take 与 xlsx ---------------------------------
        win.spn_frames.setValue(24)
        win.start_capture("A2")
        _check("20 本通道有数据时正常开采", win.capturing == "A2")
        win.on_frames(frames(1, n_cycles=6))
        _check("20 Take 记下经校验的通道号和所选通道的光强",
               len(win.takes) == 1 and win.takes[0].channel == 1 and win.takes[0].brightness == 100,
               f"channel={win.takes[0].channel if win.takes else None}")

        # --- 两条固定的协议测试帧 ------------------------------------------
        # 用独立的 26 字节对照串检查按钮下发的完整指令。
        WANT_CH2 = bytes.fromhex(
            "55AA1A0101320264" + "00" * 17 + "B4")
        WANT_STOP = bytes.fromhex(
            "55AA1A0100000164000000000000000000000000000000000080")
        _check("20 对照串本身就是 26 字节（上一版拆成两段写多了一个字节）",
               len(WANT_CH2) == 26 and len(WANT_STOP) == 26,
               f"{len(WANT_CH2)} / {len(WANT_STOP)} 字节")
        win.worker = _FakeWorker()
        win.cmb_chan.setCurrentIndex(win.cmb_chan.findData(1))
        win._on_cmd_start_ch2()
        _check("20 「启动通道2」送出的字节与指定值逐字节相同",
               win.worker.sent[-1] == WANT_CH2,
               win.worker.sent[-1].hex(" ").upper()[:23] + " … "
               + f"{win.worker.sent[-1][-1]:02X}")
        _check("20 「启动通道2」后界面跟上（档位 50、通道 2），且不二次下发",
               win.spn_bright.value() == 50 and win.channel() == 2
               and len(win.worker.sent) == 1,
               f"档位 {win.spn_bright.value()}　通道 {win.channel()}　"
               f"共发 {len(win.worker.sent)} 帧")
        win._on_cmd_stop_ch1()
        _check("20 「关闭通道一」送出的字节与指定值逐字节相同（byte4=00 停止）",
               win.worker.sent[-1] == WANT_STOP
               and win.worker.sent[-1][4] == 0x00,
               win.worker.sent[-1].hex(" ").upper()[:23] + " … "
               + f"{win.worker.sent[-1][-1]:02X}")
        _check("20 停止帧发送 0，界面保留通道 1 启动光强，且不重发",
               win.spn_bright.value() == 100 and win.channel() == 1
               and len(win.worker.sent) == 2,
               f"共发 {len(win.worker.sent)} 帧，"
               f"末帧 byte4={win.worker.sent[-1][4]:02X}")
        _check("20 固定帧按钮把对应通道的复选框也调过来（界面不与字节分叉）",
               win.chk_ch[2].isChecked() and not win.chk_ch[1].isChecked(),
               f"{ {c: win.chk_ch[c].isChecked() for c in sorted(win.chk_ch)} }")

        # --- 每通道开关（2026-10-29 新增，与 online 同一套做法）------------
        from srs_cal.protocol import CMD_START as _START
        from srs_cal.protocol import CMD_STOP as _STOP
        _check("20 四个通道各有一个开关复选框",
               sorted(win.chk_ch) == list(range(CHANNEL_MIN, CHANNEL_MAX + 1)))
        # ⚠️ 起始状态要显式摆正：前面那些下发已经把 3 号的复选框带成勾选了，
        #    直接 setChecked(True) 是空操作、不发信号、一帧也不发。
        #    （第一版就栽在这里，自检报「一帧没发」。）
        win.chk_ch[3].blockSignals(True)
        win.chk_ch[3].setChecked(False)
        win.chk_ch[3].blockSignals(False)
        win.worker.sent.clear()
        win.chk_ch[3].setChecked(True)
        _check("20 勾选通道 3 → 启动帧 byte4=01、byte6=03，档位是 3 号自己的",
               len(win.worker.sent) == 1
               and win.worker.sent[-1][4] == _START
               and win.worker.sent[-1][6] == 0x03
               and win.worker.sent[-1][5] == win._gear_by_ch[3],
               win.worker.sent[-1].hex(" ").upper()[:20]
               if win.worker.sent else "一帧没发")
        win.worker.sent.clear()
        win.chk_ch[3].setChecked(False)
        _check("20 取消通道 3 → 停止帧 byte4=00、byte6=03",
               len(win.worker.sent) == 1
               and win.worker.sent[-1][4] == _STOP
               and win.worker.sent[-1][6] == 0x03,
               win.worker.sent[-1].hex(" ").upper()[:20]
               if win.worker.sent else "一帧没发")
        # 采集进行中不许改设备状态 —— 会让这一次的数据前后不一致
        win.worker.sent.clear()
        win.capturing = "B3"
        win.chk_ch[4].setChecked(True)
        _check("20 采集进行中：开关不下发，且复选框弹回原状（不假装生效）",
               not win.worker.sent and not win.chk_ch[4].isChecked()
               and "采集进行中" in win.lbl_banner.text(),
               f"发了 {len(win.worker.sent)} 帧，"
               f"ch4={win.chk_ch[4].isChecked()}")
        win.capturing = None

        path = Path(tempfile.gettempdir()) / "_srs_cal_chan.xlsx"
        try:
            acq.write_workbook(path, win.takes, simulate=True)
            from openpyxl import load_workbook
            wb = load_workbook(path)
            head = [c.value for c in wb["明细"][1]]
            col = head.index("channel")
            _check("20 Excel 明细光强跟随采集通道",
                   all(r[head.index("brightness_gear")].value == 100 for r in wb["明细"].iter_rows(min_row=2)))
            _check("20 「明细」有 channel 列，且每行都填上了",
                   all(r[col].value == 1 for r in wb["明细"].iter_rows(min_row=2)),
                   f"列 {col}，{wb['明细'].max_row - 1} 行")
            _check("20 「汇总」末尾加「通道」列，混采时会显形",
                   wb["汇总"][1][-1].value == "通道")
            meta = {r[0].value: r[1].value for r in wb["元信息"].iter_rows()}
            _check("20 「元信息」记下本次通道与「换通道 G(λ) 不迁移」的警告",
                   "采集通道" in meta and "G(λ) 不迁移" in meta["采集通道"])
            # 加了两列之后，run_calibration 必须照样能读 —— 它按列名取值
            I, codes = load_xlsx(path)
            _check("20 加列不破坏 run_calibration 的读取（它按列名取）",
                   I.shape == (1, WL.size, 2) and tuple(codes) == ("A2",),
                   f"{I.shape}，块 {tuple(codes)}")
        finally:
            if path.exists():
                os.unlink(path)
    finally:
        win.worker = None
        win.close()


def t21_multichannel_pipelines() -> None:
    """21 多通道同时计算：分发隔离 / 各通道独立 / 按通道清屏 / 转发跟着视角走。

    2026-10-29 新增。改造前 online 只算"选中的那个通道"，别的通道的帧在
    处理前就被 `continue` 丢掉；现在每个回传过的通道各建一条流水线一起算。

    这一组判据要守住的是**最容易出错也最看不出来的那件事**：
    两个通道的数据不能互相污染。污染了界面上看不出来 —— 曲线照样平滑，
    只是数字是错的。所以这里用「同时喂两个通道」与「只喂一个通道」
    逐点比对，而不是看曲线像不像。

    ⚠️ 改造当时还做了一次性的**改造前后等价性**验收（不在本自检里，
       因为那需要改造前的代码）：5 份真实归档 × 2 通道 = 10 个组合、
       156 个 TOI 点，`toi/thi/t/td/ta/auc/d_hist/mua` 全部逐点逐位相同。
       数据见 .claude/变更记录/2026-10-29.md。
    """
    print("\n[21] 多通道同时计算")
    import tempfile
    from pathlib import Path

    from PyQt5 import QtWidgets

    from srs_cal.online import CAL_DIR, Calibration, OnlineWindow
    from srs_cal.protocol import Frame

    # 1 号通道用正常信号；2 号故意小一截，这样一旦串台，数值立刻不同。
    NET = {(670.0, 3.0): 113641, (670.0, 4.0): 18108,
           (770.0, 3.0): 343269, (770.0, 4.0): 56690}
    DARK, DT = 1000, 1.5213

    def frames(c0, n, channel=1, scale=None):
        """`scale` 是 {(波长, 距离): 倍数}。

        ⚠️ 造"另一个通道"时要让 **TOI 真的不同**，否则「没串台」这条
           判据形同虚设。两种不够的做法，都是这次自检里试出来的：
             ① 整体乘一个常数：I3/I4 不变 → TOI 一点不变
                （这正是"改档位对 SRS 安全"的原因，见 protocol.build_brightness）；
             ② 只压 4cm 但两个波长一起压：两路 μeff 同向平移，
                μeff 之比变化很小 —— 实测 TOI 只差 0.30 点。
           所以这里只压 **670 的 4cm**：单独改一路的空间斜率，
           μeff 之比才真正变，TOI 差到 5 点以上。
        """
        scale = scale or {}
        out = []
        for cyc in range(c0, c0 + n):
            base = cyc * DT
            for rho in (3.0, 4.0):
                out.append(Frame(wavelength_nm=0.0, distance_cm=rho, adc=DARK,
                                 channel=channel, raw=b"", t_host=base,
                                 cycle_id=cyc))
                for j, wlx in enumerate(hw.WAVELENGTHS_ACTIVE_NM):
                    k = (float(wlx), rho)
                    out.append(Frame(
                        wavelength_nm=float(wlx), distance_cm=rho,
                        adc=int(NET[k] * scale.get(k, 1.0)) + DARK,
                        channel=channel, raw=b"", t_host=base + 0.1 * (j + 1),
                        cycle_id=cyc))
        return out

    CH2_SCALE = {(670.0, 4.0): 0.55}    # 只压 670/4cm → μeff 之比真的变
    N_CYC = 30
    PER_CYC = len(frames(0, 1))     # (1暗 + 在用波长数) × 距离数，别手写

    def interleave(c0, n):
        """两通道按到达顺序交错 —— 与真机帧序一致（实测按波长交错）。"""
        a, b = frames(c0, n, 1), frames(c0, n, 2, CH2_SCALE)
        return [x for pair in zip(a, b) for x in pair]

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def run(feed, view=1):
        tmp = Path(tempfile.mkdtemp(prefix="online_t21_"))
        cal = Calibration.load(CAL_DIR / "标定_v5_探头优化_双波长.json")
        w = OnlineWindow(cal, archive_dir=tmp)
        w.chk_rec.setChecked(False)
        w.archive = None
        if view != 1:
            w.cmb_chan.setCurrentIndex(w.cmb_chan.findData(view))
        w._on_frames(feed)
        return w

    # --- ① 分发隔离：同时喂两个通道，1 号的结果必须与单喂 1 号逐点相同 ----
    solo = run(frames(0, N_CYC, 1))
    both = run(interleave(0, N_CYC))
    s = list(solo.pipes[1].toi_hist)
    b1 = list(both.pipes[1].toi_hist)
    _check("21 同时算两个通道时，1 号的 TOI 与单独算它**逐点相同**",
           len(s) > 0 and s == b1,
           f"单喂 {len(s)} 点 / 同喂 {len(b1)} 点，"
           f"末点 {s[-1]:.6f} vs {b1[-1] if b1 else float('nan'):.6f}")
    _check("21 两条流水线都建起来了，且各自收到自己的帧",
           sorted(both.pipes) == [1, 2]
           and both.pipes[1].n_frames == both.pipes[2].n_frames
           == N_CYC * PER_CYC,
           f"{ {c: p.n_frames for c, p in sorted(both.pipes.items())} }"
           f"，应各 {N_CYC * PER_CYC}")
    t2 = list(both.pipes[2].toi_hist)
    _check("21 2 号通道独立出值，且与 1 号明显不同（没有串台）",
           len(t2) == len(b1) and t2 != b1
           and abs(t2[-1] - b1[-1]) > 5.0,
           f"ch1 {b1[-1]:.4f}　ch2 {t2[-1]:.4f}　差 "
           f"{abs(t2[-1] - b1[-1]):.4f} 点")

    # --- ② 扣暗器各自独立：2 号的暗绝不能扣到 1 号的信号上 ----------------
    _check("21 两通道各有自己的扣暗器与暗窗（共用会把别人的暗扣进来）",
           both.pipes[1]._darksub is not both.pipes[2]._darksub
           and both.pipes[1].dark_win is not both.pipes[2].dark_win
           and both.pipes[1].bl is not both.pipes[2].bl
           and both.pipes[1].quality is not both.pipes[2].quality)

    # --- ③ 转发属性跟着"在看哪个通道"走 ----------------------------------
    _check("21 界面读到的是当前查看通道的历史（默认 1 号）",
           both._view_ch == 1 and list(both.toi_hist) == b1)
    both._view_ch = 2
    _check("21 切换查看通道后，界面读到的换成 2 号的历史",
           list(both.toi_hist) == t2 and both.toi_hist is both.pipes[2].toi_hist)
    both._view_ch = 1

    # --- ④ 时间轴共享：两通道的曲线要能叠在一张图上比 ---------------------
    _check("21 两通道共享时间原点（各自取原点会假造出一个时间差）",
           both.pipes[1].tb is both.pipes[2].tb
           and list(both.pipes[1].t_hist) == list(both.pipes[2].t_hist),
           f"t0={both.tb.t0}")

    # --- ⑤ 按通道清屏：档位是按通道生效的，清屏也该按通道 -----------------
    both._reset(channels=[2])
    _check("21 只清 2 号：它清空了，1 号的历史纹丝不动",
           len(both.pipes[2].toi_hist) == 0
           and list(both.pipes[1].toi_hist) == b1,
           f"ch1 {len(both.pipes[1].toi_hist)} 点　ch2 "
           f"{len(both.pipes[2].toi_hist)} 点")
    both._reset()
    _check("21 不带参数的清屏清掉全部通道（工具栏「清屏」的语义）",
           all(len(p.toi_hist) == 0 for p in both.pipes.values())
           and not both.events)

    # --- ⑥ 协议范围外的通道号不建流水线 ----------------------------------
    odd = run(frames(0, 2, 1) + frames(0, 2, 9))      # 9 超出 CHANNEL_MAX
    _check("21 通道号超出 1~4 的帧不建流水线（那是帧本身有问题）",
           sorted(odd.pipes) == [1], f"{sorted(odd.pipes)}")

    # --- ⑦ 来回切换查看通道，两边的曲线都不能被清掉 ----------------------
    # 用户 2026-10-29 报的那个问题：在 1 号等曲线画满 → 点开 2 号看 → 切回
    # 1 号，结果两边都重新开始攒。根因是「查看」下拉当时还会走下发那条路，
    # 而下发末尾要清屏。这一条就是钉住它。
    sw = run(interleave(0, N_CYC))
    n1_before = len(sw.pipes[1].toi_hist)
    n2_before = len(sw.pipes[2].toi_hist)
    sw.worker = type("W", (), {"send": lambda self, b: None,
                               "stop": lambda self: None})()
    seen_sent: list = []
    sw.worker.send = lambda b: seen_sent.append(bytes(b))
    sw.cmb_chan.setCurrentIndex(sw.cmb_chan.findData(2))   # 去看 2 号
    sw.cmb_chan.setCurrentIndex(sw.cmb_chan.findData(1))   # 再看回 1 号
    _check("21 来回切换查看通道：两边的曲线都还在（不重新攒窗口）",
           len(sw.pipes[1].toi_hist) == n1_before > 0
           and len(sw.pipes[2].toi_hist) == n2_before > 0,
           f"ch1 {n1_before}→{len(sw.pipes[1].toi_hist)}　"
           f"ch2 {n2_before}→{len(sw.pipes[2].toi_hist)}")
    _check("21 切换查看通道不下发任何指令（它只决定画谁）",
           not seen_sent, f"发了 {len(seen_sent)} 帧")
    _check("21 切回来后界面读到的仍是 1 号的历史",
           sw._view_ch == 1 and sw.c_toi is sw.c_toi_ch[1]
           and len(sw.toi_hist) == n1_before)

    # --- ⑦b 切到「还没出值」的通道：读数必须抹掉，别的通道的曲线必须还在 ---
    # 2026-10-30 用户实测发现的两个连锁问题：
    #   ① `_refresh` 在 `last_res is None` 时早退，而早退之前不抹读数 ——
    #      于是大数字和八个格子**留着上一个通道的值**，同时曲线区写着
    #      「攒第一个平均窗 6/20」。一边说在攒、一边给着读数，看的人只会
    #      信那个数字。改造前换通道会 _reset() 顺带抹掉，改成纯视角切换后没人抹了。
    #   ② `_refresh_wait` 为了放进度文字，把 x 轴按成「0~需要的周期数」。
    #      单通道时代图上本来就只有一条，怎么摆都行；现在 TOI 是叠图，
    #      这一摆就把别的通道那条（实测在 29~117 s）整个推出视野。
    sw2 = run(interleave(0, N_CYC))
    sw2._refresh()
    n1 = len(sw2.pipes[1].toi_hist)
    x_before, _ = sw2.c_toi_ch[1].getData()
    _check("21 前提：ch1 已出值，叠图上看得见它",
           n1 > 0 and x_before is not None and len(x_before) == n1,
           f"ch1 {n1} 点，叠图可见 "
           f"{0 if x_before is None else len(x_before)} 点")
    # 给 ch3 喂几个周期 —— 不够 need，攒不满，出不了值
    sw2._on_frames(frames(0, 3, 3))
    sw2.cmb_chan.setCurrentIndex(sw2.cmb_chan.findData(3))
    sw2._refresh()
    _check("21 切到还没出值的通道：该通道有帧但没结果",
           sw2.pipes[3].n_frames > 0 and sw2.pipes[3].last_res is None
           and len(sw2.pipes[3].toi_hist) == 0,
           f"ch3 {sw2.pipes[3].n_frames} 帧，TOI {len(sw2.pipes[3].toi_hist)} 点")
    cells = [v.text() for v in sw2.cells.values()]
    _check("21 大数字与八个格子全抹成「—」（不留上一个通道的值）",
           sw2.lbl_toi.text() == "—"
           and all(v in ("—", "") for v in cells),
           f"大数字 {sw2.lbl_toi.text()!r}，"
           f"非空格子 {[v for v in cells if v not in ('—', '')][:3]}")
    _check("21 曲线区同时在说「在攒」（两处口径不能打架）",
           sw2.txt_toi.isVisible()
           and "攒第一个平均窗" in sw2.txt_toi.toPlainText())
    x_after, _ = sw2.c_toi_ch[1].getData()
    _check("21 ch1 的曲线仍留在叠图上，没被进度条的坐标轴挤出视野",
           x_after is not None and len(x_after) == n1,
           f"切之前可见 {len(x_before)} 点，切之后 "
           f"{0 if x_after is None else len(x_after)} 点")
    sw2.cmb_chan.setCurrentIndex(sw2.cmb_chan.findData(1))
    sw2._refresh()
    _check("21 切回 ch1：读数恢复，不用重新攒",
           sw2.lbl_toi.text() != "—" and len(sw2.pipes[1].toi_hist) == n1,
           f"大数字 {sw2.lbl_toi.text()}，ch1 仍 {len(sw2.pipes[1].toi_hist)} 点")

    # --- ⑧ 停一个通道：历史留着、画一道断口，而不是清掉 ------------------
    # ⚠️ 起始状态要显式摆正：构造时只有 1 号的复选框是勾上的，
    #    直接 setChecked(False) 是空操作、不发信号、什么都不会发生。
    sw.chk_ch[2].blockSignals(True)
    sw.chk_ch[2].setChecked(True)
    sw.chk_ch[2].blockSignals(False)
    seen_sent.clear()
    sw.chk_ch[2].setChecked(False)
    p2 = sw.pipes[2]
    _check("21 停掉 2 号：历史保留并插入断口（清掉等于把停它的理由也扔了）",
           len(p2.toi_hist) == n2_before + 1
           and np.isnan(p2.toi_hist[-1])
           and p2.t_hist[-1] == p2.t_hist[-2],
           f"{n2_before} → {len(p2.toi_hist)} 点，"
           f"末点 {'NaN' if np.isnan(p2.toi_hist[-1]) else p2.toi_hist[-1]}")
    sw.chk_ch[2].setChecked(True)
    _check("21 再开回来不重复插断口（连插几道会在图上留一串空洞）",
           len(p2.toi_hist) == n2_before + 1)
    # 而**改档位**仍然要清屏 —— 光强变了，旧曲线不是同一条件下的
    sw.spn_bright.setValue(123)
    sw._send_brightness()
    _check("21 改当前通道的档位仍然清屏（光强变了，旧曲线不可比）",
           len(sw.pipes[1].toi_hist) == 0
           and len(sw.pipes[2].toi_hist) == n2_before + 1,
           f"ch1 {len(sw.pipes[1].toi_hist)} 点（应 0）　"
           f"ch2 {len(sw.pipes[2].toi_hist)} 点（应不动）")

    # --- ⑨ 「清屏」按钮：clicked 会多塞一个 False 实参 -------------------
    # _reset 加了 `channels` 形参之后，直连 clicked 会收到 channels=False，
    # `for c in False` 当场抛 TypeError。这一条盯的就是那个坑。
    w2 = run(frames(0, 30, 1))
    try:
        w2.btn_reset.click()
        ok, why = len(w2.pipes[1].toi_hist) == 0, ""
    except TypeError as e:
        ok, why = False, f"{type(e).__name__}: {e}"
    _check("21 「清屏」按钮点下去不报错且真清掉（clicked 会多传一个 False）",
           ok, why)

    # --- ⑩ 每通道独立开关：发出去的字节必须是对的那一个 -------------------
    from srs_cal.protocol import CMD_START, CMD_STOP, FRAME_LEN
    sent: list[bytes] = []
    w3 = run(frames(0, 2, 1))
    w3.worker = type("W", (), {"send": lambda self, b: sent.append(bytes(b)),
                               "stop": lambda self: None})()
    _check("21 四个通道各有一个开关复选框，1 号初始勾上（上电默认在发它）",
           sorted(w3.chk_ch) == [1, 2, 3, 4]
           and w3.chk_ch[1].isChecked()
           and not any(w3.chk_ch[c].isChecked() for c in (2, 3, 4)),
           f"{ {c: w3.chk_ch[c].isChecked() for c in sorted(w3.chk_ch)} }")

    sent.clear()
    w3.spn_bright.setValue(200)          # 1 号通道的档位
    w3._send_brightness()
    w3.cmb_chan.setCurrentIndex(w3.cmb_chan.findData(2))
    w3.spn_bright.setValue(90)           # 2 号通道的档位
    w3._send_brightness()
    _check("21 档位按通道各记一份（切回去不会把别人的档位发给它）",
           w3._gear_by_ch[1] == 200 and w3._gear_by_ch[2] == 90,
           f"{ {c: w3._gear_by_ch[c] for c in (1, 2)} }")
    w3.cmb_chan.setCurrentIndex(w3.cmb_chan.findData(1))
    _check("21 切回 1 号，档位框显示的是 1 号自己的 200（不是 2 号的 90）",
           w3.spn_bright.value() == 200, f"{w3.spn_bright.value()}")

    sent.clear()
    w3.chk_ch[3].setChecked(True)        # 开 3 号
    _check("21 勾选通道 3 → 启动帧 byte4=01、byte6=03，档位是 3 号自己的",
           len(sent) == 1 and len(sent[-1]) == FRAME_LEN
           and sent[-1][3] == 0x01 and sent[-1][4] == CMD_START
           and sent[-1][6] == 0x03
           and sent[-1][5] == w3._gear_by_ch[3],
           " ".join(f"{b:02X}" for b in sent[-1][:7]) if sent else "一帧没发")
    sent.clear()
    w3.chk_ch[3].setChecked(False)       # 关 3 号
    _check("21 取消通道 3 → 停止帧 byte4=00、byte6=03（不被重造成启动帧）",
           len(sent) == 1 and sent[-1][4] == CMD_STOP and sent[-1][6] == 0x03,
           " ".join(f"{b:02X}" for b in sent[-1][:7]) if sent else "一帧没发")
    sent.clear()
    w3.chk_ch[2].setChecked(False)
    _check("21 关 2 号发的是 2 号的停止帧 —— 不是硬编码的「关闭通道一」",
           len(sent) == 1 and sent[-1][4] == CMD_STOP and sent[-1][6] == 0x02,
           " ".join(f"{b:02X}" for b in sent[-1][:7]) if sent else "一帧没发")
    # 固定帧按钮与复选框不能分叉
    sent.clear()
    w3._on_cmd_start_ch2()
    _check("21 「启动通道2」把 2 号的复选框也勾上（界面不与发出的字节分叉）",
           w3.chk_ch[2].isChecked() and sent and sent[-1][4] == CMD_START
           and sent[-1][6] == 0x02)
    sent.clear()
    w3._on_cmd_stop_ch1()
    _check("21 「关闭通道一」把 1 号的复选框取消",
           not w3.chk_ch[1].isChecked() and sent
           and sent[-1][4] == CMD_STOP and sent[-1][6] == 0x01)

    # --- ⑪ TOI 叠图：每通道一条曲线，各画自己的点 ------------------------
    _check("21 TOI 图有 4 条通道曲线，各自颜色不同",
           sorted(both.c_toi_ch) == [1, 2, 3, 4]
           and len({both.c_toi_ch[c].opts["pen"].color().name()
                    for c in (1, 2, 3, 4)}) == 4)
    both2 = run(interleave(0, N_CYC))
    both2._refresh()
    x1, y1 = both2.c_toi_ch[1].getData()
    x2, y2 = both2.c_toi_ch[2].getData()
    x3, _ = both2.c_toi_ch[3].getData()
    _check("21 叠图上 1 号与 2 号各画出自己的曲线，没数据的通道是空的",
           x1 is not None and len(x1) > 0 and len(x2) == len(x1)
           and not np.array_equal(y1, y2)
           and (x3 is None or len(x3) == 0),
           f"ch1 {len(x1)} 点　ch2 {len(x2)} 点　"
           f"ch3 {0 if x3 is None else len(x3)} 点")
    _check("21 c_toi 跟着「查看」下拉走（既有代码按这个名字读）",
           both2.c_toi is both2.c_toi_ch[1]
           and (both2.cmb_chan.setCurrentIndex(
               both2.cmb_chan.findData(2)) or True)
           and both2.c_toi is both2.c_toi_ch[2])

    both2._on_frames(interleave(N_CYC, 25))
    both2._refresh()
    _check("21 主页按通道显示不同 TOI 和各自的相对量、AUC",
           both2.cards[1].toi.text() != both2.cards[2].toi.text()
           and all(card.toi.text() == f"{both2.pipes[ch].last_res.toi:.1f}"
                   and card.metrics["hbo"].text() == f"{both2.pipes[ch].last_res.c_hbo * 1e6:.1f}"
                   and card.metrics["thi"].text() != "—"
                   and all(len(line.getData()[0]) > 0 for line in both2.trends[ch].values())
                   for ch, card in both2.cards.items()))
    both2._reset(channels=[2])
    both2._refresh()
    _check("21 重置 CH2 不清空 CH1 读数、时间轴和派生量",
           both2.cards[2].progress.value() == 0 and both2.cards[2].toi.text() == "—"
           and both2.cards[1].toi.text() != "—" and not both2.txt_toi.isVisible()
           and len(both2.trends[1]["d_toi"].getData()[0]) > 0
           and both2.trends[2]["d_toi"].getData()[0] is None)

    for w in (solo, both, both2, odd, sw, sw2, w2, w3):
        w.worker = None
        w.close()


def t22_decoder_standalone() -> None:
    """22 解码链可独立交付：不拖界面库、不依赖 pandas、常数表在代码里。

    2026-10-30 新增，为交付安卓端做的解耦。盯三件事：

    ① **导入路径上不许出现界面库**。改之前 `import fnirs_pipeline.srs` 会顺着
       `__init__.py → capture.py → online_android/__init__.py → live_plotter.py`
       把 pyqtgraph/PyQt5 拖进来 —— 而 srs.py 是纯算术的反演核心。
       安卓上没有、也不该有 PyQt。
    ② **消光系数表不许再靠那个 CSV**。`.gitignore` 的 `*.csv` 把
       `tables/wray.csv` 排除在版本控制外了，整张「TOI 计算依赖的物理常数表」
       只存在于原作者那台机器上 —— 把仓库导出到别处当场 FileNotFoundError。
       现在读代码内的 `tables/wray.py`，而本用例拿 CSV 把它逐位核一遍。
    ③ **数值一个没动**。解耦只许换读法，不许改数。

    ⚠️ 这个用例在**子进程**里跑。父进程早就 import 过 PyQt5 了（t19~t21 都要
       界面），在同一个进程里拦截毫无意义 —— 模块已经在 sys.modules 里。
    """
    print("\n[22] 解码链可独立交付（无界面库 / 无 pandas）")
    import json
    import subprocess

    import numpy as np

    from fnirs_pipeline.mbll_core import hemoglobin_extinctions
    from fnirs_pipeline.mbll_core import read_extinction_csv

    here = Path(__file__).resolve().parents[1]      # software/
    # 子进程里：封死界面库与 pandas，再把整条解码链导一遍并跑一段真实归档
    probe = r'''
import sys, json
BLOCK = ("PyQt5", "pyqtgraph", "matplotlib", "tkinter", "pandas")
class _Block:
    def find_module(self, name, path=None):
        return self if name.split(".")[0] in BLOCK else None
    def load_module(self, name):
        raise ImportError("blocked:" + name)
sys.meta_path.insert(0, _Block())
out = {}
try:
    import numpy as np
    from srs_cal.protocol import FrameStream
    from srs_cal.darksub import DarkSubtractor
    from srs_cal.robust import aggregate
    from srs_cal.quality import QualityMonitor
    from srs_cal.chpipe import ChannelPipeline, TimeBase
    from srs_cal import hardware as hw
    from fnirs_pipeline.srs import compute_toi, BaselineManager
    out["import_ok"] = True
    out["third"] = sorted(m for m in
                          ("numpy", "scipy", "pandas", "PyQt5", "pyqtgraph",
                           "matplotlib", "serial", "openpyxl")
                          if m in sys.modules)
    E = __import__("fnirs_pipeline.mbll_core", fromlist=["x"]
                   ).hemoglobin_extinctions([670.0, 770.0])
    out["ext"] = E.tolist()
    geom = hw.geometry(gain_correction=np.array([-0.1, -0.1]), k=1.0, b=0.0,
                       wavelengths_nm=hw.WAVELENGTHS_ACTIVE_NM)
    p = ChannelPipeline(1, geom, wl=hw.WAVELENGTHS_ACTIVE_NM, rho=hw.RHO_CM,
                        need=2, kb_calibrated=False, timebase=TimeBase())
    out["pipeline_ok"] = True
except Exception as e:
    out["import_ok"] = out.get("import_ok", False)
    out["err"] = f"{type(e).__name__}: {e}"
print("@@" + json.dumps(out))
'''
    r = subprocess.run([sys.executable, "-c", probe], cwd=str(here),
                       capture_output=True, text=True, timeout=180)
    line = next((ln for ln in r.stdout.splitlines() if ln.startswith("@@")),
                None)
    got = json.loads(line[2:]) if line else {"err": (r.stderr or "")[-180:]}
    _check("22 封死 PyQt5/pyqtgraph/matplotlib/pandas 后，整条解码链仍能导入",
           got.get("import_ok") and got.get("pipeline_ok"),
           got.get("err", "")[:110] or "ok")
    _check("22 解码链拉进来的第三方包只有 numpy",
           got.get("third") == ["numpy"], f"{got.get('third')}")

    # --- 常数表：代码内的 vs CSV，必须逐位相同 --------------------------
    from fnirs_pipeline.tables import wray as _wray
    tab = np.asarray(_wray.TABLE, dtype=float)
    try:
        csv_tab = read_extinction_csv("wray")
        _check("22 代码内的消光系数表与 CSV 逐位相同（手改 .py 会被抓出来）",
               tab.shape == csv_tab.shape and np.array_equal(tab, csv_tab),
               f"{tab.shape[0]} 行 vs {csv_tab.shape[0]} 行")
    except FileNotFoundError:
        # CSV 不在也不该让解码链失效 —— 那正是把表搬进代码的理由
        _check("22 CSV 不在时解码链照常工作（表已在代码里）",
               tab.shape[0] > 100, f"代码内 {tab.shape[0]} 行")

    # --- 数值一个没动 ---------------------------------------------------
    # 这四个数是交付安卓时唯一要带的消光系数（当前两波长配置）
    E = hemoglobin_extinctions([670.0, 770.0])
    _check("22 670/770 的四个消光系数与解耦前完全一致",
           E.shape == (2, 2)
           and [round(float(x), 6) for x in E.ravel()]
           == [427.0, 3043.0, 701.0, 1425.0],
           f"HbO {E[0,0]:.1f}/{E[1,0]:.1f}　HbR {E[0,1]:.1f}/{E[1,1]:.1f}")
    if got.get("ext"):
        _check("22 子进程（无 pandas）算出的消光系数与主进程相同",
               np.array_equal(np.asarray(got["ext"], float), E))

    # --- 惰性 __init__ 没有破坏既有调用方 --------------------------------
    import fnirs_pipeline as _fp
    _check("22 `from fnirs_pipeline import X` 老写法仍可用（PEP 562 惰性）",
           callable(getattr(_fp, "run_pipeline", None))
           and callable(getattr(_fp, "prepare_interleaved_dataframe", None)))
    try:
        _fp.不存在的名字                                   # noqa: B018
        ok_attr = False
    except AttributeError:
        ok_attr = True
    _check("22 取不存在的属性仍报 AttributeError（不是静默返回 None）",
           ok_attr)


def t23_android_bundle() -> None:
    """23 安卓交付包：生成、独立可跑、与 PC 逐点一致、防分叉。

    2026-10-30 新增。交付形态是 Chaquopy 跑 Python，Java 调
    `dispatch_message(json) -> json`。这一组判据守四件事：

    ① **标定常数没被手改。** `calibration_const.py` 由 JSON 生成，
       两边逐值核对。六个数（G(λ)×2、k、b、波长、距离）改错一个，
       出的 TOI 全错而且不报错。
    ② **交付包是生成的，不是拷贝的。** 这个项目被拷贝分叉害过三次 ——
       三份 config.py 连 0x01 代表哪个波长都不一样。BUNDLE.json 记
       每个文件的 SHA-256，手改当场抓出来。
    ③ **包能在没有界面库的解释器里独立跑完整条链。** 安卓上没有 PyQt。
       在**子进程**里封死 PyQt5/pyqtgraph/matplotlib/pandas/scipy
       （同进程拦没用，父进程早就 import 过了）。
    ④ **与 PC 端逐点一致。** 同一段真机归档，走 `dispatch_message`
       这条安卓路径出的 TOI，必须与直接喂 `ChannelPipeline` 的 PC 路径
       **逐点逐位相同**。
    """
    print("\n[23] 安卓交付包")
    import base64
    import json
    import subprocess
    import tempfile
    from pathlib import Path

    import numpy as np

    here = Path(__file__).resolve().parents[1]          # software/

    # --- ① 标定常数 vs JSON ---------------------------------------------
    from srs_cal import calibration_const as CC
    cal_json = json.loads(
        (here / "srs_cal" / "标定参数" / CC.SOURCE_JSON)
        .read_text(encoding="utf-8"))
    same = (CC.GAIN_CORRECTION == cal_json["gain_correction"]
            and CC.K == cal_json["k"] and CC.B == cal_json["b"]
            and CC.WAVELENGTHS_NM == cal_json["wavelengths_nm"]
            and CC.RHO_CM == cal_json["rho_cm"]
            and CC.VERSION == cal_json["version"])
    _check("23 代码内的标定常数与 JSON 逐值相同（手改 .py 会被抓出来）",
           same, f"{CC.VERSION}　G={CC.GAIN_CORRECTION}　k={CC.K} b={CC.B}")
    _check("23 k=1/b=0 时 CALIBRATED 为假（TOI 是趋势量不是绝对血氧值）",
           CC.CALIBRATED is (not (CC.K == 1.0 and CC.B == 0.0)),
           f"calibrated={CC.CALIBRATED}")
    # G(λ) 是单台器件的装配属性，不跨机器转移。所以「这份 G 属于哪台机器」
    # 必须和 G 本身同源，不能一个来自 JSON、一个来自谁的记忆。
    # 现在 JSON 里没有 "unit"，CAL_UNIT 应当忠实地是 None —— 让缺口显形，
    # 而不是悄悄缺席。补了 "unit" 之后这条断言会自动跟着变。
    _check("23 CAL_UNIT 与 JSON 的 \"unit\" 同源（G 属于哪台机器可回查）",
           CC.CAL_UNIT == cal_json.get("unit"),
           f"CAL_UNIT={CC.CAL_UNIT!r}　JSON unit={cal_json.get('unit')!r}"
           + ("　← JSON 未记录探头编号，量产前必须补"
              if CC.CAL_UNIT is None else ""))

    # --- ② 生成交付包并校验 ----------------------------------------------
    from tools import build_android_bundle as BB

    out = Path(tempfile.mkdtemp(prefix="bundle_")) / "android_python"
    BB.build(out)
    bad = BB.verify(out)
    _check("23 交付包生成后与仓库源文件逐位一致", not bad,
           "；".join(bad[:2]) if bad else f"{len(BB.FILES)} 个文件")
    man = json.loads((out / "BUNDLE.json").read_text(encoding="utf-8"))
    _check("23 BUNDLE.json 记下来源 commit 与每个文件的 SHA-256"
           "（现场能回答「手机上这份是哪一版」）",
           "source_commit" in man and len(man["files"]) == len(BB.FILES)
           and all(len(v["sha256"]) == 64 for v in man["files"].values()),
           f"commit {man.get('source_commit','')[:12] or '（非 git）'}")
    # 手改一个字节，必须被抓出来
    victim = out / "srs_cal" / "calibration_const.py"
    victim.write_text(victim.read_text(encoding="utf-8") + "\n# 手改\n",
                      encoding="utf-8")
    _check("23 包内文件被手改后校验必须失败（防分叉的那道闸）",
           bool(BB.verify(out)),
           "；".join(BB.verify(out))[:60])
    BB.build(out)                                        # 复原

    # --- ③④ 子进程里跑交付包，并与 PC 路径逐点比 --------------------------
    from srs_cal.archive import list_archives, read_header
    from srs_cal.protocol import SAMPLES_PER_SLOT

    # 安卓入口尚未接收可调档长。旧归档未记录档长时沿用协议默认值。
    def matches_slot_frames(path):
        header = read_header(path)
        slots = header.get("slot_frames_by_channel") or {}
        return (header.get("slot_frames", SAMPLES_PER_SLOT) == SAMPLES_PER_SLOT
                and all(n == SAMPLES_PER_SLOT for n in slots.values()))

    arcs = [p for p in list_archives() if p.stat().st_size > 20000]
    if not arcs:
        _check("23 （跳过端到端：没有可用的真机归档）", True)
        return
    arc = next((p for p in sorted(arcs, key=lambda p: p.stat().st_size, reverse=True)
                if matches_slot_frames(p)), None)
    if arc is None:
        _check(f"23 找不到匹配安卓默认档长（{SAMPLES_PER_SLOT} 帧）的真机归档", False)
        return
    print(f"      安卓默认每档 {SAMPLES_PER_SLOT} 帧，本次对照使用 {arc.name}")

    probe = r'''
import sys, json, base64
BLOCK = ("PyQt5", "pyqtgraph", "matplotlib", "tkinter", "pandas", "scipy")
class _B:
    def find_module(self, n, p=None):
        return self if n.split(".")[0] in BLOCK else None
    def load_module(self, n):
        raise ImportError("blocked:" + n)
sys.meta_path.insert(0, _B())
bundle, arc = sys.argv[1], sys.argv[2]
sys.path.insert(0, bundle)
out = {}
try:
    import android_embedded_decode as A
    # 读归档：只用标准库，不碰仓库代码（交付包里本来就没有 archive.py）
    with open(arc, "rb") as fh:
        header = json.loads(fh.readline())
        blob = fh.read()
    A._SERVICE = A.EmbeddedDecodeService(wire_format=header.get("wire_format", "legacy"))
    REC, FRM = 8 + 26, 26
    recs = [(blob[i:i+8], blob[i+8:i+REC])
            for i in range(0, len(blob) - REC + 1, REC)]
    import struct
    def call(m):
        return json.loads(A.dispatch_message(json.dumps(m)))
    call({"ver":1,"type":"hello","seq":1,"ts_ms":0,"body":{}})
    toi = {}
    seq = 1
    for t8, raw in recs:                      # 每次一帧 —— 与 PC 逐帧对齐
        seq += 1
        t_rel = struct.unpack_from("<d", t8, 0)[0]
        r = call({"ver":1,"type":"serial_data","seq":seq,"ts_ms":0,
                  "body":{"payload_b64": base64.b64encode(raw).decode(),
                          "byte_len": len(raw),
                          "t_host_ms": t_rel * 1000.0}})
        for m in r:
            if m["type"] == "live_analysis_batch":
                b = m["body"]
                toi.setdefault(b["channel"], []).append(b["rso2"][0])
    out["toi"] = {str(k): v for k, v in toi.items()}
    out["third"] = sorted(m for m in ("numpy","scipy","pandas","PyQt5",
                                      "pyqtgraph","matplotlib")
                          if m in sys.modules)
    out["ok"] = True
except Exception as e:
    out["ok"] = False
    out["err"] = f"{type(e).__name__}: {e}"
print("@@" + json.dumps(out))
'''
    r = subprocess.run([sys.executable, "-c", probe, str(out), str(arc)],
                       capture_output=True, text=True, timeout=300)
    line = next((x for x in r.stdout.splitlines() if x.startswith("@@")), None)
    got = json.loads(line[2:]) if line else {
        "ok": False, "err": (r.stderr or "")[-200:]}
    _check("23 交付包在封死界面库的子进程里跑通整条安卓路径",
           got.get("ok"), got.get("err", "")[:110] or "ok")
    _check("23 交付包实际加载的第三方包只有 numpy",
           got.get("third") == ["numpy"], f"{got.get('third')}")

    # PC 路径：同一份归档直接喂 ChannelPipeline
    if got.get("ok"):
        from srs_cal import hardware as hw
        from srs_cal.archive import read_records
        from srs_cal.chpipe import ChannelPipeline, TimeBase
        from srs_cal.protocol import FrameStream
        geom = hw.geometry(
            gain_correction=np.asarray(CC.GAIN_CORRECTION, float),
            k=CC.K, b=CC.B, wavelengths_nm=np.asarray(CC.WAVELENGTHS_NM,
                                                      float))
        tb = TimeBase()
        pipes: dict = {}
        ref: dict = {}
        t0 = float(read_header(arc).get("t0_perf", 0.0))
        st = FrameStream(wire_format=read_header(arc).get("wire_format", "legacy"))
        for t_rel, raw in read_records(arc):
            # ⚠️ 必须走与安卓路径**同样的毫秒量化**再比。
            #    接口里时刻是按毫秒传的（Java 给 t_host_ms），
            #    `t*1000/1000` 不是恒等变换 —— 实测它让 TOI 差 5.8e-9。
            #    那是浮点量化，不是逻辑差异；不在这里对齐，
            #    「逐位相同」这条判据就永远过不去，而且会把人引去查算法。
            t_q = (t_rel * 1000.0) / 1000.0
            for f in st.feed(raw, t_host=t_q):        # 与子进程同一时间轴
                c = int(f.channel)
                p = pipes.get(c)
                if p is None:
                    p = pipes[c] = ChannelPipeline(
                        c, geom, wl=np.asarray(CC.WAVELENGTHS_NM, float),
                        rho=np.asarray(CC.RHO_CM, float), need=20,
                        kb_calibrated=CC.CALIBRATED, timebase=tb)
                before = p.last_res
                p.feed(f, 20)
                if p.last_res is not None and p.last_res is not before:
                    ref.setdefault(c, []).append(float(p.last_res.toi))
        del t0
        a_side = {int(k): v for k, v in got["toi"].items()}
        same_all, why = True, ""
        for c in sorted(set(a_side) | set(ref)):
            x = np.asarray(ref.get(c, []), float)
            y = np.asarray([np.nan if v is None else v
                            for v in a_side.get(c, [])], float)
            if x.shape != y.shape:
                same_all, why = False, f"ch{c} 点数 {x.size} vs {y.size}"
                break
            if not (np.array_equal(np.isnan(x), np.isnan(y))
                    and (x.size == 0
                         or np.max(np.abs(np.nan_to_num(x)
                                          - np.nan_to_num(y))) == 0.0)):
                same_all, why = False, f"ch{c} 数值不同"
                break
        n_pts = sum(len(v) for v in ref.values())
        _check("23 安卓路径与 PC 路径的 TOI **逐点逐位相同**",
               same_all and n_pts > 0,
               why or f"{arc.name}　{len(ref)} 个通道共 {n_pts} 点")

    # --- ⑤ 包体字段 ↔ 接入文档，必须对得上 ------------------------------
    # 2026-10-30：写文档时发现 README 引用了 auc_min，而 `_body_of` 里
    # 根本没有这个字段 —— ΔHbO/ΔHbR/ΔTOI 和 AUC 整组都漏了。
    # 靠人眼读两份文件才发现，不该靠人眼。这一条把它钉住。
    from android import android_embedded_decode as AED
    from srs_cal.decoder import Point

    probe_pt = Point(channel=1, t=1.0, n_cycles=20, rso2=84.0, hbo=11.0,
                     hbr=2.0, thb=13.0, thi=13.0, mua=(0.1, 0.1))
    body = AED._body_of(probe_pt)
    readme = (here / "android" / "README_安卓接入.md").read_text(
        encoding="utf-8")
    # 文档里用反引号标出来的字段名
    import re
    doc_fields = set(re.findall(r"`([a-z][a-z0-9_]{2,})`", readme))
    MUST = {"channel", "times", "rso2", "hbo", "hbr", "thi",
            "delta_hbo", "delta_hbr", "delta_thb", "thi_ratio", "delta_thi",
            "delta_rso2", "delta_rso2_rel", "auc_min", "auc_below_s",
            "baseline_ready", "baseline_rso2_pct", "replace_full_series",
            "unit", "n_cycles", "calibrated", "cal_channel", "flags"}
    missing = sorted(MUST - set(body))
    _check("23 包体含全部应有字段（ΔHbO/ΔHbR/ΔTOI/AUC 曾整组漏发）",
           not missing, f"缺 {missing}" if missing else f"{len(body)} 个字段")
    undoc = sorted(k for k in body if k not in doc_fields and k != "ok")
    _check("23 包体里的每个字段文档里都写了（不留没人知道的字段）",
           not undoc, f"文档没提 {undoc}" if undoc else "全部有记载")
    nulls = [k for k, v in body.items()
             if isinstance(v, list) and v and v[0] is None]
    _check("23 没有基线时派生量是 null 而不是 0（当 0 画会出一条假零线）",
           all(body[k][0] is None for k in
               ("delta_hbo", "delta_hbr", "delta_rso2"))
           and body["auc_min"] is None,
           f"{len(nulls)} 个序列为 null：{nulls[:4]}")

    # flags 不许重复：quality 已把 compute_toi 的物理判据转达进 last_qflags，
    # 再拼一次 res.flags 会让同一条告警在包里出现两遍（实测「tHb 越界」×2）。
    from srs_cal.decoder import _dedup
    _check("23 flags 保序去重（同一条告警出现两遍，看的人会以为出了两次）",
           _dedup(["a", "b", "a", "c", "b"]) == ["a", "b", "c"])
    with_dup = Point(channel=1, t=1.0, n_cycles=20, rso2=84.0, hbo=11.0,
                     hbr=2.0, thb=13.0, thi=13.0, mua=(0.1, 0.1),
                     flags=_dedup(["tHb 越界", "tHb 越界", "最远探测器计数不足"]))
    _check("23 组包时 flags 已经是去重过的",
           AED._body_of(with_dup)["flags"] == ["tHb 越界", "最远探测器计数不足"],
           f"{AED._body_of(with_dup)['flags']}")


def t24_paired_protocol() -> None:
    """旧版合并档码协议，每物理帧两探测器，每档100帧，6档/通道。"""
    import tempfile
    from dataclasses import replace
    from srs_cal.protocol import (FrameStream, parse_paired_frame, build_paired_frame,
                                  build_cmd, frames_per_cycle, DEFAULT_BAUD)
    from srs_cal.robust import BURST_METHOD, BurstAggregator
    from srs_cal.archive import RawArchive, read_header, read_records, replay
    from srs_cal.decoder import Decoder
    print("\n[24] 460800 baud / 250Hz / 双探测器同帧协议")
    raw = bytes.fromhex("55 AA 1A 02 03 00 7F FF FF 00 7F FF FF " + "00 " * 12 + "19")
    pair = parse_paired_frame(raw)
    _check("24 截图原始帧直接解析，校验19；先远4cm后近3cm",
           pair is not None and [(f.channel, f.wavelength_nm, f.distance_cm, f.adc)
                                 for f in pair] == [(1, 810.0, 4.0, 8388607),
                                                   (1, 810.0, 3.0, 8388607)])
    wavelengths = (0.0, 670.0, 770.0, 810.0, 850.0, 950.0)
    mapped = []
    for ch in range(1, 5):
        for slot, wl in enumerate(wavelengths):
            b = build_paired_frame(wl, -123456, 765432, ch)
            p = parse_paired_frame(b)
            mapped.append(b[4] == 6 * (ch - 1) + slot and p[0].channel == ch
                          and p[0].wavelength_nm == wl and p[0].adc == -123456
                          and p[1].adc == 765432)
    _check("24 全部24个档码与有符号负值往返", all(mapped))
    st = FrameStream(wire_format="paired")
    corrupt = bytearray(raw); corrupt[-1] ^= 1
    got = st.feed(b"noise" + bytes(corrupt) + raw[:1], t_host=1.0)
    got += st.feed(raw[1:17], t_host=1.1)
    got += st.feed(raw[17:] + raw, t_host=1.2)
    _check("24 半包粘包/垃圾/坏校验后恢复，统计按物理帧",
           len(got) == 4 and st.n_frames == 2 and st.n_bad_checksum == 1
           and got[0].t_host == got[1].t_host)
    invalid = bytearray(raw); invalid[4] = 24
    invalid[-1] = sum(invalid[2:25]) & 255
    _check("24 超出四通道的档码拒绝", parse_paired_frame(invalid) is None)
    _check("24 波特率及物理帧周期口径",
           DEFAULT_BAUD == 460800 and frames_per_cycle(1, "paired") == 600
           and frames_per_cycle(4, "paired") == 2400)
    _check("24 下行启停/档位/通道字节保持不变",
           build_cmd(True, 100, 2).hex().upper()
           == "55AA1A0101640264" + "00" * 17 + "E6")

    # 恒定光强，逐包给真实4ms间隔。暗和亮可具有不同符号。
    net = {670.0: (6000, 60000), 770.0: (14000, 90000)}
    records = []
    for cycle in range(6):
        for wl in wavelengths:
            far, near = (0, 0) if wl == 0 else net.get(wl, (10000, 70000))
            b = build_paired_frame(wl, far + 300, near - 500)
            for i in range(100):
                records.append((len(records) / 250.0, b))
    st = FrameStream(wire_format="paired")
    frames = []
    for t, b in records:
        frames.extend(st.feed(b, t_host=t))
    _check("24 600帧一轮，连续暗帧不重复计周期",
           st.n_cycles == 6 and st.n_short_cycles == 0 and st.n_frames == 3600
           and [f.cycle_id for f in frames[:200]] == [0] * 200)
    agg = BurstAggregator()
    slots = [v for f in frames for v in agg.feed(f)]
    _check("24 一档100帧各合成远近一个值，时间取档中心",
           len(slots) == 70 and all(f.sample_count == 100 for f in slots)
           and abs(slots[0].t_host - 0.198) < 1e-12
           and slots[0].adc == 300 and slots[1].adc == -500)
    # 20 帧切换偏移落在旧版逐帧 MAD 以内，后 80 帧叠加周期为 5 的零均值信号。
    noisy = []
    for i, f in enumerate(frames[:402]):
        j = (i // 2) % 100
        delta = 100 if j < 20 else (-100, -50, 0, 50, 100)[j % 5]
        noisy.append(replace(f, adc=f.adc + delta))
    full = BurstAggregator(full_slot=True)
    old = [v for f in noisy for v in full.feed(f)]
    settled = BurstAggregator()
    new = [v for f in noisy for v in settled.feed(f)]
    _check("24 灭灯和亮灯、远近两路均跳过切换段，5帧周期干扰抵消",
           len(new) == len(old) == 4 and new == slots[:4]
           and all(o.adc - n.adc == 20 for o, n in zip(old, new))
           and settled.n_rejected == 0)
    noisy[0] = replace(noisy[0], adc=8388607)
    noisy[57] = replace(noisy[57], adc=-8388608)
    noisy[299] = replace(noisy[299], adc=8000000)
    settled = BurstAggregator()
    clean = [v for f in noisy for v in settled.feed(f)]
    _check("24 正负削顶分开记录切换段和取样段，异常组整组剔除",
           [s.adc for s in clean] == [s.adc for s in slots[:4]]
           and [(s.clipped_count, s.clipped_after_skip) for s in clean]
           == [(1, 0), (1, 1), (0, 0), (0, 0)]
           and (settled.n_clipped, settled.n_clipped_after_skip, settled.n_rejected)
           == (2, 1, 10)
           and settled.feed(clean[0]) == [clean[0]])
    broken = FrameStream(wire_format="paired")
    for idx, (t, b) in enumerate(records[:601]):
        if idx != 110:  # 丢掉670档一帧
            broken.feed(b, t_host=t)
    _check("24 少一帧的周期会被检出", broken.n_short_cycles == 1)
    agg_bad = BurstAggregator()
    partial = [f for f in frames[:402] if f.t_host != records[110][0]]
    bad_slots = [v for f in partial for v in agg_bad.feed(f)]
    _check("24 不完整波长档不冒充完整周期值",
           agg_bad.n_incomplete == 2 and all(f.is_dark for f in bad_slots))

    with tempfile.TemporaryDirectory() as td:
        ar = RawArchive(td)
        # 两个逻辑样本拆开喂，仍保证原始包只写一次。
        for f in frames[:1200]:
            ar.write([f])
        path = ar.current_path
        ar.close()
        restored = replay(path)
        _check("24 新归档每包只存一次，明确协议版本，回放逐样本相同",
               read_header(path)["wire_format"] == "paired"
               and len(list(read_records(path))) == 600
               and restored == frames[:1200])

    dec = Decoder(need=2, wire_format="paired")
    pts = []
    for t, b in records:
        pts.extend(dec.feed_bytes(b, t_host=t))
    _check("24 新字节流走生产解码器：6轮只出4点，不按100帧重复出点",
           len(pts) == 4 and all(p.n_cycles == 2 for p in pts), f"{len(pts)} 点")
    ref = compute_toi(np.array([[60000., 6000.], [90000., 14000.]]), dec._geom)
    _check("24 扣暗/远近顺序与直接反演一致，出点间隔2.4秒",
           len(pts) == 4 and all(abs(p.rso2 - ref.toi) < 1e-10 for p in pts)
           and np.allclose(np.diff([p.t for p in pts]), 2.4),
           f"TOI {[p.rso2 for p in pts]}，参考 {ref.toi:.6f}")
    offline = Decoder(need=2, wire_format="paired")
    replay_pts = offline.feed_frames(frames)
    _check("24 新协议字节流和Frame回放输出一致", replay_pts == pts)
    # 通道交错，第二路与第一路保持不同光强，不能混暗或混窗。
    multi = Decoder(need=2, wire_format="paired")
    multi_pts = []
    for t, b in records:
        p = parse_paired_frame(b)
        for ch in range(1, 5):
            mult = ch
            bch = build_paired_frame(p[0].wavelength_nm, p[0].adc * mult,
                                     p[1].adc * mult, ch)
            multi_pts.extend(multi.feed_bytes(bch, t_host=t))
    _check("24 四通道交错，各自6轮/4点，独立扣暗与滑窗",
           len(multi_pts) == 16 and multi.channels() == (1, 2, 3, 4)
           and all(multi.stats()["cycles_by_channel"][c] == 6 for c in range(1, 5))
           and all(abs(p.rso2 - ref.toi) < 1e-10 for p in multi_pts))

    sequential = FrameStream(wire_format="paired")
    for ch in range(1, 5):
        for t, b in records[:600]:
            p = parse_paired_frame(b)
            sequential.feed(build_paired_frame(p[0].wavelength_nm, p[0].adc,
                                                p[1].adc, ch),
                            t_host=t + (ch - 1) * 2.4)
    _check("24 四通道顺序扫描9.6秒，先发的通道不会被误判静默",
           sequential.n_active == 4)

    with tempfile.TemporaryDirectory() as td:
        ar = RawArchive(td)
        ar.write(frames)
        path = ar.current_path
        ar.close()
        archived = Decoder(need=2, wire_format="paired").feed_frames(replay(path, channel=1))
        _check("24 SRS 归档回放与实时解码一致，每档 100 帧不重复出点",
               len(archived) == 4 and archived == pts
               and np.allclose(np.diff([p.t for p in archived]), 2.4))

    # 真界面入口，不启动线程、不连接串口。Qt插件目录由测试环境指定。
    from PyQt5 import QtWidgets
    from srs_cal import acquire as acq
    from srs_cal.online import OnlineWindow
    from srs_cal.rawview import RawFrameViewer
    from collections import deque
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    class Worker:
        def __init__(self):
            self.stream = FrameStream(wire_format="paired")
        def send(self, payload):
            pass
        def stop(self):
            pass

    win = acq.MainWindow(simulate=False)
    win.chk_print.setChecked(False)
    win.worker = Worker()
    try:
        win.spn_slot_frames.setValue(100)  # 此处回放旧 100 帧归档。
        win.spn_frames.setValue(20)
        win.start_capture("A2")
        for i in range(0, len(frames), 128):
            win.on_frames(frames[i:i + 128])
        _check("24 标定采集使用100帧档均值，20个样本恰好覆盖两轮10组合",
               len(win.takes) == 1 and win.takes[0].complete()
               and all(n == 2 for n in win.takes[0].count.values())
               and win.takes[0].mean[(670.0, 4.0)] == 6000
               and win.takes[0].mean[(670.0, 3.0)] == 60000)
        _check("24 标定界面默认460800，采集结束不丢同批剩余数据，原始缓存保留双探测器",
               win.cmb_baud.currentText() == "460800"
               and win._frames_seen == win._n_chan_ok == 3600
               and len(win.raw_buf) == 7200)
        win._tick_darkstat()
        _check("24 暗统计取完整档，最新物理帧窗口没有暗帧时仍保留统计",
               "300" in win.lbl_darkstat.text() and "-500" in win.lbl_darkstat.text())
        with tempfile.TemporaryDirectory() as td:
            from srs_cal.run_srs_v1 import load_measured
            acq.write_workbook(Path(td) / "标定采集_测试.xlsx", win.takes)
            methods = {}
            by_era, _, _, _ = load_measured(Path(td), quiet=True, burst_methods=methods)
            _check("24 标定采集表传递档内处理方法及净光强",
                   methods == {"A2": {BURST_METHOD}}
                   and by_era["slot"]["A2"][(670., 4.)] == [6000, 6000])
        win.start_capture("A3")
        win.on_frames(noisy[:400] + frames[400:1200] + frames[1202:2402])
        _check("24 灭灯少一帧时不沿用前轮暗值，未凑够两轮不提前完成",
               win.capturing == "A3" and win.n_captured == 10
               and win.n_no_dark == 10 and win.live_net[(670., 4.)].text() == "等暗帧")
        win.on_frames(frames[2402:3602])
        _check("24 采集表报告取样段削顶，后续完整周期正常收尾",
               win.capturing is None and win.takes[-1].clipped_after_skip == 1
               and "削顶" in win.lbl_banner.text()
               and win.takes[-1].mean[(670., 4.)] == 6000)
        probe = FrameStream(wire_format="paired").feed(
            build_paired_frame(810, -123456, 765432), t_host=0)
        viewer = RawFrameViewer(win, deque([(i, 0., f) for i, f in enumerate(probe)],
                                          maxlen=20))
        viewer.show()
        viewer.refresh()
        _check("24 原始帧查看器远近ADC字段不串位",
               viewer.table.item(0, 4).text() == "FFFE1DC0"
               and viewer.table.item(1, 4).text() == "000BADF8"
               and viewer.table.item(0, 8).text() == "全零")
        viewer.close()

        # 实时曲线有独立的原始帧消费入口，验证实际送到图上的数据。
        win.raw_buf.clear()
        win.raw_buf.extend((i, f.t_host, f) for i, f in enumerate(frames[:1200]))
        win.open_live_plot()
        plot = win._plot_win
        plot.refresh()
        _check("24 实时曲线每波长每轮只画一个档均值，按同档远近值算斜率",
               all(np.allclose(plot.curve[(670., rho)].getData()[0], [0.598])
                   for rho in (3., 4.))
               and np.array_equal(plot.curve[(670., 3.)].getData()[1], [60000.])
               and np.array_equal(plot.curve[(670., 4.)].getData()[1], [6000.])
               and np.array_equal(plot.dcurve[3.].getData()[1], [-500.])
               and np.array_equal(plot.scurve[670.].getData()[1], [1.]))

        # 模拟后续批次，第一轮的950档由下一档封口。第二轮670扣暗后为负。
        plot_stream = FrameStream(wire_format="paired")
        for t, b in records[:600]:
            plot_stream.feed(b, t_host=t)
        tail = []
        for i, (t, b) in enumerate(records[600:1801]):
            if 100 <= i < 200:
                b = build_paired_frame(670., 200, -600)
            if i == 650:   # 第三轮灭灯档缺一帧，不允许沿用第二轮的暗值
                continue
            tail.extend(plot_stream.feed(b, t_host=t))
        win.raw_buf.extend((i, f.t_host, f) for i, f in enumerate(tail, start=1200))
        plot.refresh()
        x, y = plot.curve[(670., 3.)].getOriginalDataset()
        _, slope = plot.scurve[670.].getOriginalDataset()
        _check("24 实时曲线保留负光强，非正斜率断线，缺暗轮次留空",
               np.allclose(x, [0.598, 2.998, 5.398])
               and np.array_equal(y[:2], [60000., -100.]) and np.isnan(y[2])
               and slope[0] == 1. and np.isnan(slope[1:]).all()
               and plot._n_no_dark == 5 and plot._n_bad_log == 1)
        win.cmb_chan.setCurrentIndex(win.cmb_chan.findData(2))
        plot.refresh()
        _check("24 实时曲线切换通道后不显示前一通道的读数",
               not plot.series[(670., 3.)][0] and not plot.slope[670.][0])
        plot.close()
    finally:
        win.worker = None
        win.close()

    with tempfile.TemporaryDirectory() as td:
        online = OnlineWindow(archive_dir=Path(td), slot_frames=100,
                              mean_clip=False)  # 旧 paired 归档按严格口径回归
        online.spn_avg.setValue(2)
        online.worker = Worker()
        try:
            from srs_cal.robust import CYCLE_METHOD
            online.chk_rec.setChecked(True)
            online._start_record()
            online._on_frames(frames)
            online._stop_record()
            recorded = next(Path(td).glob("*.srsraw"))
            meta = read_header(recorded)
            _check("24 在线归档保留每个原始包，记录联合筛选方法和起始窗口",
                   meta["cycle_method"] == CYCLE_METHOD and meta["clip_policy"] == "raw"
                   and meta["avg_cycles_at_start"] == 2
                   and [raw for _, raw in read_records(recorded)] == [raw for _, raw in records])
            _check("24 在线界面按两周期平均出4点，波特率和计数与采集端相同",
                   online.cmb_baud.currentText() == "460800"
                   and online._frames == online.pipe.n_frames == 3600
                   and len(online.toi_hist) == 4)
            wl = [770., 810., 850.]
            expected_I = np.array([net.get(w, (10000, 70000))[::-1] for w in wl])
            _check("24 两通道仅补偿 2.136 倍硬件增益，归档与界面一致",
                   set(online.calibrations) == {1, 2}
                   and all(not online._cal_for(ch).kb_set
                           and "2.136" in online.cards[ch].cal_label.text()
                           and np.allclose(meta["gain_correction_by_channel"][str(ch)], -np.log10(2.136))
                           and np.allclose(online._pipe_for(ch).geom.gain_correction, -np.log10(2.136))
                           for ch in (1, 2)))
            _check("24 三波长增益仅补偿一次，保留原始净光强",
                   online.pipe._wl == list(online.c_mua) == wl
                   and online.tbl.rowCount() == len(wl)
                   and np.array_equal(online.last_I, expected_I)
                   and np.allclose(online.last_res.slope,
                                   np.log10(expected_I[:, 0] / (expected_I[:, 1] / 2.136))))
            p = online.pipe
            p.reset()
            for f in slots[:26]:
                # 第一次灭灯削顶，950 非反演波长也削顶。其余档不变。
                if (f.is_dark and f.cycle_id == 0 and f.distance_cm == 4) or f.wavelength_nm == 950:
                    f = replace(f, clipped_count=1, clipped_after_skip=1)
                p.feed(f, 2)
            clips = [str(q) for q in p.last_qflags if q.code == "adc_clip"]
            _check("24 在线削顶告警覆盖插值左端暗档，忽略停用波长",
                   len(clips) == 1 and "灭灯/4cm" in clips[0] and "950" not in clips[0])
            _check("24 用于插值的暗档削顶，整轮排除并保留其他有效轮",
                   np.array_equal(p.last_keep, [False, True]) and p.last_n == 1
                   and np.array_equal(p.last_I, expected_I))
            for f in slots[26:38]:
                p.feed(f, 2)
            _check("24 削顶档离开平均窗口后告警消失",
                   not any(q.code == "adc_clip" for q in p.last_qflags))

            # 第一轮远端 770 尖峰。同轮近端只有 2 个计数的扰动，也应同步排除。
            p.reset()
            online.spn_avg.setValue(4)
            noisy_slots = []
            for f in slots[:50]:
                if f.cycle_id == 0 and f.wavelength_nm == 770:
                    f = replace(f, adc=f.adc + (999 if f.distance_cm == 4 else 2))
                if f.cycle_id == 1 and f.wavelength_nm == 950:
                    f = replace(f, adc=0)  # 非反演波长不影响筛选
                noisy_slots.append(f)
            online._on_frames(noisy_slots)
            online._refresh()
            _check("24 同步排除尖峰所在整轮，界面显示实际参与的周期数",
                   np.array_equal(p.last_keep, [False, True, True, True])
                   and np.array_equal(p.last_I, expected_I) and p.last_rejected == 1
                   and "共同有效 3/4" in online.lbl_sub.text())

            p.reset()
            for f in slots[:50]:
                if f.cycle_id == 1 and f.key == (810., 4.):
                    continue
                p.feed(replace(f, adc=f.adc + f.cycle_id) if not f.is_dark else f, 4)
            _check("24 缺少一档，整轮跳过，不能用相邻周期的该档补齐",
                   p.n_incomplete_cycles == 1 and p.last_res is None
                   and all(len(d) == 3 for d in p.win.values()))
            for f in slots[50:62]:
                p.feed(replace(f, adc=f.adc + f.cycle_id) if not f.is_dark else f, 4)
            _check("24 缺档后各路恢复同步，实际取第 0、2、3、4 轮",
                   p.last_n == 4 and np.allclose(p.last_I, expected_I + 2.25))

            p.reset()
            online.spn_avg.setValue(1)
            # 本组仿真 TOI 约 91，测试中将警戒线设为 95，以覆盖实际积分分支。
            p.bl.auc.rel_drop = 0.05
            p.bl.auc.reset(100.)
            online._on_frames([replace(f, adc=0) if f.cycle_id == 1 and f.key == (770., 4.)
                               else f for f in slots[:26]])
            online._refresh()
            _check("24 无共同有效周期时断线，界面不重复上一个 TOI",
                   p.last_n == 0 and np.isnan(p.last_res.toi) and p.last_derived is None
                   and np.isnan(p.toi_hist[-1]) and online.lbl_toi.text() == "—"
                   and online.tbl.item(0, 0).text() == "—")
            online._on_frames(slots[26:38])
            _check("24 下一轮有效信号自动恢复", p.last_n == 1
                   and np.isfinite(p.toi_hist[-1]) and np.array_equal(p.last_I, expected_I))
            after_gap = p.bl.auc.seconds
            online._on_frames(slots[38:50])
            _check("24 AUC 跳过缺测区间，恢复后只累计连续有效时长",
                   after_gap == 0 and np.isclose(p.bl.auc.seconds, 2.4))

            p.reset()
            for f in slots[:38]:
                if f.cycle_id == 1 and f.is_dark:
                    continue
                p.feed(f, 1)
            _check("24 缺暗时不跨两轮插值，下一对相邻灭灯恢复",
                   len(p.toi_hist) == 1 and np.array_equal(p.last_I, expected_I))

            # 原始负 TOI 数据的净光强，取自 20261211_134326 中的异常轮次。
            # 移除削顶标记单测反演出口，确保保护不依赖 ADC 告警。
            unphysical = {770.: (3489992, 2133906), 810.: (3566015, 2934020),
                          850.: (4009335, 3757014)}
            p.reset()
            p.bl.auc.rel_drop = 0.05
            p.bl.auc.reset(100.)
            bad = []
            for f in slots[:26]:
                if f.cycle_id == 1 and f.wavelength_nm in unphysical:
                    near, far = unphysical[f.wavelength_nm]
                    f = replace(f, adc=near - 500 if f.distance_cm == 3. else far + 300)
                bad.append(f)
            online._on_frames(bad)
            online._refresh()
            pt = Decoder()._point(1, p)
            _check("24 负 TOI 保留原始解，显示缺测，曲线断开并暂停基线与 AUC",
                   p.last_res.toi_raw < 0 and np.isnan(p.last_res.toi)
                   and p.last_n == 1 and np.isnan(p.toi_hist[-1])
                   and p.bl.state.n_have == 1 and p.bl.auc.seconds == 0
                   and online.lbl_toi.text() == "—" and "TOI 无效" in online.lbl_sub.text()
                   and online.cells["thi_abs"].text() == "—")
            _check("24 解码器异常点保留时间和告警，血氧与浓度均为空",
                   pt.rso2 is pt.hbo is pt.hbr is pt.thb is pt.thi is pt.d_toi is None
                   and pt.t > 0 and any("TOI_raw" in s for s in pt.flags))
            online._on_frames(slots[26:38])
            online._refresh()
            _check("24 有效信号恢复后重新给出 TOI，不跨异常点累计",
                   np.isfinite(p.last_res.toi) and p.bl.state.n_have == 2
                   and p.bl.auc.seconds == 0 and online.lbl_toi.text() != "—")

            p.reset()
            online.spn_avg.setValue(2)
            online._on_frames([replace(f, clipped_count=1, clipped_after_skip=1)
                               if f.cycle_id == 1 and f.is_dark and f.distance_cm == 4
                               else f for f in slots[:26]])
            _check("24 两轮共用的灭灯取样段削顶，两轮都不出值",
                   p.last_clipped_cycles == 2 and p.last_n == 0
                   and np.isnan(p.last_res.toi) and not p.last_keep.any())
            p.reset()
            online._on_frames([replace(f, clipped_count=1, clipped_after_skip=0)
                               if f.key == (770., 4.) else f for f in slots[:26]])
            _check("24 仅切换段削顶时保留净光强并告警",
                   p.last_n == 2 and p.last_clipped_cycles == 0 and np.isfinite(p.last_res.toi)
                   and any(q.code == "adc_clip" for q in p.last_qflags))
            p.reset()
            online._on_frames([replace(f, adc=f.adc + 9000, clipped_count=1, clipped_after_skip=1)
                               if f.cycle_id == 0 and f.key == (770., 4.) else f for f in slots[:26]])
            _check("24 反演光强取样段削顶不参与均值，保留其他周期",
                   np.array_equal(p.last_keep, [False, True])
                   and np.array_equal(p.last_I, expected_I))
        finally:
            online.worker = None
            online._stop_record()
            online.close()


def t25_filter_view() -> None:
    """从新协议字节流和归档到滤波波形与频谱，无需串口设备。"""
    import tempfile
    from PyQt5 import QtWidgets
    from srs_cal.archive import RawArchive, read_records
    from srs_cal.filter_view import FilterWindow, WAVELENGTHS
    from srs_cal.protocol import FrameStream, build_grouped_frame

    print("\n[25] 串口滤波与频谱")
    st = FrameStream(wire_format="grouped")
    frames = []
    for w in (0., *WAVELENGTHS, 0.):
        for i in range(100):
            if w == 770. and i == 0:
                continue
            ripple = round(5000 * np.sin(2 * np.pi * i / 10))
            frames.extend(st.feed(build_grouped_frame(w, 20000 + ripple, 50000 + 2*ripple),
                                  t_host=len(frames) / 1000.))
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    win = FilterWindow()
    try:
        # 分批接收，以档码切换作为完整档边界。
        win.on_frames(frames[:300])
        win.refresh()
        _check("25 未封口的波长档不会产生频谱", not win.slots.latest)
        win.on_frames(frames[300:])
        win.refresh()
        _, before, after = win.spectra[810.]
        x, y = before.getData()
        _, fy = after.getData()
        _check("25 五个波长独立显示，99帧档跳过，50Hz峰被压低",
               tuple(win.waveforms) == WAVELENGTHS and len(win.slots.latest) == 4
               and win.slots.invalid == 1 and x[np.argmax(y)] == 50.
               and x[-1] == 250 and win.waveforms[810.][1].getData()[0][-1] == 198
               and fy[np.argmax(y)] < max(y) - 10.)
        win.mode.setCurrentIndex(win.mode.findData("bandpass"))
        win.upper.setValue(40.)
        win.refresh()
        _check("25 带通上限错误时保留原始曲线并停画滤波结果",
               "上限" in win.summary.text() and before.getData()[0] is not None
               and after.getData()[0] is None)
        win.upper.setValue(70.)
        win.detector.setCurrentIndex(1)
        win.refresh()
        _, raw_curve, _ = win.waveforms[810.]
        _check("25 修正带通参数后重画，切换到远端读数",
               after.getData()[0] is not None
               and np.ptp(raw_curve.getData()[1]) < 10000.)
        with tempfile.TemporaryDirectory() as directory:
            ar = RawArchive(directory)
            ar.write(frames)
            path = ar.current_path
            ar.close()
            records = list(read_records(path))
            _check("25 归档尾部读取对齐原始记录，窗口加载归档后保留四个完整档",
                   list(read_records(path, last=4)) == records[-4:]
                   and win.open_archive(path) and len(win.slots.latest) == 4)
            # 早期 grouped 归档没有采样率，回放要保留 4 ms 间隔。
            import json
            from srs_cal.archive import replay
            with path.open("rb") as fh:
                header = json.loads(fh.readline())
                body = fh.read()
            header.pop("sample_rate_hz")
            old_path = path.with_name("old.srsraw")
            old_path.write_bytes((json.dumps(header) + "\n").encode() + body)
            win.open_archive(old_path)
            win.refresh()
            _check("25 旧归档回放恢复 250 Hz，重新载入新归档恢复 500 Hz",
                   win.sample_rate_hz == replay(old_path)[0].sample_rate_hz == 250
                   and before.getData()[0][-1] == 125
                   and win.waveforms[810.][1].getData()[0][-1] == 396
                   and win.open_archive(path) and win.sample_rate_hz == 500)
    finally:
        win.close()


def t26_joint_cycles() -> None:
    from srs_cal.robust import aggregate_cycles

    print("\n[26] 多波长、双距离联合筛选")
    x = np.full((6, 3, 2), 1000.) + np.arange(6)[:, None, None]
    x[0, 0, 0] = 10000
    x[1, 1, 1] = 20000
    x[1, 2, 0] = -1
    mean, keep, rejected = aggregate_cycles(x)
    _check("26 同轮多路异常只丢一轮，单路异常数单独统计",
           np.array_equal(keep, [False, False, True, True, True, True])
           and rejected == 3 and np.array_equal(mean, x[2:].mean(axis=0)))

    x = np.ones((3, 2, 2))
    x[0, 0, 0], x[1, 0, 1], x[1, 1, 1] = np.nan, np.inf, 0
    mean, keep, rejected = aggregate_cycles(x)
    _check("26 短窗口跳过 MAD 仍剔除非有限值和非正净光强",
           np.array_equal(keep, [False, False, True])
           and rejected == 3 and np.array_equal(mean, x[2]))

    x = np.ones((4, 2, 2)) * 100
    for i in range(4):
        x[i, i // 2, i % 2] = 999
    mean, keep, rejected = aggregate_cycles(x)
    _check("26 每路各有可用样本但无共同轮次，明确缺测",
           not keep.any() and rejected == 4 and np.isnan(mean).all())


def t27_serial_contract() -> None:
    """独立的字节样本和模拟串口。禁止连接实机。"""
    from unittest.mock import patch
    from srs_cal import acquire, online, workers
    from srs_cal.protocol import (CMD_START_CH2, CMD_STOP_CH1, FrameStream,
                                  command_fields, split_fields)
    from srs_cal.robust import BurstAggregator
    from srs_cal.serial_io import read_batch

    print("\n[27] 串口读写、诊断字段和跨通道分档回归")
    # 原始包独立于造帧函数，保留区故意非零，检测字段错位。
    def packet(code):
        prefix = bytes.fromhex("55 AA 1A 02") + bytes([code])
        payload = bytes.fromhex("FF FF FF FE 00 00 00 03") + b"\xA5" + bytes(11)
        body = prefix + payload
        return body + bytes([sum(body[2:]) & 255])

    first = packet(6)
    stream = FrameStream(wire_format="paired")
    far, near = stream.feed(first)
    _check("27 远近 ADC、保留区及校验来自同一原始包",
           far.adc == -2 and near.adc == 3 and far.adc_bytes == first[5:9]
           and near.adc_bytes == first[9:13] and far.reserved == near.reserved == first[13:25]
           and far.checksum_ok and near.checksum_ok
           and "".join(split_fields(first, "paired")) == first.hex().upper())
    _check("27 指令与界面同步使用实际下发的档位和通道",
           command_fields(CMD_START_CH2) == (True, 50, 2)
           and command_fields(CMD_STOP_CH1) == (False, 0, 1))

    stream.reset()
    agg = BurstAggregator()
    values = []
    for code, count in [(0, 200), (6, 100), (1, 100), (7, 99), (2, 1), (8, 1)]:
        for frame in stream.feed(packet(code) * count):
            values.extend(agg.feed(frame))
    _check("27 相邻通道独立封口，200 帧长档和 99 帧短档均不进入均值",
           [(f.channel, f.wavelength_nm, f.adc) for f in values] ==
           [(2, 0., -2), (2, 0., 3), (1, 670., -2), (1, 670., 3)]
           and agg.n_incomplete == 4)
    stream.reset()
    for code in (0, 2, 1, 3, 4, 5):
        stream.feed(packet(code) * 100)
    stream.feed(packet(0))
    _check("27 档序错乱仍计入异常周期，重置后不残留上一批通道",
           stream.n_short_cycles == 1 and stream.n_cycles == 2
           and stream.channels_seen == (1,))

    class MemoryPort:
        def __init__(self):
            self.buffer = bytearray()
            self.sent = []
            self.closed = False

        @property
        def in_waiting(self):
            return len(self.buffer)

        def read(self, count):
            chunk = bytes(self.buffer[:count])
            del self.buffer[:count]
            return chunk

        def write(self, data):
            self.sent.append(data)
            return len(data)

        def close(self):
            self.closed = True

    port = MemoryPort()
    stream.reset()
    no_data = read_batch(port, stream)
    port.buffer.extend(first[:1])
    head = read_batch(port, stream)
    port.buffer.extend(first[1:] + packet(7))
    frames = read_batch(port, stream)
    _check("27 读取超时和半包不产出，后续粘包按物理帧计数且共用接收时间",
           no_data == head == [] and stream.n_frames == 2 and len(frames) == 4
           and len({f.t_host for f in frames}) == 1 and stream.n_dropped == 0)

    worker = workers.SerialWorker("MEMORY", 460800)
    worker.stream.set_slot_frames(2, 75)
    worker.send(CMD_START_CH2)
    worker.send(CMD_STOP_CH1)
    body = bytes.fromhex("55 AA 1A 02 02 00 FF FF FF FE 00 00 00 03") + bytes(11)
    port.buffer.extend(body + bytes([sum(body[2:]) & 255]))
    received = []
    worker.framesReady.connect(received.extend)
    written = []
    worker.commandWritten.connect(written.append)
    # 在调用线程同步执行一轮，第二次读之前退出，不启动后台线程。
    def receive_once(ser, stream):
        worker._run = False
        return read_batch(ser, stream)

    with patch("serial.Serial", return_value=port), patch.object(workers, "read_batch", receive_once):
        worker.run()
    _check("27 模拟串口指令按序发送，收到两路后释放端口，旧导入仍可用",
           port.sent == written == [CMD_START_CH2, CMD_STOP_CH1] and port.closed
           and [f.adc for f in received] == [-2, 3]
           and acquire.SerialWorker is online.SerialWorker is workers.SerialWorker
           and acquire.SimWorker is online.SimWorker is workers.SimWorker)
    _check("27 快捷启动通道 2 后，周期统计从 75 帧档长切回默认 100 帧",
           worker.stream.frames_per_cycle == 6 * 100)
    short = workers.SerialWorker("MEMORY", 460800)
    short.send(CMD_START_CH2)
    failures = []
    short.failed.connect(failures.append)
    short.commandWritten.connect(written.append)
    port = MemoryPort()
    with patch("serial.Serial", return_value=port), patch.object(port, "write", return_value=8):
        short.run()
    _check("27 串口短写报告失败，不发写入成功信号",
           len(failures) == 1 and "8/26" in failures[0] and port.closed and len(written) == 2)


def t28_grouped_protocol() -> None:
    """当前固件分组回传。全程使用内存字节流，不打开串口。"""
    import tempfile
    from PyQt5 import QtWidgets
    from srs_cal import acquire, online, workers
    from srs_cal.archive import read_header, read_records, replay
    from srs_cal.decoder import Decoder
    from srs_cal.protocol import (DEFAULT_WIRE_FORMAT, SAMPLE_RATE_HZ, FrameStream,
                                  build_grouped_frame, grouped_cycle_seconds,
                                  parse_grouped_frame, split_fields)

    print("\n[28] 独立组号与组内光源 / 双组共用灭灯时段 / 档内 500 Hz")
    raw = bytes.fromhex("55 AA 1A 02 02 05 00 7F FF FF 00 7F FF FF " + "00 " * 11 + "1D")
    pair = parse_grouped_frame(raw)
    _check("28 截图 02 05 校验 1D，第 2 组 950 nm，两路正满量程",
           DEFAULT_WIRE_FORMAT == "grouped" and raw == build_grouped_frame(950, 8388607, 8388607, 2)
           and [(f.channel, f.wavelength_nm, f.distance_cm, f.adc, f.raw_primary)
                for f in pair] == [(2, 950., 4., 8388607, True), (2, 950., 3., 8388607, False)])
    wavelengths = (0, 670, 770, 810, 850, 950)
    mapped = []
    for ch in range(1, 5):
        for slot, wl in enumerate(wavelengths):
            b = build_grouped_frame(wl, -8388608, 0x123456, ch)
            far, near = parse_grouped_frame(b)
            mapped.append(split_fields(b, "grouped") == [
                "55AA", "1A", "02", f"{ch:02X}", f"{slot:02X}",
                "FF800000", "00123456", "00", "00" * 10, f"{b[-1]:02X}"]
                and far.adc_bytes == b[6:10] and near.adc_bytes == b[10:14]
                and far.adc == -8388608 and near.adc == 0x123456
                and all(f.channel == ch and f.wavelength_nm == wl and f.reserved == bytes(10)
                        for f in (far, near)))
    _check("28 四组各六档和远近端字节边界，负满量程正确符号扩展", all(mapped))

    def altered(index, value):
        packet = bytearray(raw)
        packet[index] = value
        packet[-1] = sum(packet[2:25]) & 255
        return bytes(packet)

    invalid = [altered(i, v) for i, v in ((0, 0), (2, 25), (3, 1), (4, 0), (4, 5),
                                         (5, 6), (6, 255), (11, 128), (14, 2), (14, 3),
                                         (15, 1), (24, 1))]
    invalid.append(altered(5, 0)[:14] + b"\x01" + bytes(10) + bytes([raw[-1] - 4]))
    _check("28 校验通过仍拒绝非法帧头、长度、类型、组号、光源、符号扩展与保留区",
           all(parse_grouped_frame(b) is None for b in invalid))
    st = FrameStream(wire_format="grouped")
    corrupt = raw[:-1] + b"\x00"
    got = st.feed(b"noise" + corrupt + raw[:1]) + st.feed(raw[1:] + invalid[4] + raw)
    _check("28 错包重同步，半包和粘包后每帧只计一次",
           st.n_frames == 2 and st.n_bad_checksum == 1 and len(got) == 4
           and st.n_dropped == 57 and all(f.raw == raw for f in got))

    # 无等待帧的兼容模式。暗档两组交替回传，亮档先后发 100 帧。各组的暗电平、亮度不同。
    worker = workers.SerialWorker("MEMORY", 460800)
    decoder = Decoder(need=2)
    frames, points = [], []
    net = {670: (6000, 60000), 770: (14000, 90000)}

    def emit(wl, ch, t):
        far, near = (0, 0) if wl == 0 else net.get(wl, (10000, 70000))
        b = build_grouped_frame(wl, ch * (far + 300), ch * (near - 500), ch)
        frames.extend(worker.stream.feed(b, t_host=t))
        points.extend(decoder.feed_bytes(b, t_host=t))

    for cycle in range(4):
        start = cycle * 2.2
        for i in range(100):
            emit(0, 1, start + i * 0.002)
            emit(0, 2, start + i * 0.002 + 0.001)
        for j, wl in enumerate(wavelengths[1:]):
            for ch in (1, 2):
                for i in range(100):
                    emit(wl, ch, start + (2 * j + ch) * 0.2 + i * 0.002)
    _check("28 共用灭灯时段只计一次，各组都测得 2.2 秒/轮",
           grouped_cycle_seconds(1) == 1.2 and grouped_cycle_seconds(2) == 2.2
           and all(np.isclose(worker.stream.measured_cycle_seconds(ch), 2.2)
                   for ch in (1, 2)))
    stats = decoder.stats()
    _check("28 共享串口与默认解码器按组独立计数，每档 100 帧有效，两组 1200 帧一轮",
           SAMPLE_RATE_HZ == 500 and stats["wire_format"] == worker.stream.wire_format == "grouped"
           and len(frames) == 9600 and stats["n_frames"] == worker.stream.n_frames == 4800
           and stats["frames_per_cycle"] == 1200 and stats["cycles_by_channel"] == {1: 4, 2: 4}
           and stats["n_short_cycles"] == stats["incomplete_detector_slots"] == 0)
    ref = compute_toi(np.array([[60000., 6000.], [90000., 14000.]]), decoder._geom)
    _check("28 两组各出两点，分别扣暗，间隔 2.2 秒",
           all(sum(p.channel == ch for p in points) == 2
               and np.allclose(np.diff([p.t for p in points if p.channel == ch]), [2.2])
               for ch in (1, 2))
           and all(abs(p.rso2 - ref.toi) < 1e-10 for p in points))

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    win = acquire.MainWindow(simulate=False)
    win.chk_print.setChecked(False)
    win.cmb_chan.setCurrentIndex(win.cmb_chan.findData(2))
    win.worker = worker
    try:
        win.spn_slot_frames.setValue(100)  # 此处回放原 100 帧档长。
        win.spn_frames.setValue(20)
        win.start_capture("A2")
        win.on_frames(frames)
        _check("28 acquire 选择第 2 组只采集该组，远近各 5 波长，连续两轮",
               np.isclose(win._cycle_hz(), 1 / 2.2)
               and win._frames_seen == 4800 and win._n_chan_ok == win._n_chan_bad == 2400
               and len(win.takes) == 1 and win.takes[0].complete()
               and all(n == 2 for n in win.takes[0].count.values())
               and win.takes[0].mean[(670., 4.)] == 12000
               and win.takes[0].mean[(670., 3.)] == 120000)
    finally:
        win.worker = None
        win.close()

    with tempfile.TemporaryDirectory() as td:
        monitor = online.OnlineWindow(archive_dir=Path(td), slot_frames=100)
        monitor.spn_avg.setValue(2)
        monitor.worker = worker
        try:
            monitor.chk_rec.setChecked(True)
            monitor._start_record()
            monitor._on_frames(frames)
            monitor._stop_record()
            path = next(Path(td).glob("*.srsraw"))
            _check("28 online 第 1 组使用本组净值，物理帧计数不翻倍",
                   monitor._frames == 4800 and monitor.pipe.n_frames == 2400
                   and monitor._n_chan_ok == monitor._n_chan_bad == 2400
                   and len(monitor.toi_hist) == 2
                   and np.array_equal(monitor.last_I, [[90000, 14000], [70000, 10000],
                                                       [70000, 10000]]))
            monitor.spn_avg.setValue(20)
            for fps in (500, 700, 1000):
                monitor._fps = fps
                monitor._sync_avg()
                _check(f"28 串口瞬时 {fps} 帧/秒，20 周期窗口仍为 44 秒",
                       np.isclose(monitor._cycles_per_s(), 1 / 2.2)
                       and "44.0 s" in monitor.lbl_avg.text())
            _check("28 新归档每物理帧只写一次，回放两组读数与原始数据一致",
                   read_header(path)["wire_format"] == "grouped" and read_header(path)["sample_rate_hz"] == 500
                   and len(list(read_records(path))) == 4800 and replay(path) == frames)
        finally:
            monitor.worker = None
            monitor.close()

    stream = worker.stream
    stream.reset()
    stream.feed(build_grouped_frame(0, 1, 2) * 99, t_host=0)
    for wl in wavelengths[1:]:
        stream.feed(build_grouped_frame(wl, 3, 4) * 100, t_host=0.5)
    stream.feed(build_grouped_frame(0, 1, 2), t_host=1.2)
    _check("28 半档接入不误报档长和周期时间，重置后无残留",
           stream.measured_cycle_seconds(1) is None and stream.measured_cycle_seconds(2) is None
           and stream.n_short_cycles == 1 and not stream.slot_warning(1))


def t29_grouped_waiting() -> None:
    """双组每 2 ms 各一帧。等待帧保留原始波形，不参与暗档和亮档均值。"""
    from scipy import signal
    from srs_cal.dual_raw_view import Traces, design_filter, feed_pairs, make_series, spectrum_db
    from srs_cal.protocol import (FrameStream, STATUS_ACTIVE, STATUS_WAITING, WIRE_GROUPED,
                                  WAVELENGTHS_NM, build_grouped_frame)
    from srs_cal.robust import BurstAggregator

    print("\n[29] 双组连续回传 / 全灭、等待分离 / 逐帧滤波")
    st = FrameStream(wire_format=WIRE_GROUPED)
    agg = BurstAggregator()
    sos = design_filter("notch", 50, 70, 5, (.5, 110))
    buffers = {ch: Traces(sos) for ch in (1, 2)}
    samples = []
    for tick in range(1101):
        slot = tick // 100 % 11
        data = bytearray()
        for ch in buffers:
            if slot == 0:
                wl, status, adc = 0, 0, 100 * ch
            elif slot % 2 == ch % 2:
                wl = WAVELENGTHS_NM[(slot - 1) // 2]
                status, adc = STATUS_ACTIVE, int(wl) * ch
            else:
                wl, status, adc = 0, STATUS_WAITING, -10000 * ch
            data.extend(build_grouped_frame(wl, adc, -adc, ch, status=status))
        frames = st.feed(data, t_host=tick / 500.)
        feed_pairs(buffers, frames)
        for f in frames:
            samples.extend(agg.feed(f))
    _check("29 两组一轮共 2200 帧，等待不触发周期、两组均为 2.2 秒",
           st.n_frames == 2202 and st.frames_per_cycle == 2200 and st.n_short_cycles == 0
           and all(st.cycles_of(ch) == 2 and st.measured_cycle_seconds(ch) == 2.2 for ch in buffers))
    _check("29 两组各六档两路均值，等待不混入全灭和亮灯",
           len(samples) == 24 and not agg.n_incomplete and all(
               not f.is_waiting and f.adc == (100 if f.is_dark else f.wavelength_nm)
               * f.channel * (1 if f.distance_cm == 4 else -1) for f in samples))
    for ch, trace in buffers.items():
        x, raw, filtered, sections, _ = make_series(trace, 2500)
        pattern = [0.]
        for wl in WAVELENGTHS_NM:
            pattern.extend([wl, None] if ch == 1 else [None, wl])
        _check(f"29 通道 {ch} 等待与全灭分别着色，近端在上、远端在下",
               len(x) == 1101 and not trace.incomplete and [s[2] for s in sections] == pattern + [0.]
               and np.array_equal(raw[:, ch * 100], [-670 * ch, 670 * ch]))
        ref, _ = signal.sosfilt(sos, raw.T, axis=0, zi=signal.sosfilt_zi(sos)[:, :, None] * raw[:, 0])
        freq, _ = spectrum_db(raw[:, :-1], filtered[:, :-1])
        _check(f"29 通道 {ch} 连续因果滤波保留等待帧，单组频谱上限 250 Hz",
               np.allclose(ref.T, filtered) and np.isclose(freq[-1], 250.))
    st.reset()
    _check("29 重连清除等待状态", not st.has_waiting and not st.channels_seen)

    # 500 Hz 下，前 40 帧为切换段，余下 6 个工频周期。第 41 帧削顶应整组剔除。
    from srs_cal.robust import BURST_METHOD
    agg = BurstAggregator()
    slots = []
    for i in range(101):
        step = 300 if i < 40 else (50 if i % 10 < 5 else -50)
        far = 8388607 if i == 39 else 1000 + step
        near = -8388608 if i == 40 else 2000 + step
        for f in st.feed(build_grouped_frame(0 if i < 100 else 670, far, near), t_host=i / 500):
            slots.extend(agg.feed(f))
    _check("29 保留 80 ms 保护区与 20 ms 分组，取样段削顶计入 10 帧剔除",
           BURST_METHOD == "skip40-group10-mad5"
           and [(s.adc, s.clipped_count, s.clipped_after_skip) for s in slots]
           == [(1000, 1, 0), (2000, 1, 1)] and agg.n_rejected == 10
           and all(s.sample_count == 100 and np.isclose(s.t_host, .099) for s in slots))
    short = st.feed(build_grouped_frame(670, 1, 2) * 49 + build_grouped_frame(770, 3, 4))
    _check("29 配置为 100 帧时拒收 50 帧档",
           not [v for f in short for v in agg.feed(f)] and agg.n_incomplete == 2)
    st.reset()
    for w in [0, *WAVELENGTHS_NM]:
        st.feed(build_grouped_frame(w, 1, 2) * 50)
    st.feed(build_grouped_frame(0, 1, 2) * 100)
    _check("29 配置为 100 帧时仅提示实收 50 帧的通道",
           "实收 50 帧，需 100 帧" in st.slot_warning(1) and not st.slot_warning(2)
           and st.measured_cycle_seconds(1) is None)
    for w in [*WAVELENGTHS_NM, 0]:
        st.feed(build_grouped_frame(w, 1, 2) * 100)
    _check("29 恢复 100 帧后清除档长提示", not st.slot_warning(1))


def t30_command_slots():
    """使用内存串口测试十进制帧数和波形工具。"""
    from unittest.mock import Mock, patch
    from PyQt5 import QtWidgets
    from srs_cal.dual_raw_view import DualRawViewer, feed_pairs
    from srs_cal.protocol import (build_cmd, build_brightness, build_command,
                                  build_grouped_frame, FrameStream, WIRE_GROUPED,
                                  STATUS_WAITING, WAVELENGTHS_NM, command_slot_frames)
    print("\n[30] 每档帧数")
    from srs_cal.serial_io import DEFAULT_GEAR
    _check("30 默认光强 50、通道 1、每档 100 帧，校验=B3",
           DEFAULT_GEAR == 50 and build_command(True) ==
           bytes.fromhex("55 AA 1A 01 01 32 01 64") + bytes(17) + b"\xb3")
    _check("30 普通调光与显式设置 100 帧的指令一致",
           command_slot_frames(build_brightness(255)) == 100
           and build_brightness(255) == build_brightness(255, slot_frames=100) ==
           bytes.fromhex("55 AA 1A 01 01 FF 01 64") + bytes(17) + b"\x80")
    _check("30 旧版调光帧仍可读取",
           command_slot_frames(bytes.fromhex("55 AA 1A 01 01 FF 01") + bytes(18) + b"\x1c") is None)
    bad = []
    for value in (0, 9, 201, 12.5):
        try:
            build_cmd(True, 1, 1, value)
        except ValueError:
            bad.append(value)
    _check("30 拒绝越界帧数和小数", len(bad) == 4)
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    settings = Mock()
    settings.value.return_value = False
    viewer = DualRawViewer(settings=settings)
    try:
        _check("30 波形窗口未连接时禁用下发，默认光强 50、每档 50 帧",
               not viewer.spn_frames.isEnabled() and viewer.spn_frames.value() == 50
               and viewer.spn_bright.value() == 50 and viewer.view.currentData() == 2500
               and viewer.duration.text() == "100 ms / 档" and viewer.freq.maximum() == 249.9)
        with patch("srs_cal.dual_raw_view.SerialWorker") as factory:
            viewer.port.setCurrentText("TEST")
            viewer.channel.setCurrentIndex(1)
            viewer.link.click()
            worker = factory.return_value
            _check("30 打开串口前不发指令", not worker.send.called)
            viewer.channel.setCurrentIndex(0)
            viewer.serial_status("已连接 TEST")
            viewer.serial_status("已连接 TEST")
            _check("30 只启动点击连接时选择的通道 2 一次，重复通知不重发",
                   worker.send.call_count == 1 and worker.send.call_args[0][0] ==
                   bytes.fromhex("55 AA 1A 01 01 32 02 32") + bytes(17) + b"\x82"
                   and viewer.buffers[2].slot_frames == 50 and viewer.buffers[1].slot_frames is None)
            viewer.link.click()
            viewer.finished()
            worker.send.reset_mock()
            viewer.link.click()
            viewer.failed("打开失败")
            viewer.finished()
            _check("30 连接失败不发送", not worker.send.called)
            viewer.link.click()
            viewer.serial_status("已连接 TEST")
            _check("30 重连后对当前通道 1 自动下发一次",
                   worker.send.call_count == 1 and worker.send.call_args[0][0] ==
                   bytes.fromhex("55 AA 1A 01 01 32 01 32") + bytes(17) + b"\x81")
            worker.send.reset_mock()
        viewer.spn_bright.setValue(255)
        for n in (10, 37, 100, 200):
            viewer.spn_frames.setValue(n)
            viewer.btn_frames.click()
            cmd = worker.send.call_args[0][0]
            stream = FrameStream(wire_format=WIRE_GROUPED)
            stream.set_slot_frames(1, n)
            t = 0
            for w in [0, *WAVELENGTHS_NM, 0]:
                feed_pairs(viewer.buffers, stream.feed(build_grouped_frame(w, 100, 200) * n,
                                                       t_host=t / 500))
                t += n
            trace = viewer.buffers[1]
            _check(f"30 {n} 帧下发、波形、实收档长和周期一致",
                   len(cmd) == 26 and cmd[7] == n and command_slot_frames(cmd) == n
                   and cmd[-1] == (28 + n) % 256 and cmd == build_command(True, 255, 1, n)
                   and viewer.duration.text() == f"{2 * n} ms / 档"
                   and trace.last_light == (950, n) and not trace.incomplete
                   and stream.frames_per_cycle == 6 * n and not stream.n_short_cycles
                   and stream.measured_cycle_seconds(1) == 6 * n / 500)
        feed_pairs(viewer.buffers, stream.feed(build_grouped_frame(0, 1, 2, status=STATUS_WAITING) * 17))
        feed_pairs(viewer.buffers, stream.feed(build_grouped_frame(670, 1, 2)))
        _check("30 对侧等待时长不参与本组缺帧判断", not trace.incomplete)
        viewer.channel.setCurrentIndex(1)
        _check("30 切换通道默认光强 50、每档 50 帧，无额外指令",
               viewer.spn_bright.value() == 50 and viewer.spn_frames.value() == 50
               and worker.send.call_count == 4)
        viewer.spn_frames.setValue(10)
        viewer.btn_stop.click()
        viewer.channel.setCurrentIndex(0)
        _check("30 停止指令带帧数，切回通道一恢复 200 帧",
               worker.send.call_args[0][0] == build_cmd(False, 0, 2, 10)
               and viewer.spn_frames.value() == 200 and worker.send.call_count == 5)
        viewer.spn_frames.setValue(50)
        viewer.spn_bright.setValue(2)
        last_light = viewer.buffers[1].last_light
        viewer.btn_bright.click()
        cmd = worker.send.call_args[0][0]
        viewer._on_command_written(cmd)
        _check("30 调光同时发送当前 50 帧，重新同步本通道的实收统计",
               cmd == bytes.fromhex("55 AA 1A 01 01 02 01 32") + bytes(17) + b"\x51"
               and viewer.buffers[1].slot_frames == viewer._requested_frames[1] == 50
               and last_light is not None and viewer.buffers[1].last_light is None
               and "每档 50 帧" in viewer.info.text() and "已写入串口" in viewer.info.text())
        viewer.buffers[1].last_light = (810, 50)
        viewer.spn_bright.setValue(3)
        viewer.btn_bright.click()
        _check("30 同档长调光保持实收统计，通道 2 的帧数不变",
               worker.send.call_args[0][0] == build_brightness(3, 1, 50)
               and viewer.buffers[1].last_light == (810, 50)
               and viewer._requested_frames[2] == 10)
    finally:
        viewer.worker = None
        viewer.close()


def t31_calibration_replay():
    """可复现的双通道标定，不依赖本机采集文件。"""
    import io
    import tempfile
    from contextlib import redirect_stdout
    from PyQt5 import QtWidgets
    from srs_cal import acquire, calibrate_srs, online, run_srs_v1
    from srs_cal.protocol import Frame
    from srs_cal.chpipe import ChannelPipeline, TimeBase
    from srs_cal.calibration_data import load_measurements

    print("\n[31] 按通道标定、在线与离线一致性")
    wl = hw.DESKTOP_SRS_NM
    blocks = ("A2", "A3", "B3")
    takes, expected = [], {}
    for ch in (1, 2):
        for code in blocks:
            tk = acquire.Take(code, ch, "2026-12-20 11:11:11", channel=ch, brightness=40)
            p = ChannelPipeline(ch, hw.geometry(wavelengths_nm=wl), wl=wl, rho=RHO,
                                need=6, kb_calibrated=False, timebase=TimeBase())
            for cycle in range(8):
                for slot, w in enumerate([0, *acquire.WLS]):
                    t = cycle * 2.2 + (2 * slot - 2 + ch) * .2 if slot else cycle * 2.2
                    for r in (4., 3.):
                        if cycle == 0 and w == 770 and r == 4:
                            continue
                        raw = 1000 + 15 * t
                        if w:
                            raw += 100000 if r == 3 else 10000 * ch
                            if cycle == 2 and w == 810 and r == 4:
                                raw += 8000
                        clip = int((cycle == 4 and not w and r == 3) or w == 950)
                        tk.frames.append((w, r, raw, -123 if w else None))
                        tk.slot_info.append((cycle, t, clip, clip))
                        tk.mean[w, r], tk.std[w, r], tk.count[w, r] = raw, 1, 6
                        p.feed(Frame(w, r, raw, ch, b"", t, cycle, sample_count=100,
                                     clipped_count=clip, clipped_after_skip=clip), 6)
            expected[ch] = p.last_I
            takes.append(tk)
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    with tempfile.TemporaryDirectory() as td:
        directory = Path(td)
        for name in ("一", "二"):
            acquire.write_workbook(directory / f"标定采集_{name}.xlsx", takes)
        cals = []
        for ch in (1, 2):
            data = load_measurements(directory, ch, wl, set(blocks), 6)
            _check(f"31 通道{ch} 累积表去重、缺档、双暗削顶、联合 MAD 与在线一致",
                   len(data.records) == len(blocks)
                   and all(rec["clipped_cycles"] == 2 and rec["incomplete_cycles"] == 1
                           and rec["kept_cycles"] == 3 for rec in data.records)
                   and np.allclose(data.intensities["A2"], expected[ch])
                   and np.allclose(expected[ch], [100000., 10000. * ch]))
            out = directory / f"ch{ch}.json"
            with redirect_stdout(io.StringIO()):
                rc = run_srs_v1.main(["--data", td, "--channel", str(ch), "--exclude", "B3",
                                      "--window", "6", "--emit-cal", str(out)])
            cal = online.Calibration.load(out)
            cals.append(cal)
            _check(f"31 通道{ch} 旧入口生成 JSON 和验证报告", rc == 0
                   and run_srs_v1.main is calibrate_srs.main and out.with_suffix(".md").is_file()
                   and cal.channel == ch and cal.doc["source_blocks"] == ["A2", "A3"]
                   and np.array_equal(cal.wavelengths_nm, wl) and cal.calibrated)
        win = online.OnlineWindow(cals[0], extra_calibrations=cals[1:], archive_dir=directory)
        try:
            win.cmb_chan.setCurrentIndex(1)
            _check("31 两套 G 按通道分配，未标通道不借用",
                   not np.allclose(cals[0].gain, cals[1].gain)
                   and all(np.array_equal(win._pipe_for(c.channel).geom.gain_correction, c.gain)
                           for c in cals)
                   and "通道 2" in win.lbl_cal.text()
                   and win._pipe_for(3).geom.gain_correction is None)
        finally:
            win.close()


def t32_brightness_enter():
    """实际 Qt 键盘事件 + 内存串口，不打开硬件。"""
    from unittest.mock import Mock
    from PyQt5 import QtCore, QtTest, QtWidgets
    from srs_cal.acquire import MainWindow
    from srs_cal.dual_raw_view import DualRawViewer
    from srs_cal.protocol import build_cmd
    from srs_cal.serial_io import BRIGHTNESS_SETTLE_MS
    print("\n[32] 光强框回车发送")
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    for cls in (MainWindow, DualRawViewer):
        win = cls()
        try:
            viewer = isinstance(win, DualRawViewer)
            if viewer:
                win._enable_brightness(True)
                win.channel.setCurrentIndex(1)
                win.spn_frames.setValue(75)
            win.worker = worker = Mock()
            worker.isRunning.return_value = True
            sb = win.spn_bright
            sb.selectAll()
            QtTest.QTest.keyClicks(sb, "23")
            _check(f"32 {cls.__name__} 输入途中不发", not worker.send.called)
            count = 75 if viewer else 50
            cmd = build_cmd(True, 23, 2 if viewer else 1, count)
            QtTest.QTest.keyClick(sb, QtCore.Qt.Key_Return)
            _check(f"32 {cls.__name__} 主键盘回车立即发一次", worker.send.call_count == 1
                   and worker.send.call_args[0][0] == cmd and cmd[7] == count
                   and cmd[8:25] == bytes(17) and cmd[25] == sum(cmd[2:25]) % 256)
            QtTest.QTest.keyClick(sb, QtCore.Qt.Key_Enter)
            _check(f"32 {cls.__name__} 同值小键盘回车也能重发，且无延迟补发",
                   worker.send.call_count == 2 and worker.send.call_args[0][0] == cmd
                   and (viewer or not win._bright_timer.isActive()))
            if viewer:
                win._on_command_written(cmd)
                _check("32 波形窗口显示实际写入和光强无回读",
                       "已写入串口" in win.info.text() and "光强无回读" in win.info.text())
            else:
                sb.stepUp()
                _check("32 箭头调光的延时与档位数值无关",
                       win._bright_timer.isActive() and win._bright_timer.interval() == BRIGHTNESS_SETTLE_MS)
                win._bright_timer.stop()
                win.capturing = "A2"
                QtTest.QTest.keyClick(sb, QtCore.Qt.Key_Return)
                _check("32 标定采集中回车不能改光强", worker.send.call_count == 2)
                win.capturing = None
        finally:
            win.worker = None
            win.close()


def t33_dual_means():
    """档内分组、滑动窗口、显示与串口隔离。"""
    from unittest.mock import Mock
    from PyQt5 import QtWidgets
    from srs_cal.dual_raw_view import (DualRawViewer, Traces, design_filter, feed_pairs,
                                       mean_steps, slot_means)
    from srs_cal.protocol import FrameStream, WIRE_GROUPED, STATUS_WAITING, build_grouped_frame

    print("\n[33] 每 10 帧分组显示")
    st = FrameStream(wire_format=WIRE_GROUPED)
    traces = {ch: Traces() for ch in (1, 2)}
    data = bytearray()
    for i in range(50):
        data.extend(build_grouped_frame(670, 30 + i, 400 - i, 1))
        data.extend(build_grouped_frame(0, -20, -10, 2, status=STATUS_WAITING))
    frames = st.feed(data)
    feed_pairs(traces, frames[:36])
    _check("33 还差一帧时不提前给值", slot_means(traces[1], 100)[1].shape == (2, 0))
    feed_pairs(traces, frames[36:])
    centers, means = slot_means(traces[1], 100)
    _check("33 两通道、两端独立，50 帧各有 5 个不重叠的均值",
           np.array_equal(centers, np.arange(-44.5, 0, 10))
           and np.array_equal(means, [np.arange(395.5, 350, -10), np.arange(34.5, 80, 10)])
           and np.array_equal(slot_means(traces[2], 100)[1], [[-10] * 5, [-20] * 5]))
    x, y = slot_means(traces[1], 23)
    _check("33 窗口截到组内时保留原来的分组和位置",
           np.array_equal(x, centers[-3:]) and np.array_equal(y, means[:, -3:]))
    packets = (build_grouped_frame(0, 9, 3, 1, status=STATUS_WAITING) * 13
               + build_grouped_frame(0, 8, 2, 1) * 7 + build_grouped_frame(810, 7, 1, 1) * 10)
    feed_pairs(traces, st.feed(packets))
    x, y = slot_means(traces[1], 100)
    sx, sy = mean_steps(x, y)
    _check("33 等待、全灭、亮档不混合，不足 10 帧的位置断线",
           y.shape == (2, 7) and np.array_equal(y[:, -2:], [[3, 1], [9, 7]])
           and np.array_equal(x[-2:], [-24.5, -4.5]) and len(sx) == 15
           and np.isnan(sy[:, -3]).all() and np.all(sy[:, -1] == [1, 7]))
    traces[1].set_filter(design_filter("notch", 50, 70, 5))
    fx, fy = slot_means(traces[1], 100)
    _check("33 先连续滤波再分组，均值与滤波结果一致",
           np.array_equal(fx, x)
           and np.allclose(np.mean(list(traces[1].filtered)[-10:], axis=0), fy[:, -1]))

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    win = DualRawViewer()
    try:
        worker = win.worker = Mock()
        win.on_frames(frames)
        win.refresh()
        panel = win.panels[0]
        psd = panel.raw_psd.getData()[1].copy()
        raw = panel.curve.getData()[1].copy()
        win.pause.setChecked(True)
        win.on_frames(st.feed(packets))
        win.mean_toggle.setChecked(True)
        win.refresh()
        _check("33 暂停显示仍能切换平均，保留原始频谱，不发命令",
               np.array_equal(panel.curve.getData()[1], np.repeat(means[0], 2))
               and np.array_equal(panel.raw_psd.getData()[1], psd)
               and "每 10 帧平均" in win.info.text() and not worker.send.called)
        win.mean_toggle.setChecked(False)
        win.refresh()
        _check("33 关闭平均恢复原始样本", np.array_equal(panel.curve.getData()[1], raw))
        win.pause.setChecked(False)
        win.refresh()
        _check("33 恢复时显示暂停期间收到的样本", len(panel.curve.getData()[1]) == 80)
        win.mean_toggle.setChecked(True)
        win.on_frames(st.feed(build_grouped_frame(850, 20, 30, 1) * 9))
        win.refresh()
        _check("33 刚换波长不沿用上档读数", "等待满 10 帧" in panel.status.text())
        win.on_frames(st.feed(build_grouped_frame(850, 20, 30, 1)))
        win.refresh()
        _check("33 满组立即显示本档数值", "本档最新均值 30.0" in panel.status.text())
    finally:
        win.worker = None
        win.close()


def t34_acquire_slots():
    """使用 Qt 信号和协议帧验证采集窗口，不打开真实串口。"""
    import tempfile
    from unittest.mock import patch
    from PyQt5 import QtCore, QtTest, QtWidgets
    from srs_cal import acquire, calibration_data, robust
    from srs_cal.protocol import FrameStream, WIRE_GROUPED, build_cmd, build_grouped_frame
    print("\n[34] 标定采集可调档长")
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    win = acquire.MainWindow()
    win.chk_print.setChecked(False)
    win.cmb_port.clear()
    win.cmb_port.addItem("TEST", "TEST")
    win.cmb_chan.setCurrentIndex(1)
    try:
        with patch.object(acquire.SerialWorker, "start"), patch.object(acquire.SerialWorker, "send") as send:
            win.btn_conn.click()
            _check("34 串口打开前不发送，禁止切换通道", not send.called and not win.cmb_chan.isEnabled())
            win.worker.statusMsg.emit("已连接 TEST")
            win.worker.statusMsg.emit("已连接 TEST")
            _check("34 通道 2 连接只发一次光强 50、每档 50 帧",
                   send.call_count == 1 and send.call_args[0][0] == build_cmd(True, 50, 2, 50)
                   and win.lbl_slot_duration.text() == "100 ms / 档" and not win._bright_timer.isActive())
            sb = win.spn_slot_frames
            sb.selectAll()
            QtTest.QTest.keyClicks(sb, "75")
            QtTest.QTest.keyClick(sb, QtCore.Qt.Key_Return)
            _check("34 帧数回车立即发一次，不改变采集总量",
                   send.call_count == 2 and send.call_args[0][0] == build_cmd(True, 50, 2, 75)
                   and not win._bright_timer.isActive() and win.spn_frames.value() == acquire.DEFAULT_FRAMES
                   and win.slot_frames() == win._burst.slot_frames == 75)
            win.spn_bright.setValue(30)
            QtTest.QTest.keyClick(win.spn_bright, QtCore.Qt.Key_Return)
            win.cmb_chan.setCurrentIndex(0)
            win.spn_bright.setValue(100)
            sb.setValue(60)
            QtTest.QTest.keyClick(sb, QtCore.Qt.Key_Return)
            _check("34 两通道分别下发自己的光强和帧数",
                   send.call_count == 4 and send.call_args_list[-2][0][0] == build_cmd(True, 30, 2, 75)
                   and send.call_args[0][0] == build_cmd(True, 100, 1, 60))
            win.chk_ch[2].setChecked(False)
            _check("34 开关使用目标通道档长，不改变当前档长",
                   send.call_args[0][0] == build_cmd(False, 0, 2, 75)
                   and win.slot_frames() == 60 and win.gear_in_effect() == 100)
            sb.stepUp()
            win.spn_bright.stepUp()
            win.cmb_chan.setCurrentIndex(1)
            QtTest.QTest.qWait(acquire.BRIGHTNESS_SETTLE_MS + 100)
            _check("34 换回已停止的通道 2 只恢复显示，延时结束后不写入",
                   send.call_count == 5 and not win.chk_ch[2].isChecked()
                   and win.spn_bright.value() == 30 and win.lbl_gearhex.text() == "= 0x1E"
                   and sb.value() == 75 and win.lbl_slot_duration.text() == "150 ms / 档")
            win.cmb_chan.setCurrentIndex(0)
            _check("34 快速切换后保留最近已发的光强和帧数",
                   win.spn_bright.value() == 100 and sb.value() == 60 and send.call_count == 5)
            win.btn_cmd_ch2.click()
            _check("34 快捷启动通道 2 恢复 30 档和 75 帧，只发一条",
                   send.call_count == 6 and send.call_args[0][0] == build_cmd(True, 30, 2, 75)
                   and win.channel() == 2 and win.spn_bright.value() == 30 and sb.value() == 75)
            win.spn_bright.stepUp()
            win.chk_ch[2].setChecked(False)
            _check("34 关闭通道取消延迟调光", not win._bright_timer.isActive())
            win.chk_ch[2].setChecked(True)
            _check("34 开关启动保留记忆设置", send.call_count == 8
                   and send.call_args[0][0] == build_cmd(True, 30, 2, 75))
            win.btn_conn.click()
            win.btn_conn.click()
            send.reset_mock()
            win.worker.statusMsg.emit("已连接 TEST")
            _check("34 重连恢复 50 帧，仅发送一次",
                   send.call_count == 1 and send.call_args[0][0] == build_cmd(True, 50, 2, 50))
            win.spn_frames.setValue(30)
            win.start_capture("A2")
            _check("34 采集中锁定光强和每档帧数", not sb.isEnabled() and not win.spn_bright.isEnabled())
            stream = FrameStream(wire_format=WIRE_GROUPED)
            stream.set_slot_frames(2, 50)
            for cycle in range(4):
                for i, wl in enumerate([0, *acquire.WLS]):
                    # 首 10 帧过渡，第二组出现尖峰，剩余三组为相同的有效光强。
                    raw = build_grouped_frame(wl, 99999, 99999, 2) * 10
                    good = build_grouped_frame(wl, 100 + 6000 * i, 200 + 60000 * i, 2) * 10
                    spike = build_grouped_frame(wl, 400000, 400000, 2) * 10
                    win.on_frames(stream.feed(raw + good + spike + good * 2, t_host=cycle + i / 10))
            tk = win.takes[0]
            _check("34 50 帧去首 10 帧，后 4 组剔除异常，扣暗并入库",
                   tk.slot_frames == 50 and tk.complete() and tk.mean[670., 4.] == 6000
                   and tk.mean[670., 3.] == 60000 and sb.isEnabled())
            with tempfile.TemporaryDirectory() as td:
                p = Path(td) / "标定采集_50.xlsx"
                acquire.write_workbook(p, [tk])
                data = calibration_data.load_measurements(p.parent, 2, (770., 810., 850.), ["A2"], 2)
                _check("34 50 帧表可回放，保存实际档长、取样方式和光强",
                       data.burst_method == "slot50-skip10-group10-mad5" and not data.warnings
                       and data.records[0]["slot_frames"] == 50 and data.records[0]["brightness_gear"] == 50
                       and np.allclose(data.intensities["A2"][0], [120000, 12000]))
                sb.setValue(100)
                win.spn_frames.setValue(30)
                win.start_capture("A3")
                stream.set_slot_frames(2, 100)
                for cycle in range(4):
                    for i, wl in enumerate([0, *acquire.WLS]):
                        head = build_grouped_frame(wl, 99999, 99999, 2) * 40
                        tail = build_grouped_frame(wl, 100 + 6000 * i, 200 + 60000 * i, 2) * 60
                        win.on_frames(stream.feed(head + tail, t_host=4 + cycle + i / 10))
                acquire.write_workbook(p, win.takes)
                data = calibration_data.load_measurements(p.parent, 2, (770., 810., 850.), ["A3"], 2)
                _check("34 同一文件中可单独选取 100 帧记录，保持原处理方式",
                       data.burst_method == robust.BURST_METHOD and data.records[0]["slot_frames"] == 100
                       and any("--slot-frames 100" in warning for warning in data.warnings)
                       and np.allclose(data.intensities["A3"][0], [120000, 12000]))
                try:
                    calibration_data.load_measurements(p.parent, 2, (770., 810., 850.), ["A2", "A3"], 2)
                except ValueError as exc:
                    _check("34 拦截跨档长混合标定", "每档帧数" in str(exc))
                else:
                    _check("34 拦截跨档长混合标定", False)
            win.btn_conn.click()
    finally:
        win.close()

    valid = True
    for n in range(10, 201):
        skip, group = robust.burst_sizes(n)
        burst = robust.BurstAggregator(slot_frames=n)
        out = []
        stream = FrameStream(wire_format=WIRE_GROUPED)
        packet = build_grouped_frame(0, 100, 200) * n + build_grouped_frame(670, 300, 400)
        for f in stream.feed(packet):
            out.extend(burst.feed(f))
        valid &= (0 <= skip <= n - group and (n - skip) % group == 0
                  and [f.adc for f in out] == [100, 200] and all(f.sample_count == n for f in out))
    _check("34 10～200 帧逐档检查，档尾分组完整，长档不截断", valid)


def t35_online_slots():
    """在线指令、每组分档、标定检查与归档都使用同一档长。"""
    import tempfile
    from unittest.mock import patch
    from PyQt5 import QtCore, QtTest, QtWidgets
    from srs_cal import archive, online, robust
    from srs_cal.protocol import build_cmd, build_grouped_frame, STATUS_ACTIVE, STATUS_WAITING

    print("\n[35] 在线与标定采集统一档长")
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    cal = online.Calibration(dict(channel=1, wavelengths_nm=[770, 810, 850],
                                  gain_correction=[0., 0., 0.], burst_method=robust.burst_method(50),
                                  calibration_cycle_method=robust.CYCLE_METHOD),
                             wavelengths_nm=hw.DESKTOP_SRS_NM)
    with tempfile.TemporaryDirectory() as td, patch.object(online.SerialWorker, "start"), \
            patch.object(online.SerialWorker, "send") as send:
        settings = QtCore.QSettings(str(Path(td) / "online.ini"), QtCore.QSettings.IniFormat)
        win = online.OnlineWindow(cal, archive_dir=td, settings=settings)
        win.cmb_port.clear()
        win.cmb_port.addItem("TEST", "TEST")
        try:
            win.btn_conn.click()
            worker = win.worker
            sb = win.spn_slot_frames
            _check("35 打开前不发送并锁定通道和帧数",
                   not send.called and not win.cmb_chan.isEnabled() and not sb.isEnabled())
            worker.statusMsg.emit("已连接 TEST")
            worker.statusMsg.emit("已连接 TEST")
            _check("35 连接成功仅向当前通道发送一次光强 50、档长 50",
                   send.call_count == 1 and send.call_args[0][0] == build_cmd(True, 50, 1, 50)
                   and sb.isEnabled() and (sb.minimum(), sb.value(), sb.maximum()) == (10, 50, 200)
                   and "100 ms" in win.lbl_slot_duration.text()
                   and not win._bright_timer.isActive() and win.cmb_chan.isEnabled()
                   and "每档 50 帧" in win.lbl_cal.text() and "跳过前10帧" in win.lbl_cal.text()
                   and "未确认" not in win.lbl_cal.text())
            win.spn_avg.setValue(2)
            for cycle in range(4):
                for j in range(11):
                    packet = b""
                    for ch in (1, 2):
                        # 另一组点亮时给出很高的等待值，误扣等待档会使结果完全错误。
                        dark = ch * 1000
                        if j == 0:
                            packet += build_grouped_frame(0, dark, dark, ch)
                        elif j % 2 == ch % 2:
                            wl = (670, 770, 810, 850, 950)[(j - 1) // 2]
                            packet += build_grouped_frame(wl, dark + ch * 10000, dark + ch * 70000,
                                                          ch, status=STATUS_ACTIVE)
                        else:
                            packet += build_grouped_frame(0, 7000000, 7000000, ch, status=STATUS_WAITING)
                    worker.framesReady.emit(worker.stream.feed(packet * 50, t_host=cycle * 1.1 + j * .1))
            win._tick_rate()
            _check("35 两组独立分档和扣暗，未主动发指令的通道也按 50 帧计时",
                   not worker.stream.n_short_cycles and worker.stream.frames_per_cycle == 1100
                   and "2.2 s" in win.lbl_avg.text()
                   and all(win.pipes[c].last_n == 2 and not win.pipes[c]._burst.n_incomplete
                           and np.array_equal(win.pipes[c].last_I, [[70000*c, 10000*c]] * 3)
                           for c in (1, 2)))
            win._refresh()
            _check("35 两张卡片统计各自窗口和有效周期，指令仍只发给选中通道",
                   all(card.progress.value() == 2 and "2/2" in card.effective.text()
                       for card in win.cards.values()) and send.call_count == 1)
            win._stop_record()
            path = next(Path(td).glob("*.srsraw"))
            header = archive.read_header(path)
            _check("35 标定方法和在线归档一致，每通道每轮 300 个非等待物理帧",
                   header["slot_frames"] == 50 and header["frames_per_cycle"] == 300
                   and header["burst_method"] == cal.doc["burst_method"]
                   and header["cycle_method"] == robust.MEAN_CLIP_CYCLE_METHOD
                   and header["clip_policy"] == "group_mean"
                   and header["include_clipped_in_derived"] is True
                   and len(list(archive.read_records(path))) == 4400)
            win._reset()
            win._on_frames(archive.replay(path))
            _check("35 清屏保留 50 帧设置，归档回放能重新合成两组净值",
                   all(np.array_equal(win.pipes[c].last_I, [[70000*c, 10000*c]] * 3) for c in (1, 2)))
            win.cmb_chan.setCurrentIndex(1)
            win.spn_bright.selectAll()
            QtTest.QTest.keyClicks(win.spn_bright, "35")
            QtTest.QTest.keyClick(win.spn_bright, QtCore.Qt.Key_Return)
            _check("35 回车立即发送一次，换档只清掉通道 2",
                   send.call_count == 2 and send.call_args[0][0] == build_cmd(True, 35, 2, 50)
                   and not win._bright_timer.isActive() and win.pipes[1].last_n == 2
                   and win.pipes[2].last_n == 0 and win.pipes[2]._burst.slot_frames == 50)
            win.spn_bright.stepUp()
            win.chk_ch[2].setChecked(False)
            win.btn_cmd_ch2.click()
            _check("35 关闭时取消延迟调光，快捷启动记住本组光强和档长",
                   send.call_count == 4 and not win._bright_timer.isActive()
                   and [c.args[0] for c in send.call_args_list[-2:]] ==
                   [build_cmd(False, 0, 2, 50), build_cmd(True, 35, 2, 50)])

            win._start_record()
            before = win.archive
            sb.selectAll()
            QtTest.QTest.keyClicks(sb, "100")
            QtTest.QTest.keyClick(sb, QtCore.Qt.Key_Return)
            cmd = build_cmd(True, 35, 2, 100)
            _check("35 回车改帧数仅重建本通道，光强不变也轮转归档",
                   send.call_count == 5 and send.call_args.args[0] == cmd
                   and "等待写入" in win.lbl_tx.text() and not win._bright_timer.isActive()
                   and win.pipe._burst.slot_frames == win.slot_frames == 100
                   and win.pipes[1].last_n == 2 and win.archive is not before
                   and "200 ms" in win.lbl_slot_duration.text() and "跳过前40帧" in win.lbl_cal.text())
            worker.stream.set_slot_frames(2, 100)
            worker.commandWritten.emit(cmd)
            _check("35 串口完整写入后显示目标通道、光强和帧数",
                   all(t in win.lbl_tx.text() for t in ("已写入", "通道 2", "光强 35", "100 帧")))
            data = b"".join(build_grouped_frame(0, ch, 2*ch, ch) * n
                            for ch, n in ((1, 50), (2, 100)))
            worker.framesReady.emit(worker.stream.feed(data))
            win._stop_record()
            mixed = next(f for f in Path(td).glob("*.srsraw") if f != path)
            h = archive.read_header(mixed)
            stream = archive.FrameStream(wire_format=worker.stream.wire_format)
            with patch.object(archive, "FrameStream", return_value=stream), \
                    patch.object(stream, "set_slot_frames", wraps=stream.set_slot_frames) as restore:
                frames = archive.replay(mixed)
            _check("35 归档保留原单值字段，并按通道复原档长",
                   h["slot_frames"] == 100 and h["slot_frames_by_channel"]["1"] == 50
                   and h["burst_method_by_channel"]["2"] == robust.burst_method(100)
                   and len(frames) == 300 and dict(c.args for c in restore.call_args_list) ==
                   {1: 50, 2: 100, 3: 50, 4: 50})
            sb.stepDown()
            win.cmb_chan.setCurrentIndex(0)
            _check("35 切换查看取消待发帧数，恢复本通道控件",
                   not win._bright_timer.isActive() and sb.value() == win.slot_frames == 50
                   and "100 ms" in win.lbl_slot_duration.text() and send.call_count == 5)
            win.chk_ch[2].setChecked(False)
            win.chk_ch[2].setChecked(True)
            _check("35 操作另一通道开关沿用该通道的帧数",
                   [c.args[0] for c in send.call_args_list[-2:]] ==
                   [build_cmd(False, 0, 2, 100), build_cmd(True, 35, 2, 100)] and sb.value() == 50)
            win.spn_bright.setValue(31)
            sb.setValue(60)
            sb.setValue(70)
            QtTest.QTest.qWait(online.BRIGHTNESS_SETTLE_MS + 120)
            _check("35 连调光强和帧数只发最终组合，独立分档",
                   send.call_count == 8 and send.call_args.args[0] == build_cmd(True, 31, 1, 70)
                   and win.pipes[1]._burst.slot_frames == 70 and win.pipes[2]._burst.slot_frames == 100)
            win.cmb_chan.setCurrentIndex(1)
            _check("35 切回通道 2 恢复上次参数，不再下发",
                   sb.value() == 100 and win.spn_bright.value() == 35
                   and send.call_count == 8 and not win._bright_timer.isActive())
            win.btn_conn.click()
            win.btn_conn.click()
            worker.statusMsg.emit("已连接 TEST")
            win.worker.statusMsg.emit("已连接 TEST")
            _check("35 重连仅启动当前通道，恢复默认光强和帧数，丢弃原连接状态及旧窗口",
                   send.call_count == 9 and send.call_args[0][0] == build_cmd(True, 50, 2, 50)
                   and [c for c, cb in win.chk_ch.items() if cb.isChecked()] == [2]
                   and sb.value() == 50 and all(not p.last_n and not p.n_frames
                       and p._burst.slot_frames == 50 for p in win.pipes.values()))
            send.reset_mock()
            left, right = win.cards[1], win.cards[2]
            left.gear.setValue(96)
            left.frames.setValue(80)
            right.gear.setValue(85)
            QtTest.QTest.keyClick(left.frames, QtCore.Qt.Key_Return)
            _check("35 主页左卡提交到 CH1，右卡的调光计时独立",
                   send.call_count == 1 and send.call_args.args[0] == build_cmd(True, 96, 1, 80)
                   and not left.timer.isActive() and right.timer.isActive()
                   and win.channel() == 2 and win.spn_slot_frames.value() == 50)
            right.toggle.click()
            QtTest.QTest.qWait(online.BRIGHTNESS_SETTLE_MS + 100)
            _check("35 主页停止 CH2 后延迟调光不会重新启动，CH1 参数保留",
                   not right.timer.isActive() and send.call_count == 2
                   and send.call_args.args[0] == build_cmd(False, 0, 2, 50)
                   and left.frames.value() == 80 and left.gear.value() == 96)
        finally:
            win.close()

        other = online.OnlineWindow(cal, archive_dir=td, slot_frames=100, settings=settings)
        try:
            other.cmb_port.addItem("TEST", "TEST")
            other.auto_port, other.auto_gear = "TEST", 28
            send.reset_mock()
            other._autostart()
            other.worker.statusMsg.emit("已连接 TEST")
            other.btn_cmd_ch2.click()
            other.btn_cmd_stop.click()
            _check("35 指定 100 帧时各入口、处理链和标定差异提示一致",
                   [c.args[0] for c in send.call_args_list] ==
                   [build_cmd(True, 28, 1, 100), build_cmd(True, 50, 2, 100), build_cmd(False, 0, 1, 100)]
                   and all(p._burst.slot_frames == 100 for p in other.pipes.values())
                   and "跳过前40帧" in other.lbl_cal.text() and "未确认" in other.lbl_cal.text())
        finally:
            other.close()


def t36_online_mean_clipping():
    """从原始分组帧测试组均值判定、共享暗档、历史告警和严格模式。"""
    from dataclasses import replace
    from PyQt5 import QtWidgets
    from srs_cal import online, robust, protocol

    print("\n[36] 在线实验模式保留逐帧削顶证据")
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    maximum = protocol.ADC_FULL_SCALE
    minimum = -maximum - 1
    net = {0: (0, 0), 770: (1771824, 574660), 810: (1775736, 602149),
           850: (1914912, 683481)}

    def packets(wave, indices, rail=maximum):
        stream = protocol.FrameStream(wire_format=protocol.WIRE_GROUPED)
        stream.set_slot_frames(1, 50)
        frames = []
        # 第 1 轮（从 0 起）制造削顶。只改远端，四轮中间的暗档会参与两次插值。
        for cycle in range(4):
            for j, w in enumerate((0, 670, 770, 810, 850, 950)):
                near, far = net.get(w, (50000, 10000))
                status = protocol.STATUS_ACTIVE if w else protocol.STATUS_ZERO
                good = protocol.build_grouped_frame(w, far, near, 1, status=status)
                raw = good * 50
                if cycle == 1 and w == wave:
                    bad = protocol.build_grouped_frame(w, rail, near, 1, status=status)
                    raw = b"".join(bad if i in indices else good for i in range(50))
                frames.extend(stream.feed(raw, t_host=cycle * .6 + j * .1))
        return frames

    win = online.OnlineWindow()
    strict = online.OnlineWindow(mean_clip=False)
    try:
        for ui in (win, strict):
            ui.spn_avg.setValue(2)
        p = win.pipe
        partial = packets(770, [19])
        # 收齐两轮和第三轮的左暗档。等到 670 档开始，前一暗档才会封口。
        head = 2 * (2 * 6 + 2) * 50
        for ui in (win, strict):
            ui._on_frames(partial[:head])
            ui._refresh()
        _check("36 单帧触顶时实验模式保留试算，严格模式排除对应轮",
               p.last_n == 2 and p.untrusted_toi and np.isfinite(p.last_res.toi)
               and strict.pipe.last_n == 1 and strict.pipe.last_clipped_cycles == 1
               and not strict.pipe.untrusted_toi)
        _check("36 主页原始削顶告警独立显示，静默通道无历史残值",
               "0.14%" in win.cards[1].status.toolTip()
               and win.cards[2].toi.text() == "—" and win.cards[2].progress.value() == 0)
        _check("36 显示原始削顶率和红点，试算更新基线、THI 和吸收系数",
               p.last_raw_clipped == 1 and p.last_raw_samples == 720
               and "不可信" in win.lbl_sub.text() and "0.14%" in win.lbl_sub.text()
               and len(win.c_clip_ch[1].getData()[0]) == 1 and win.cells["thi_abs"].text() != "—"
               and np.isfinite(p.thi_hist[-1]) and all(np.isfinite(m[-1]) for m in p.mua_hist.values())
               and p.bl.state.n_have == 1 and not p.auc_hist)
        _check("36 试算时基线栏显示采集进度和削顶告警，悬停可查来源",
               "采集中 1/20" in win.lbl_bl.text() and "基线含削顶" in win.lbl_bl.text()
               and "770nm/4cm" in win.lbl_sub.toolTip() and "暂停" not in win.lbl_sub.text())
        p.bl.n = 2  # 缩短测试基线，第二个干净点到达时完成采集
        win.spn_avg.setValue(1)
        win._on_frames(partial[head:])
        win._refresh()
        _check("36 受影响的轮移出窗口，保留历史红点和基线、AUC 标志",
               not p.untrusted_toi and p.last_raw_clipped == 0 and p.bl.baseline is not None
               and "基线含削顶" in win.lbl_bl.text() and "AUC 含削顶" in win.lbl_auc.text()
               and "削顶" not in win.lbl_sub.toolTip()
               and list(p.untrusted_hist) == [True, False] and len(win.c_clip_ch[1].getData()[0]) == 1)
        _check("36 实验基线建立后相对量和 AUC 均有读数",
               p.last_derived is not None and all(np.isfinite(v[-1]) for v in p.d_hist.values())
               and all(label.text() != "—" for label in win.cells.values())
               and len(p.auc_hist) == 1)
        win._on_capture()
        _check("36 重抓基线不清除 AUC 记录的削顶标志",
               not p.baseline_has_clipping and p.auc_has_clipping)
        win._on_auc_reset()
        _check("36 复位 AUC 后无参考点时清除削顶标志",
               not p.auc_has_clipping and p.bl.auc.ref_toi is None)
        win.spn_avg.setValue(2)

        def replay(wave, indices, rail=maximum):
            p.reset()
            win._on_frames(packets(wave, indices, rail)[:head])
            win._refresh()

        replay(0, [13])
        _check("36 共用灭灯只计一次原始削顶，影响相邻两轮",
               p.last_raw_clipped == 1 and p.last_raw_samples == 720 and p.untrusted_toi
               and p.last_clipped_cycles == 0 and p.last_n == 2)
        p.bl.n = 2
        win._on_frames(packets(0, [13])[head:])
        win._refresh()
        _check("36 持续削顶时试算基线、相对量与 AUC 均更新",
               p.untrusted_toi and p.baseline_has_clipping and p.auc_has_clipping
               and p.last_derived is not None and np.isfinite(p.auc_hist[-1]))
        # 模拟一次低于警戒线的有限试算值，检查确实积分而非固定显示零。
        p.update_derived(replace(p.last_res, toi=p.bl.auc.threshold - 2), p.last_I, p.tb.now() + 1)
        _check("36 削顶试算值低于警戒线时能累计 AUC",
               np.isclose(p.auc_hist[-1], 2 / 60) and np.isclose(p.bl.auc.seconds, 1))
        win._on_auc_reset()
        _check("36 复位仍使用含削顶数据的参考基线时保留 AUC 警告",
               p.auc_has_clipping and p.bl.auc.seconds == 0)
        replay(0, range(10, 20), minimum)
        _check("36 卡片区分已攒满和无共同有效周期",
               win.cards[1].progress.value() == 2 and "0/2" in win.cards[1].effective.text()
               and "无共同有效周期" in win.cards[1].status.toolTip()
               and win.cards[1].toi.text() == "—")
        _check("36 共用灭灯整组触底时两轮都剔除，无试算值",
               p.last_raw_clipped == 10 and p.last_clipped_cycles == 2 and p.last_n == 0
               and np.isnan(p.last_res.toi) and win.lbl_toi.text() == "—"
               and not p.bl.state.n_have and not p.baseline_has_clipping and not p.auc_has_clipping)
        replay(810, range(30, 40))
        _check("36 亮档单组全触顶在 MAD 前判定，只排除该轮",
               p.last_clipped_cycles == 1 and not p.untrusted_toi
               and np.array_equal(p.last_keep, [True, False]))
        replay(770, range(10))
        _check("36 仅切换段削顶只提示，仍可正常计算",
               p.last_n == 2 and not p.untrusted_toi and p.last_raw_clipped == 0
               and any("仅切换段" in q.text for q in p.last_qflags))
        replay(950, range(50))
        _check("36 未参与反演的波长削顶不影响判断",
               p.last_n == 2 and not p.untrusted_toi and not p.last_raw_clipped
               and not any(q.code == "adc_clip" for q in p.last_qflags))
        agg = robust.BurstAggregator(slot_frames=50)
        old = [replace(slot, clipped_groups=None)
               for f in partial[:head] for slot in agg.feed(f)]
        p.reset()
        win._on_frames(old)
        _check("36 缺少逐组信息的旧档均值仍按原始削顶排除",
               p.last_n == 1 and p.last_clipped_cycles == 1 and not p.untrusted_toi)
    finally:
        win.close()
        strict.close()


def t37_auto_brightness():
    """用真实拆帧器、虚拟时钟和内存串口验证调光闭环。"""
    import time
    from pathlib import Path
    from tempfile import TemporaryDirectory
    from unittest.mock import patch
    from PyQt5 import QtCore, QtWidgets
    from srs_cal.auto_brightness import AutoBrightness
    from srs_cal.dual_raw_view import DualRawViewer
    from srs_cal.protocol import (ADC_FULL_SCALE, FrameStream, STATUS_WAITING, WAVELENGTHS_NM,
                                  WIRE_GROUPED, build_cmd, build_grouped_frame)

    print("\n[37] 双探测器波形窗口自动调光")
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    stream = FrameStream(wire_format=WIRE_GROUPED)
    for ch in (1, 2):
        stream.set_slot_frames(ch, 50)

    def trial(peak, *, gear=125, limit=250, with_spikes=False):
        # 写完后从完整首暗档开始。按收到下一轮 670 nm 首帧的时刻计完成轮数。
        ctrl = AutoBrightness(1, max_gear=limit, slot_frames=50)
        ctrl.on_written(gear, 0.0)
        src = FrameStream(wire_format=WIRE_GROUPED)
        src.set_slot_frames(1, 50)
        for i in range(5):
            for j, wl in enumerate((0, *WAVELENGTHS_NM)):
                adc = round(ADC_FULL_SCALE * peak) if wl else 1000
                if wl and with_spikes:
                    # 每组远端一帧触顶，其余九帧稍低，十帧均值保持目标值。
                    other = round((10 * adc - ADC_FULL_SCALE) / 9)
                    block = (build_grouped_frame(wl, ADC_FULL_SCALE, adc, 1)
                             + build_grouped_frame(wl, other, adc, 1) * 9) * 5
                else:
                    block = build_grouped_frame(wl, adc, adc, 1) * 50
                event = ctrl.feed(src.feed(block, t_host=(6 * i + j + 1) / 10))
                if event:
                    return i, event
        raise AssertionError("自动调光未返回决策")

    rounds, event = trial(.87)
    _check("37 偏亮一轮试降档", rounds == 1 and event.next_gear == 62)
    rounds, event = trial(.50)
    _check("37 偏暗两轮试升档", rounds == 2 and event.next_gear == 188)
    rounds, event = trial(.8)
    _check("37 命中目标仍需三轮锁定", rounds == 3 and event.action == "locked")
    rounds, event = trial(.80, with_spikes=True)
    _check("37 逐帧触顶不独立降档，10 帧均值 80% 可锁定",
           rounds == 3 and event.action == "locked" and "10 帧均值最高 80.0%" in event.reason)
    rounds, event = trial(.50, with_spikes=True)
    _check("37 升档和余量也按组均值判断", rounds == 2 and event.next_gear == 188)
    rounds, event = trial(.50, gear=50, limit=50)
    _check("37 达到上限仍需三轮确认", rounds == 3 and event.action == "limited")
    rounds, event = trial(.001)
    _check("37 弱光不提前升档", rounds == 3 and event.next_gear == 188)

    ctrl = AutoBrightness(1, max_gear=250, slot_frames=50)
    ctrl.on_written(125, 1.0)
    src = FrameStream(wire_format=WIRE_GROUPED)
    src.set_slot_frames(1, 50)
    clipped = build_grouped_frame(0, ADC_FULL_SCALE, 0, 1)
    waiting = build_grouped_frame(0, ADC_FULL_SCALE, 0, 1, status=STATUS_WAITING)
    lights = b"".join(build_grouped_frame(w, 30000, 30000, 1) * 50 for w in WAVELENGTHS_NM)
    dark = build_grouped_frame(0, 1000, 1000, 1)
    _check("37 写入前旧帧、首个残暗档、其他组亮灯时的等待帧不触发降档",
           ctrl.feed(src.feed(clipped * 40, t_host=.9)) is None
           and ctrl.feed(src.feed(clipped * 10 + lights, t_host=1.5)) is None
           and ctrl.feed(src.feed(dark * 50 + waiting * 50, t_host=1.7)) is None)
    negative = build_grouped_frame(670, -ADC_FULL_SCALE - 1, 0, 1)
    _check("37 同一组跨批次，前 9 帧触底不提前降档",
           ctrl.feed(src.feed(negative * 9, t_host=1.8)) is None)
    event = ctrl.feed(src.feed(negative, t_host=1.82))
    _check("37 第 10 帧到达后按负均值幅度降档", event is not None and event.next_gear == 62
           and "670 nm/4 cm" in event.reason and "10 帧均值超限" in event.reason)

    def startup(*blocks):
        # 每个块独立拆包，覆盖第 50 帧和多出的帧跨批次到达。
        control = AutoBrightness(1, max_gear=250, slot_frames=50)
        control.on_written(125, 0.)
        source = FrameStream(wire_format=WIRE_GROUPED)
        source.set_slot_frames(1, 50)
        for i, block in enumerate(blocks, 1):
            result = control.feed(source.feed(block, t_host=i * .1))
            if result:
                return i, result
        return len(blocks), None

    bright = build_grouped_frame(670, 30000, 30000, 1)
    over = build_grouped_frame(670, ADC_FULL_SCALE, 1000, 1)
    _, event = startup(clipped + dark * 49, over * 5 + negative * 5)
    _check("37 暗档孤立触顶和亮档正负互抵均不触发降档", event is None)
    near_high = build_grouped_frame(670, 1000, round(ADC_FULL_SCALE * .92), 1)
    step, event = startup(dark * 50, bright * 10 + near_high * 9, near_high)
    _check("37 同档第二组近端均值达到 92% 时降档",
           step == 3 and event is not None and event.next_gear == 62 and "670 nm/3 cm" in event.reason)
    step, event = startup(clipped * 50, dark * 50, lights, dark * 50, over * 10)
    _check("37 超长首暗档整段丢弃，下一轮 CH1 仍可削顶降档",
           step == 5 and event is not None and event.next_gear == 62 and "670 nm" in event.reason)
    step, event = startup(dark * 20 + clipped * 10 + dark * 20, waiting * 50, bright)
    _check("37 正常首暗档过曝仍降档，等待帧不计入档长",
           step == 3 and event is not None and event.next_gear == 62 and "全灭档" in event.reason)
    step, event = startup(dark * 50, bright * 50, bright, dark * 50, over * 10)
    _check("37 首个亮档多一帧也能重新对齐", step == 5 and event is not None and event.next_gear == 62)
    step, event = startup(dark * 51, lights, dark * 51)
    _check("37 连续超长不反复重试，提示异常档和帧数",
           step == 3 and event is not None and event.action == "failed"
           and "全灭档" in event.reason and "51 帧" in event.reason and "50 帧" in event.reason)
    _, event = startup(dark * 50, bright * 50, build_grouped_frame(770, 30000, 30000, 1) * 51)
    _check("37 已同步后超长仍报错", event is not None and event.action == "failed" and "770 nm" in event.reason)
    _, event = startup(dark * 50, bright * 49, build_grouped_frame(770, 30000, 30000, 1))
    _check("37 亮档缺帧仍报错", event is not None and event.action == "failed" and "缺帧" in event.reason)

    def samples(ch, net, *, dark=1000, far_dark=None, rounds=6):
        for _ in range(rounds):
            for wl in (0, *WAVELENGTHS_NM):
                adc = min(ADC_FULL_SCALE, dark + (net if wl else 0))
                far = far_dark if not wl and far_dark is not None else adc
                raw = build_grouped_frame(wl, far, adc, ch)
                clock.perf_counter.return_value += 0.1
                viewer.on_frames(stream.feed(raw * 50, t_host=clock.perf_counter()))

    def last():
        return worker.send.call_args[0][0]

    # 每次用独立的 QSettings 实例重开同一临时配置，不读写用户的偏好。
    config_dir = TemporaryDirectory()

    def make_viewer():
        path = str(Path(config_dir.name) / "viewer.ini")
        return DualRawViewer(settings=QtCore.QSettings(path, QtCore.QSettings.IniFormat))

    viewer = make_viewer()
    try:
        with patch("srs_cal.dual_raw_view.SerialWorker") as factory, \
                patch("srs_cal.dual_raw_view.time", wraps=time) as clock:
            clock.perf_counter.return_value = 100.0
            _check("37 首次默认手动，工具栏不再提供单独的自动调光按钮",
                   not viewer.chk_auto_start.isChecked() and viewer.spn_auto_max.value() == 250
                   and "首档 125" in viewer.auto_status.text()
                   and all(b.text() != "自动调光" for b in viewer.findChildren(QtWidgets.QPushButton)))
            viewer.chk_auto_start.click()
            viewer.close()
            viewer = make_viewer()
            _check("37 重开窗口恢复勾选，不主动连接", viewer.chk_auto_start.isChecked() and not factory.called)
            viewer.port.setCurrentText("TEST")
            viewer.channel.setCurrentIndex(1)
            viewer.link.click()
            worker = factory.return_value
            viewer.channel.setCurrentIndex(0)
            _check("37 等待连接时不发指令", not worker.send.called and not viewer.chk_auto_start.isEnabled())
            viewer.serial_status("已连接 TEST")
            viewer.serial_status("已连接 TEST")
            starts = [call.args[0] for call in worker.send.call_args_list]
            _check("37 连接成功仅启动 CH1、CH2 各一次，与选中的通道无关",
                   starts == [build_cmd(True, 125, ch, 50) for ch in (1, 2)]
                   and "CH2 调光中" in viewer.auto_status.text())
            samples(2, 0, dark=ADC_FULL_SCALE, rounds=2)
            _check("37 指令尚未写出时忽略旧数据", worker.send.call_count == 2)
            viewer.channel.setCurrentIndex(1)
            _check("37 调光计时包含等待写入", viewer.auto_elapsed.text() == "调光耗时 1.2 s")
            viewer.channel.setCurrentIndex(0)
            viewer._on_command_written(starts[0])
            viewer.btn_bright.click()
            _check("37 手动接管 CH1 不停灯，CH2 仍在调光",
                   worker.send.call_count == 3 and last() == build_cmd(True, 125, 1, 50)
                   and 1 not in viewer._auto and "CH2 调光中" in viewer.auto_status.text())
            viewer._on_command_written(last())
            viewer._on_command_written(starts[1])
            samples(2, 6000)
            _check("37 后台通道 2 持续偏弱时升档，不改当前通道 1",
                   worker.send.call_count == 4 and last() == build_cmd(True, 188, 2, 50)
                   and viewer.spn_bright.value() == 125)
            viewer._on_command_written(last())
            samples(2, round(ADC_FULL_SCALE * 0.8) - 1000)
            # 直接驱动单路控制器，分别验证调档、计时和异常处理。
            viewer._start_auto(1, 50)
            viewer._on_command_written(last())
            viewer.channel.setCurrentIndex(1)
            _check("37 通道 2 连续达标后锁定，切换查看不发指令",
                   worker.send.call_count == 5 and viewer.spn_bright.value() == 188
                   and "锁定" in viewer.auto_status.text() and "10 帧均值最高 80.0%" in viewer.auto_status.text())
            locked_time = viewer.auto_elapsed.text()
            samples(1, ADC_FULL_SCALE)
            _check("37 调光锁定后耗时冻结", locked_time == viewer.auto_elapsed.text()
                   and locked_time != "调光耗时 —")
            _check("37 通道 1 削顶降档不影响通道 2",
                   worker.send.call_count == 6 and last() == build_cmd(True, 62, 1, 50)
                   and viewer.spn_bright.value() == 188)
            viewer._on_command_written(last())
            samples(1, 0, dark=ADC_FULL_SCALE)
            viewer.channel.setCurrentIndex(0)
            _check("37 切回通道 1 显示累计耗时，换档未清零", viewer.auto_elapsed.text() == "调光耗时 7.2 s")
            _check("37 亮档和全灭档连续削顶，继续二分降档",
                   worker.send.call_count == 7 and last() == build_cmd(True, 31, 1, 50)
                   and 1 in viewer._auto and "全灭档" in viewer.auto_status.text())
            viewer._on_command_written(last())
            samples(1, round(ADC_FULL_SCALE * .8) - 1000)
            _check("37 暗档恢复后重新确认并锁定",
                   worker.send.call_count == 7 and "已锁定 31 档" in viewer.auto_status.text()
                   and "80.0%" in viewer.auto_status.text())
            viewer.spn_auto_max.setValue(15)
            viewer._start_auto(1, 50)
            _check("37 再次自动调光从零计时", viewer.auto_elapsed.text() == "调光耗时 0.0 s")
            start = last()
            viewer._on_command_written(start)
            clock.perf_counter.return_value += .4
            viewer._check_auto()
            _check("37 两次调档之间实时更新耗时", viewer.auto_elapsed.text() == "调光耗时 0.4 s")
            viewer.btn_bright.click()
            samples(1, 6000)
            viewer._check_auto()
            _check("37 手动接管保留调光耗时", viewer.auto_elapsed.text() == "调光耗时 0.4 s")
            _check("37 起步遵守上限，手动接管后不再自动换档",
                   start == build_cmd(True, 8, 1, 50) and worker.send.call_count == 9
                   and last() == start and 1 not in viewer._auto)
            viewer.btn_stop.click()
            _check("37 手动停止通道仍发停止指令",
                   worker.send.call_count == 10 and last() == build_cmd(False, 0, 1, 50))
            viewer._on_command_written(last())

            def measure_peak(fraction):
                viewer._on_command_written(last())
                samples(1, round(ADC_FULL_SCALE * fraction) - 1000)

            viewer.spn_auto_max.setValue(250)
            viewer._start_auto(1, 50)
            measure_peak(.501)
            _check("37 125 档偏暗时取 126～250 中点 188",
                   last() == build_cmd(True, 188, 1, 50))
            measure_peak(.87)
            _check("37 峰值过高时取 126～187 中点 156",
                   last() == build_cmd(True, 156, 1, 50))
            measure_peak(.80)
            _check("37 回调后复测 80% 锁定",
                   "已锁定" in viewer.auto_status.text() and "80.0%" in viewer.auto_status.text())

            viewer.spn_auto_max.setValue(50)
            viewer._start_auto(1, 50)
            tried = []
            for peak in (.3, .38, .43, .46, .48, .501):
                tried.append(last()[5])
                measure_peak(peak)
            _check("37 上限 50 时二分到最后一档，区分试调次数和确认轮数",
                   tried == [25, 38, 44, 47, 49, 50] and last() == build_cmd(True, 50, 1, 50)
                   and "未进入目标区间" in viewer.auto_status.text() and "50.1%" in viewer.auto_status.text()
                   and "试调 6 次" in viewer.auto_status.text() and "3 轮通过" in viewer.auto_status.text())
            viewer.spn_auto_max.setValue(21)
            viewer._start_auto(1, 50)
            for peak in (.35, .50, .60):  # 11 → 16 → 19 → 20
                measure_peak(peak)
            measure_peak(.70)
            measure_peak(1.0)
            _check("37 相邻档削顶时回退到已测合格的低档",
                   last() == build_cmd(True, 20, 1, 50))
            n = worker.send.call_count
            measure_peak(.70)
            _check("37 离散档位无法命中时在复测后保留低档，不来回调光",
                   worker.send.call_count == n and "保留 20 档" in viewer.auto_status.text())
            viewer.spn_auto_max.setValue(50)
            viewer._start_auto(1, 50)
            measure_peak(.62)
            n = worker.send.call_count
            measure_peak(.62)
            _check("37 升档无响应只退出调光",
                   worker.send.call_count == n and "未增加" in viewer.auto_status.text()
                   and 1 not in viewer._auto)

            viewer._start_auto(1, 50)
            n = worker.send.call_count
            clock.perf_counter.return_value += 2.1
            viewer._check_auto()
            _check("37 写入超时只退出本路调光",
                   worker.send.call_count == n and "写入超时" in viewer.auto_status.text()
                   and 1 not in viewer._auto and 1 not in viewer._auto_pending)
            viewer._on_command_written(last())
            samples(1, ADC_FULL_SCALE)
            _check("37 迟到的写完回调不会重启调光",
                   worker.send.call_count == n and 1 in viewer._last_write
                   and 1 not in viewer._auto)
            viewer._start_auto(1, 50)
            viewer._on_command_written(last())
            n = worker.send.call_count
            clock.perf_counter.return_value += 1.1
            viewer._check_auto()
            _check("37 通道超时只退出调光",
                   worker.send.call_count == n and "通道超时" in viewer.auto_status.text()
                   and 1 not in viewer._auto)

            viewer.channel.setCurrentIndex(1)
            viewer.spn_auto_max.setValue(3)
            viewer._start_auto(2, 50)
            viewer._on_command_written(last())
            samples(2, 6000, far_dark=round(ADC_FULL_SCALE * .95))
            _check("37 仅通道 2 全灭档 4 cm 超限也先降档",
                   last() == build_cmd(True, 1, 2, 50) and "全灭档 4 cm" in viewer.auto_status.text())
            viewer._on_command_written(last())
            n = worker.send.call_count
            samples(2, 6000, far_dark=ADC_FULL_SCALE)
            samples(2, 23456, rounds=1)
            _check("37 最低档仍超限时提示排查，不再调档或停灯，波形继续更新",
                   worker.send.call_count == n and "下限" in viewer.auto_status.text()
                   and "全灭档 4 cm" in viewer.auto_status.text() and 2 not in viewer._auto
                   and viewer.buffers[2].rows[-1][2] == 24456)

            # 重新连接时沿用两路各自的上限，当前查看通道不影响启动范围。
            viewer.link.click()
            stops = [call.args[0] for call in worker.send.call_args_list[n:]]
            _check("37 断开时分别请求两路停灯",
                   len(stops) == 2 and set(stops) == {build_cmd(False, 0, ch, 50) for ch in (1, 2)})
            for cmd in stops:
                viewer._on_command_written(cmd)
            viewer.finished()
            worker.send.reset_mock()
            _check("37 断开后保留全局勾选并复位计时",
                   viewer.chk_auto_start.isChecked() and viewer.chk_auto_start.isEnabled()
                   and viewer.auto_elapsed.text() == "调光耗时 —")
            viewer.channel.setCurrentIndex(2)
            viewer.link.click()
            viewer.serial_status("已连接 TEST")
            _check("37 重连时只调光 CH1、CH2，按各自上限起步",
                   [call.args[0] for call in worker.send.call_args_list]
                   == [build_cmd(True, 25, 1, 50), build_cmd(True, 2, 2, 50)]
                   and viewer.auto_elapsed.text() == "调光耗时 —")
            viewer.finished()
            viewer.chk_auto_start.click()
            viewer.close()
            viewer = make_viewer()
            _check("37 取消勾选后重开也能恢复", not viewer.chk_auto_start.isChecked())
    finally:
        viewer.worker = None
        viewer.close()
        config_dir.cleanup()


def t38_online_auto_brightness():
    """真实拆帧、虚拟串口写回和临时配置，检查试调和正式测量的分界。"""
    import tempfile
    import time
    from unittest.mock import patch
    from PyQt5 import QtCore, QtTest, QtWidgets
    from srs_cal import archive, online
    from srs_cal.protocol import (ADC_FULL_SCALE, STATUS_WAITING, WAVELENGTHS_NM,
                                  build_cmd, build_grouped_frame)

    print("\n[38] 在线双通道自动调光")
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    with tempfile.TemporaryDirectory() as td, patch.object(online.SerialWorker, "start"), \
            patch.object(online.SerialWorker, "isRunning", return_value=True), \
            patch.object(online.SerialWorker, "stop") as stop, \
            patch.object(online.SerialWorker, "send") as send, patch.object(online, "time", wraps=time) as clock:
        clock.perf_counter.return_value = 100.0

        def window():
            settings = QtCore.QSettings(str(Path(td) / "online.ini"), QtCore.QSettings.IniFormat)
            return online.OnlineWindow(archive_dir=td, settings=settings)

        win = window()
        _check("38 首次启动不自动调光", not win.chk_auto_start.isChecked())
        win.chk_auto_start.click()
        win.cards[1].auto_max.setValue(100)
        win.cards[2].auto_max.setValue(80)
        win.close()
        win = window()
        try:
            win.spn_avg.setValue(1)
            win.cmb_port.clear()
            win.cmb_port.addItem("TEST", "TEST")
            win.cmb_chan.setCurrentIndex(2)
            win.btn_conn.click()
            worker = win.worker
            worker.statusMsg.emit("已连接 TEST")
            worker.statusMsg.emit("已连接 TEST")
            starts = [build_cmd(True, 50, 1, 50), build_cmd(True, 40, 2, 50)]
            _check("38 重开记忆两路上限，重复连接通知只启动 CH1/CH2 各一次",
                   win.chk_auto_start.isChecked() and [c.args[0] for c in send.call_args_list] == starts)

            def cycles(n, first, second):
                # 两组交替点亮。CH1 试调时每 10 帧一帧触顶，均值仍为 80%。
                for _ in range(n):
                    for j in range(11):
                        block = b""
                        for ch, fraction in ((1, first), (2, second)):
                            if not j:
                                block += build_grouped_frame(0, 1000, 1000, ch) * 50
                            elif j % 2 != ch % 2:
                                block += build_grouped_frame(0, 0, 0, ch, status=STATUS_WAITING) * 50
                            else:
                                wl = WAVELENGTHS_NM[(j - 1) // 2]
                                near = round(fraction * ADC_FULL_SCALE)
                                if ch == 1 and fraction == .8:
                                    rest = round((10 * near - ADC_FULL_SCALE) / 9)
                                    block += (build_grouped_frame(wl, 11000, ADC_FULL_SCALE, ch)
                                              + build_grouped_frame(wl, 11000, rest, ch) * 9) * 5
                                else:
                                    block += build_grouped_frame(wl, 11000, near, ch) * 50
                        clock.perf_counter.return_value += .1
                        worker.framesReady.emit(worker.stream.feed(block, t_host=clock.perf_counter()))

            cycles(1, 1., 1.)
            _check("38 写入前的超限数据不调档", send.call_count == 2 and set(win._auto) == {1, 2})
            for frame in starts:
                worker.commandWritten.emit(frame)
            cycles(4, .8, .5)
            rise = build_cmd(True, 60, 2, 50)
            _check("38 CH1 按均值锁定，CH2 升档，试调帧未进入平均窗及基线",
                   send.call_count == 3 and send.call_args.args[0] == rise and set(win._auto) == {2}
                   and all(not p.toi_hist and p.bl.baseline is None and not any(p.win.values())
                           for p in win.pipes.values()))
            worker.commandWritten.emit(rise)
            cycles(2, 71000 / ADC_FULL_SCALE, .8)
            _check("38 CH1 独立积窗，不等待 CH2 试调结束",
                   np.array_equal(win.pipes[1].last_I, [[70000, 10000]] * 3)
                   and 2 in win._auto and not any(win.pipes[2].win.values()))
            gear = win.cards[2].gear
            gear.setValue(37)
            QtTest.QTest.keyClick(gear, QtCore.Qt.Key_Return)
            _check("38 手动接管只结束本路调光", not win._auto and win.pipes[1].last_n == 1
                   and send.call_args.args[0] == build_cmd(True, 37, 2, 50))
            worker.commandWritten.emit(send.call_args.args[0])
            cycles(1, 71000 / ADC_FULL_SCALE, .8)
            win._stop_record()
            paths = list(Path(td).glob("*.srsraw"))
            headers = [archive.read_header(p) for p in paths]
            _check("38 归档保留试调原始帧并标注试调通道、正式两路光强",
                   sum(sum(1 for _ in archive.read_records(p)) for p in paths) == 8 * 1100
                   and any(set(h["auto_tuning_channels"]) == {1, 2} for h in headers)
                   and any(not h["auto_tuning_channels"] and h["gear_by_channel"] == {"1": 50, "2": 37}
                           for h in headers))

            send.reset_mock()
            win.btn_conn.click()
            stops = [build_cmd(False, 0, ch, 50) for ch in (1, 2)]
            worker.commandWritten.emit(stops[0])
            _check("38 手动接管后断开仍停两路，等待两份写入回调",
                   sorted(c.args[0] for c in send.call_args_list) == sorted(stops) and not stop.called)
            worker.commandWritten.emit(stops[1])
            _check("38 两路停灯写完才断开", win.worker is None and stop.call_count == 1)
            send.reset_mock()
            win.btn_conn.click()
            worker.statusMsg.emit("已连接 TEST")
            win.worker.statusMsg.emit("已连接 TEST")
            _check("38 重连重新试调，旧连接不再触发指令",
                   [c.args[0] for c in send.call_args_list] == starts and set(win._auto) == {1, 2}
                   and not win.pipes[1].toi_hist)
        finally:
            win.worker = None
            win._stop_record()
            win.close()


def main() -> int:
    import os

    # Windows 的 Conda 环境可能同时装有两套 Qt 插件。仅给自检选择当前环境的离屏插件。
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    platforms = Path(sys.prefix) / "Library" / "plugins" / "platforms"
    if (sys.platform == "win32" and os.environ["QT_QPA_PLATFORM"] == "offscreen"
            and "QT_PLUGIN_PATH" not in os.environ and (platforms / "qoffscreen.dll").is_file()):
        os.environ.setdefault("QT_QPA_PLATFORM_PLUGIN_PATH", str(platforms))

    print("=" * 72)
    print("srs_cal 自检 —— 新硬件 (670/770/810/850 nm, ρ=3.0/4.0 cm)")
    print(f"体模组 P3137034，12 块，认证于 {'/'.join(f'{w:.0f}' for w in phantom.CERT_WL_NM)} nm")
    print("=" * 72)
    for fn in (t1_forward_matches_reference, t2_interpolation_quality,
               t3_signal_range, t4_closed_loop, t5_interpolation_floor,
               t6_qc_catches_crosstalk, t7_why_drop_950, t8_acquisition_chain,
               t9_frame_timing, t10_raw_archive,
               t11_robust_aggregate, t12_hb_and_physics,
               t13_quality_layer, t14_dark_subtraction,
               t17_derived_quantities, t18_baseline_manager,
               t19_online_ui, t20_acquire_channel,
               t21_multichannel_pipelines, t22_decoder_standalone,
               t23_android_bundle, t24_paired_protocol, t25_filter_view,
               t26_joint_cycles, t27_serial_contract, t28_grouped_protocol, t29_grouped_waiting,
               t30_command_slots, t31_calibration_replay, t32_brightness_enter, t33_dual_means,
               t34_acquire_slots, t35_online_slots, t36_online_mean_clipping,
               t37_auto_brightness, t38_online_auto_brightness):
        fn()
    n_ok = sum(1 for _, ok in _RESULTS if ok)
    print("\n" + "=" * 72)
    print(f"{n_ok}/{len(_RESULTS)} 通过")
    for name, ok in _RESULTS:
        if not ok:
            print(f"  [未通过] {name}")
    print("=" * 72)
    return 0 if n_ok == len(_RESULTS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
