# -*- coding: utf-8 -*-
"""在线解码器 —— 连上设备，实时出 SRS 的 TOI 与派生相对量。

    python -m srs_cal.online --cal 标定_v1.json      # 用标定文件
    python -m srs_cal.online                          # CH1 / CH2 仅补偿 4 cm 相对 3 cm 的 2.136 倍增益
    python -m srs_cal.online --strict-clipping        # 按原始帧削顶剔除整轮
    python -m srs_cal.online --slot-frames 100        # 使用每档 100 帧的标定时
    python -m srs_cal.online --cal none               # 无标定，只看相对变化
    python -m srs_cal.online --simulate               # 无硬件排练

和采集程序的分工
----------------
    acquire.py      体模标定【采数据】——  离线，12 块各点一次
    calibrate_srs.py   离线体模标定，按通道产出 JSON（兼容 run_srs_v1）
    online.py       这个           ——  在线，实时反演 TOI 与派生相对量

界面
    主页    CH1 / CH2 独立读数和控制，共用 TOI 时间轴，分栏显示派生量。
    勾选启动自动调节光强后，连接时分路试调。试调帧只归档，不进入各路测量窗口。
    调试    按通道查看光强、吸收系数、基线及详细质量信息。
    时间窗可选 1 分钟 / 10 分钟 / 1 小时 / 全程，可打事件标记。

TOI 在首个滑窗收齐后每完成一轮更新一次，不依赖基线。
默认按每组均值判削顶。红点表示保留的周期有原始削顶，基线、相对量和 AUC 也参与试算。
相对量（Δ 系列、THI、AUC）需要基线：开机后自动等信号稳定再设，
也可「抓取当前」或手填 TOI。基线与 AUC 的全部判断在
`fnirs_pipeline.srs.BaselineManager`，这里只调方法、读状态。

⚠️ 当前标定的状态
    默认使用 770/810/850 nm，只补偿硬件增益。--cal 指定的标定完整替换默认补偿。

    **k/b 未标定。** 体模矩阵只能修两个探测器之间的增益失配（G），
    修不了 TOI 的绝对标度 —— 体模不含血红蛋白，测不出 SO₂ 的真值。
    所以这个程序现在给的是**趋势和相对变化**，不是可信的绝对血氧值。
    界面上会一直挂着这条提示，直到标定文件里 k/b 不是 1/0。
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from collections import deque
from pathlib import Path

import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets
# 同时装有 PySide6 时，让 pyqtgraph 沿用本窗口已经加载的 PyQt5。
import pyqtgraph as pg

_HERE = Path(__file__).resolve().parent
CAL_DIR = _HERE / "标定参数"
# 桌面端两组探头的电路增益比。仅在未指定 --cal 时使用。
GAIN_4CM_OVER_3CM = 2.136
# 手动加载旧试标定时仍检查对应的通道和波长。
TRIAL_CALS = {ch: f"标定_20261223_CH{ch}_三波长试标定.json" for ch in (1, 2)}
sys.path.insert(0, str(_HERE.parent))

from srs_cal import calibration_const as CAL             # noqa: E402
from srs_cal import hardware as hw                       # noqa: E402
from srs_cal.serial_io import (BAUDRATES, BRIGHTNESS_SETTLE_MS,    # noqa: E402
                               DEFAULT_GEAR, DEFAULT_PORT, DEFAULT_SLOT_FRAMES)
from srs_cal.workers import SerialWorker, SimWorker                # noqa: E402
from srs_cal.archive import RawArchive                   # noqa: E402
from srs_cal.auto_brightness import AutoBrightness, AUTO_MAX_GEAR, WRITE_TIMEOUT_S  # noqa: E402
from srs_cal.robust import (burst_description, burst_method, CYCLE_METHOD,  # noqa: E402
                            MEAN_CLIP_CYCLE_METHOD)
from fnirs_pipeline.srs import (AUC_REL_DROP, BASELINE_N,  # noqa: E402
                                SETTLE_MAX_REL, SETTLE_MAX_TOI_PTS,
                                SETTLE_WIN_S, BaselineManager)
from srs_cal.chpipe import ChannelPipeline, TimeBase     # noqa: E402
from srs_cal.quality import summarize, SEV_FAIL          # noqa: E402
from srs_cal.protocol import (BRIGHTNESS_DEFAULT, BRIGHTNESS_MAX,  # noqa: E402
                              BRIGHTNESS_MIN, CHANNEL_MAX, CHANNEL_MIN,
                              CHANNELS_ALL, SLOT_FRAMES_MIN, SLOT_FRAMES_MAX,
                              WIRE_LEGACY, validate_slot_frames, command_slot_frames,
                              WIRE_GROUPED, SAMPLE_RATE_HZ, grouped_cycle_seconds,
                              build_brightness, build_cmd,
                              command_fields, frames_per_cycle)

# DEFAULT_PORT / DEFAULT_GEAR 由 serial_io 统一配置。
# 两个程序共用一份，避免各改各的、悄悄跑偏。命令行 --port / --gear 可临时覆盖。

RHO = hw.RHO_CM
DEFAULT_WAVELENGTHS_NM = hw.DESKTOP_SRS_NM
# 与 liveplot.py 同一套配色。键要覆盖**全部**器件波长，不能只列当前
# 在用的几路 —— WAVELENGTHS_ACTIVE_NM 变过（810 停用又恢复），
# 按当时在用的波长写死，下次一改就 KeyError。
COLOR = {0.0: "#2a78d6", 670.0: "#d62728", 770.0: "#ff7f0e",
         810.0: "#2ca02c", 850.0: "#1f77b4", 950.0: "#999999"}
# 各采集通道在 TOI 叠图里的颜色。1 号沿用原来那个绿 —— 既有的截图、
# 文档和操作者的记忆都挂在这个颜色上，不要因为加了通道就换掉它。
CHAN_COLOR = {1: "#1a7f5a", 2: "#8e44ad", 3: "#d35400", 4: "#16a085"}
MAXPTS = 20000
REFRESH_HZ = 10
# 默认合并多少个扫描周期出一个 TOI。
#
# 旧固件 2026-10-22 由 10 改为 20，依据是 10 分钟体模静置实测（真值恒定，
#    离散全部是仪器的）。原值注释写「≈1 秒」是按早期假设的帧率写的，
#    当时每秒 0.657 周期。当前协议的窗口时长按实收帧率和活跃组数换算。
#
#      N    窗口 s   滞后 s   TOI std（插值扣暗后）
#      10    15.2     7.6      3.06
#      20    30.4    15.2      1.59   ← 取此
#      40    60.9    30.4      1.21
#      80   121.8    60.9      0.84
#
#    10→20 降 2.5 倍只付 2 倍滞后；20→40 只再降 1.3 倍却又付 2 倍滞后。
#    拐点在 20，且此时仪器噪声 1.59 恰好等于 v5 标定自身的块间离散
#    （±1.59 %O₂）—— 再往下降，瓶颈就不是它了。
#
#    滑动窗口：加大 N **不降低出点率**，代价只是滞后（约 N/2 个周期）。
DEFAULT_AVG = hw.DESKTOP_AVG_CYCLES
# 基线攒多少个点（BASELINE_N）及其理由已移到 fnirs_pipeline/srs.py，
# 与 BaselineManager 放在一起 —— 安卓端拿到的是同一个数。
#
# 时间窗选项。2026-10-26 前固定 60 s：看得清逐点抖动，但基线漂移与 AUC
# 是几十分钟到几小时的量，60 s 窗里根本看不出来。BRS-100 的窗口可设、
# 可回看整段（说明书 p35）。历史本来就留着（MAXPTS 2 万点 ≈ 8.5 小时）。
SPAN_CHOICES = (("1 分钟", 60.0), ("10 分钟", 600.0),
                ("1 小时", 3600.0), ("全程", None))
DEFAULT_SPAN_IDX = 1


def _mmss(seconds: float) -> str:
    s = int(round(seconds))
    return f"{s // 60:02d}:{s % 60:02d}"


class Calibration:
    """单通道反演配置。硬件补偿、文件标定和 G=0 三种模式互斥。"""

    def __init__(self, doc: dict | None = None, *,
                 wavelengths_nm: np.ndarray = hw.WAVELENGTHS_ACTIVE_NM) -> None:
        self.doc = doc or {}
        self.hardware_ratio: float | None = None
        self.channel = self.doc.get("channel", CAL.CAL_CHANNEL)
        if type(self.channel) is not int or not CHANNEL_MIN <= self.channel <= CHANNEL_MAX:
            raise ValueError("标定文件通道号无效")
        self.wavelengths_nm = np.asarray(wavelengths_nm, dtype=float)
        self.wl_error = ""           # 波长集不匹配时的说明，空串表示通过
        self.gain = (np.asarray(doc["gain_correction"], float)
                     if doc and "gain_correction" in doc else None)
        if self.gain is not None:
            self.wl_error = self._check_wavelengths(doc)
            if self.wl_error:
                # ⚠️ 不匹配时**拒绝加载**，退化为未标定，而不是带病运行。
                self.gain = None
        # 标定文件里的暗只是留档（键名已改为 dark_level_archive_only）。
        # 在线一律用设备每周期的暗时隙 —— 静态暗几秒就过期。
        self.dark = None
        self.k = float(doc.get("k", 1.0)) if doc else 1.0
        self.b = float(doc.get("b", 0.0)) if doc else 0.0

    @classmethod
    def hardware_only(cls, channel: int) -> "Calibration":
        # compute_toi 使用 slope - G。等价于在扣暗后将远端净光强除以增益比，
        # 保留原 ADC 计数供质量检查，不再叠加仿体 G。
        ratio = GAIN_4CM_OVER_3CM
        g = -np.log10(ratio) / (RHO[1] - RHO[0])
        wl = DEFAULT_WAVELENGTHS_NM
        cal = cls({"channel": channel, "version": f"hardware-gain-{ratio:g}",
                   "wavelengths_nm": wl.tolist(), "rho_cm": RHO.tolist(),
                   "gain_correction": [float(g)] * len(wl)}, wavelengths_nm=wl)
        cal.hardware_ratio = ratio
        return cal

    def _check_wavelengths(self, doc: dict) -> str:
        """逐项验证波长，确保每个增益用到对应的反演波长。"""
        cal_wl = doc.get("wavelengths_nm")
        if cal_wl is None:
            return "标定文件缺 wavelengths_nm 字段，无法确认波长集"
        cal = [float(x) for x in cal_wl]
        cur = self.wavelengths_nm.tolist()
        if len(cal) != len(cur):
            return (f"波长数不符：标定 {len(cal)} 路 {cal}，"
                    f"在线反演使用 {len(cur)} 路 {cur}")
        bad = [(a, b) for a, b in zip(cal, cur)
               if not np.isclose(a, b, atol=1e-6, rtol=0)]
        if bad:
            return (f"波长集不符：标定 {cal}，在线反演使用 {cur}"
                    f"　（差异处 {bad}）")
        if self.gain.shape != (len(cur),):
            return f"gain_correction 形状 {self.gain.shape} 与波长数 {len(cur)} 不符"
        if not np.isfinite(self.gain).all():
            return "gain_correction 含非有限值"
        return ""

    @property
    def calibrated(self) -> bool:
        return self.gain is not None

    @property
    def kb_set(self) -> bool:
        return self.k != 1.0 or self.b != 0.0

    def banner(self) -> tuple[str, bool]:
        """(提示文字, 是否可放心用)。"""
        if self.hardware_ratio is not None:
            return (f"通道 {self.channel} 仅补偿硬件增益（4 cm / 3 cm = {self.hardware_ratio:g} 倍）"
                    " · 未使用仿体修正 · k/b 未标定，仅看趋势", False)
        if self.wl_error:
            # 波长集不符是**配置错误**，不是「忘了给标定」，措辞要分开。
            return (f"❌ 标定已拒绝加载：{self.wl_error}　"
                    f"→ 现按未标定运行（G=0），读数只能看相对变化。"
                    "请换成与在线反演波长匹配的标定文件。",
                    False)
        if not self.calibrated:
            return ("⚠ 未加载标定：G(λ)=0、暗电平=0。读数只能看**相对变化**，"
                    "绝对值无意义。用 --cal 指定标定文件。", False)
        c = self.doc.get("caveats", [])
        sd = self.doc.get("expected_toi_sd_pct")
        head = f"通道 {self.channel} 标定 {self.doc.get('version','?')}（{self.doc.get('created','?')}）"
        if 950 in self.wavelengths_nm:
            head += "　⚠ 950 nm 仅作实验对照"
        if sd:
            head += f"　体模换块推算 TOI 波动 ±{sd:.1f} %O₂"
        if not self.kb_set:
            head += "　⚠ k/b 未标定 → **不是绝对血氧值**，只看趋势"
        return (head + ("　｜ " + "；".join(c[:2]) if c else ""), self.kb_set)

    @staticmethod
    def load(path: Path) -> "Calibration":
        doc = json.loads(path.read_text(encoding="utf-8-sig"))
        if not isinstance(doc, dict):
            raise ValueError(f"标定文件 {path.name} 格式错误")
        wavelengths_nm = hw.srs_wavelengths(doc.get("wavelengths_nm", []))
        if path.name in TRIAL_CALS.values() and not np.array_equal(wavelengths_nm, DEFAULT_WAVELENGTHS_NM):
            raise ValueError(f"试标定文件 {path.name} 波长与桌面默认配置不匹配")
        if not np.array_equal(doc.get("rho_cm", RHO), RHO):
            raise ValueError(f"标定文件 {path.name} 源探距离不匹配")
        cal = Calibration(doc, wavelengths_nm=wavelengths_nm)
        if path.name in TRIAL_CALS.values() and TRIAL_CALS.get(doc.get("channel")) != path.name:
            raise ValueError(f"{path.name} 内的标定通道号不符")
        if not np.isfinite([cal.k, cal.b]).all():
            raise ValueError(f"标定文件 {path.name} 的 k/b 非有限值")
        if not cal.calibrated:
            raise ValueError(
                f"标定文件 {path.name}：{cal.wl_error or '缺少 gain_correction'}。"
                "拒绝加载。")
        return cal


class ChannelCard(QtWidgets.QFrame):
    """固定通道的采集控件和读数。主窗口负责下发指令，卡片只读流水线。"""

    def __init__(self, ch: int, parent):
        super().__init__(parent)
        self.ch = ch
        self.color = CHAN_COLOR[ch]
        self.setObjectName("channelCard")
        self.setStyleSheet(f"""
            QFrame#channelCard {{ background: white; border: 1px solid #d9e1dd;
                border-top: 3px solid {self.color}; border-radius: 8px; }}
            QLabel {{ background: transparent; border: none; }}
            QLabel#unit {{ color: #53645c; font-size: 12px; }}
            QLabel#number {{ font: bold 17px 'Consolas'; color: #18231f; }}
            QProgressBar {{ border: none; background: #e9eeeb; border-radius: 3px; }}
            QProgressBar::chunk {{ background: {self.color}; border-radius: 3px; }}
        """)
        box = QtWidgets.QVBoxLayout(self)
        box.setContentsMargins(14, 9, 14, 10)
        box.setSpacing(6)
        top = QtWidgets.QHBoxLayout()
        title = QtWidgets.QLabel(f"CH{ch}")
        title.setStyleSheet(f"font: bold 19px 'Consolas'; color: {self.color}")
        top.addWidget(title)
        self.live = QtWidgets.QLabel("未连接")
        top.addWidget(self.live)
        top.addStretch()
        self.gear = QtWidgets.QSpinBox()
        self.frames = QtWidgets.QSpinBox()
        self.timer = QtCore.QTimer(self)
        self.timer.setSingleShot(True)
        self.timer.setInterval(BRIGHTNESS_SETTLE_MS)
        self.timer.timeout.connect(self._send)
        for title, spin, source in (("光强", self.gear, parent.spn_bright),
                                    ("每档", self.frames, parent.spn_slot_frames)):
            spin.setRange(source.minimum(), source.maximum())
            spin.setValue(source.value())
            spin.setToolTip(source.toolTip() + f"\n仅对 CH{ch} 生效，提交参数会启动该通道。")
            spin.setKeyboardTracking(False)
            spin.valueChanged.connect(lambda _: self.timer.start())
            spin.lineEdit().returnPressed.connect(self._send)
            top.addWidget(QtWidgets.QLabel(title))
            top.addWidget(spin)
        self.frames.setSuffix(" 帧")
        self.toggle = QtWidgets.QPushButton("启动")
        self.toggle.setToolTip(f"仅启停 CH{ch}，实际状态以串口回传为准")
        self.toggle.clicked.connect(self._toggle)
        top.addWidget(self.toggle)
        box.addLayout(top)

        self.auto_row = QtWidgets.QWidget()
        auto = QtWidgets.QHBoxLayout(self.auto_row)
        auto.setContentsMargins(0, 0, 0, 0)
        self.auto_max = QtWidgets.QSpinBox()
        self.auto_max.setRange(1, BRIGHTNESS_MAX)
        self.auto_max.setSuffix(" 档")
        self.auto_max.setToolTip(f"CH{ch} 自动调光上限，按设备实测允许范围设置。手动调光不受此限制。")
        limit_key = f"auto_max/{ch}"
        self.auto_max.setValue(parent._settings.value(limit_key, AUTO_MAX_GEAR, type=int))
        self.auto_max.valueChanged.connect(lambda limit: parent._save_auto(limit_key, limit))
        self.auto_status = QtWidgets.QLabel("连接后自动调光 · 目标 80% ± 5 个百分点")
        self.auto_status.setTextFormat(QtCore.Qt.PlainText)
        self.auto_status.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Preferred)
        auto.addWidget(QtWidgets.QLabel("调光上限"))
        auto.addWidget(self.auto_max)
        auto.addWidget(self.auto_status, 1)
        self.auto_row.setVisible(parent.chk_auto_start.isChecked())
        parent.chk_auto_start.toggled.connect(self.auto_row.setVisible)
        box.addWidget(self.auto_row)

        values = QtWidgets.QHBoxLayout()
        self.toi = QtWidgets.QLabel("—")
        self.toi.setAlignment(QtCore.Qt.AlignCenter)
        self.toi.setMinimumWidth(146)
        left = QtWidgets.QVBoxLayout()
        left.setSpacing(0)
        caption = QtWidgets.QLabel("TOI  (%)")
        caption.setAlignment(QtCore.Qt.AlignCenter)
        caption.setObjectName("unit")
        left.addWidget(caption)
        left.addWidget(self.toi)
        values.addLayout(left)
        self.metrics = {}
        grid = QtWidgets.QGridLayout()
        grid.setVerticalSpacing(0)
        grid.setHorizontalSpacing(6)
        for i, (key, name) in enumerate((
                ("hbo", "HbO (µM)"), ("hbr", "HbR (µM)"), ("thi_abs", "THI 指数 (µM)"),
                ("d_toi", "ΔTOI (百分点)"), ("thi", "THI 比值"), ("auc", "AUC (%·min)"))):
            cap = QtWidgets.QLabel(name)
            cap.setObjectName("unit")
            num = self.metrics[key] = QtWidgets.QLabel("—")
            num.setObjectName("number")
            for offset, label in enumerate((cap, num)):
                grid.addWidget(label, 2 * (i // 3) + offset, i % 3, QtCore.Qt.AlignCenter)
        values.addLayout(grid, 1)
        box.addLayout(values)

        row = QtWidgets.QHBoxLayout()
        self.count = QtWidgets.QLabel()
        self.progress = QtWidgets.QProgressBar()
        self.progress.setFixedHeight(6)
        self.progress.setTextVisible(False)
        self.effective = QtWidgets.QLabel()
        row.addWidget(self.count)
        row.addWidget(self.progress, 1)
        row.addWidget(self.effective)
        box.addLayout(row)
        self.status = QtWidgets.QLabel()
        self.status.setTextFormat(QtCore.Qt.PlainText)
        self.status.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Fixed)
        self.status.setMinimumHeight(24)
        box.addWidget(self.status)
        self.cal_label = QtWidgets.QLabel()
        self.cal_label.setObjectName("unit")
        self.cal_label.setWordWrap(True)
        box.addWidget(self.cal_label)
        self._state = None
        self.last_seen = None
        self.monitor = parent

    def sync(self):
        """取消本通道尚未下发的编辑，回填实际下发的参数。"""
        self.timer.stop()
        w = self.monitor
        with QtCore.QSignalBlocker(self.gear), QtCore.QSignalBlocker(self.frames):
            self.gear.setValue(w._gear_by_ch[self.ch])
            self.frames.setValue(w._slot_by_ch[self.ch])
        self.auto_max.setEnabled(w.worker is None)
        enabled = w.worker is not None and not w._opening and not w.simulate
        for control in (self.gear, self.frames, self.toggle):
            control.setEnabled(enabled)
        self._set_running(enabled and w.chk_ch[self.ch].isChecked())
        cal = w._cal_for(self.ch)
        if cal.hardware_ratio is not None:
            desc = f"CH{self.ch} 仅补偿硬件增益 {cal.hardware_ratio:g} 倍"
        elif not cal.calibrated:
            desc = "未加载增益标定"
        else:
            source = "共用旧标定" if self.ch != cal.channel else f"CH{self.ch} 标定"
            desc = source + "  " + cal.doc.get("created", "")[:10]
            if not w.simulate and cal.doc.get("burst_method") != burst_method(self.frames.value()):
                desc += " · 采样方法待核对"
        if not cal.kb_set:
            desc += " · k/b 未标定，仅看趋势"
        self.cal_label.setText(desc)
        self.cal_label.setToolTip(cal.banner()[0] + "\n" + "\n".join(cal.doc.get("caveats", [])))

    def _set_running(self, running):
        self._running = running
        self.toggle.setText("停止" if running else "启动")

    def _toggle(self):
        self.timer.stop()
        if self._running:
            self.monitor._on_chan_toggle(self.ch, False)
        else:
            self._send()

    def _send(self):
        self.timer.stop()
        if self.gear.isEnabled():
            self.monitor._send_cmd(build_brightness(self.gear.value(), self.ch, self.frames.value()))

    def refresh(self, pipe, need, now):
        w = self.monitor
        have = len(next(iter(pipe.win.values()))) if pipe is not None else 0
        stale = self.last_seen is not None and now - self.last_seen > 2.0
        live = self.last_seen is not None and not stale
        requested = w.chk_ch[self.ch].isChecked()
        if self.toggle.isEnabled():
            self._set_running(live or requested)
        if w.worker is None and not live:
            status = "未连接"
        elif live:
            status = "回传中"
        elif not requested:
            status = "未启用"
        else:
            status = "回传中断" if stale else "等待回传"
        self.live.setText(status)
        ready = pipe is not None and have >= need and pipe.last_window == need
        res = pipe.last_res if ready and live else None
        valid = res is not None and np.isfinite(res.toi)
        self.toi.setText(f"{res.toi:.1f}" if valid else "—")
        values = {}
        if valid:
            values.update(hbo=f"{res.c_hbo * 1e6:.1f}", hbr=f"{res.c_hbr * 1e6:.1f}",
                          thi_abs=f"{res.thb_uM:.1f}")
            d = pipe.last_derived
            if d is not None and pipe.bl.baseline is not None:
                values.update(d_toi=f"{d.d_toi:+.1f}", thi=f"{d.thi:.2f}")
            if pipe.bl.auc.ref_toi is not None:
                values["auc"] = f"{pipe.bl.auc.value_min:.2f}"
        for key, label in self.metrics.items():
            label.setText(values.get(key, "—"))
        self.progress.setRange(0, need)
        self.progress.setValue(have)
        self.count.setText(f"平均窗 {have}/{need}")
        self.effective.setText(f"共同有效 {pipe.last_n}/{need}" if res is not None else "共同有效 —")

        warnings = []
        state = "idle"
        if not live:
            warnings.append({"未连接": "连接串口后可采集", "未启用": "本通道未采集",
                             "回传中断": "未收到新数据，已隐藏旧读数"}.get(status, "等待设备回传"))
            if stale and requested:
                state = "warning"
        elif self.ch in w._auto:
            warnings.append("自动调光中，完成后开始积累平均窗")
        elif self.ch in w._pending:
            warnings.append("等待指令写入串口")
        elif res is None:
            cps = w._cycles_per_s(self.ch)
            eta = f" · 约剩 {(need - have) / cps:.0f} 秒" if cps and have < need else ""
            warnings.append(("等待首个完整周期" if not have else "正在积累平均窗") + eta)
            stream = getattr(w.worker, "stream", None)
            if getattr(stream, "wire_format", None) == WIRE_GROUPED:
                mismatch = stream.slot_warning(self.ch)
                if mismatch:
                    warnings = [mismatch]
                    state = "error"
        else:
            state = "ok"
            if not valid:
                warnings.append("TOI 无效" if pipe.last_n else "TOI 无效 · 无共同有效周期")
                state = "error"
            if pipe.last_raw_clipped:
                warnings.append(f"ADC 削顶 {pipe.last_raw_clipped / pipe.last_raw_samples:.2%}")
            if pipe.untrusted_toi and valid:
                warnings.append("读数不可信")
            if pipe.baseline_has_clipping or pipe.auc_has_clipping:
                warnings.append("基线或 AUC 含削顶数据")
            if pipe._derived_err:
                warnings.append("派生量异常")
            if not warnings:
                note = summarize(pipe.last_qflags)
                if note:
                    warnings.append(note[2:])
            if warnings and state == "ok":
                state = "error" if any(q.severity == SEV_FAIL for q in pipe.last_qflags) else "warning"
            if valid and pipe.bl.baseline is None:
                st = pipe.bl.state
                warnings.append(f"基线 {st.n_have}/{st.n_need}")
            if valid and not warnings:
                warnings.append(f"基线 TOI {pipe.bl.baseline.toi:.1f}%")
        if live and pipe is not None and pipe._starved:
            warnings.insert(0, "上一轮缺档")
            state = "error"
        message = " · ".join(warnings)
        details = summarize(pipe.last_qflags) if pipe is not None and res is not None else ""
        self.status.setToolTip(message + ("\n" + details if details else ""))
        if state != self._state:
            fg, bg = {"idle": ("#53645c", "#eef2f0"), "ok": ("#176244", "#edf8f2"),
                      "warning": ("#875005", "#fff4d9"), "error": ("#b42327", "#fff0ef")}[state]
            self.status.setStyleSheet(f"color:{fg};background:{bg};border-radius:4px;padding:2px 7px")
            color = fg if state == "error" else self.color
            self.toi.setStyleSheet(f"font: bold 48px 'Consolas'; color: {color}")
            self._state = state
        self.status.setText(self.status.fontMetrics().elidedText(
            message, QtCore.Qt.ElideRight, max(16, self.status.width() - 16)))


class OnlineWindow(QtWidgets.QWidget):
    def __init__(self, cal: Calibration | None = None, simulate: bool = False,
                 archive_dir=None, *, extra_calibrations=(),
                 slot_frames: int = DEFAULT_SLOT_FRAMES, mean_clip: bool = True,
                 settings: QtCore.QSettings | None = None, fixed_start: bool = False) -> None:
        super().__init__()
        # 连口时使用统一的初始档长。之后光强、档长都按通道独立设置。
        self._default_slot = validate_slot_frames(slot_frames)
        self._slot_by_ch = dict.fromkeys(CHANNELS_ALL, self._default_slot)
        self._opening = False
        self._settings = settings if settings is not None else QtCore.QSettings("fNIRS", "online")
        self._initial_auto = not (simulate or fixed_start) and self._settings.value("auto_start", False, type=bool)
        self._auto_session = False
        self._auto: dict[int, AutoBrightness] = {}
        self._auto_started: dict[int, float] = {}
        # 同路手动接管时可能还有试调指令排队，按写出顺序确认，不能只比较档位。
        self._pending: dict[int, deque] = {}
        self._written_gears: dict[int, int] = {}
        self._stop_timer = QtCore.QTimer(self)
        self._stop_timer.setSingleShot(True)
        self._stop_timer.timeout.connect(lambda: self._finish_disconnect("停灯指令写入超时，请检查设备"))
        self._close_after_stop = False
        if cal is None:
            cal = Calibration.hardware_only(1)
            extra_calibrations = (Calibration.hardware_only(2), *extra_calibrations)
        self.cal = cal
        self.calibrations = {cal.channel: cal}
        for other in extra_calibrations:
            if other.channel in self.calibrations:
                raise ValueError(f"通道 {other.channel} 重复指定标定")
            if not np.array_equal(other.wavelengths_nm, cal.wavelengths_nm):
                raise ValueError("同一在线窗口的各通道须使用相同波长组合")
            self.calibrations[other.channel] = other
        # 旧版不带通道号的单文件沿用共用模式。明确标了通道的文件仅用于对应探头。
        self._share_legacy = "channel" not in cal.doc and len(self.calibrations) == 1
        self._uncalibrated = Calibration(wavelengths_nm=cal.wavelengths_nm)
        self.simulate = simulate
        self.mean_clip = mean_clip and not simulate
        # 归档落点。None = 用 archive.DEFAULT_DIR。
        # 可配置是医疗设备的基本要求：换盘、指定数据区、测试时隔离。
        self.archive_dir = archive_dir
        self.worker: QtCore.QThread | None = None
        self.archive: RawArchive | None = None
        # 几何参数随通道建在 _pipe_for。静态暗值仅留档，在线始终动态扣暗。
        # 各通道共享的时间原点 —— 多通道的曲线要能叠在一张图上比左右差异。
        self.tb = TimeBase()
        # 通道号 → 该通道的测量流水线。**以回传为准**：见到哪个通道的帧
        # 就给它建一条（_on_frames 里），不按我们下发过什么建。
        # 这里先建默认通道的那条，使单通道行为与改造前完全一致。
        self.pipes: dict[int, ChannelPipeline] = {}
        self._view_ch = cal.channel
        # 工具栏「平均」的当前值。新建的流水线要按它开窗口，否则后来
        # 出现的通道会用默认长度，两条曲线的平滑程度不一样。
        self._need_ui = DEFAULT_AVG
        self._pipe_for(self._view_ch)
        # 通道校验：**以回传为准**。下发了 byte6 不等于设备真的切了 ——
        # 2026-10-28 实测：下发通道 2，292 帧回来 byte10 全是 01，
        # 且十路读数与通道 1 相差都在 ±1% 内（就是两次采集的正常起伏）。
        # 所以不能拿「我发过」当「它切了」，只认数据帧自己标的通道号。
        self._n_chan_ok = 0
        self._n_chan_bad = 0
        self._chan_seen: set = set()
        self._frames = 0
        self._last_frames = 0
        self._fps = 0.0
        # 事件标记：(数据时刻, 文字)。界面上画竖线，并写到归档旁的 .events.csv
        # **全局**，不按通道分 —— 按一次标记是操作者的一个动作，
        # 那条竖线应该画在所有通道的图上。
        self.events: list[tuple[float, str]] = []
        self._event_lines: list = []
        self._build()
        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._check_auto)
        self._timer.timeout.connect(self._refresh)
        self._timer.start(int(1000 / REFRESH_HZ))
        self._rate = QtCore.QTimer(self)
        self._rate.timeout.connect(self._tick_rate)
        self._rate.start(1000)

    # ------------------------------------------------------------------
    # 通道流水线
    # ------------------------------------------------------------------
    # 2026-10-29：测量态从本类搬进了 ChannelPipeline（见 chpipe.py）。
    # 下面这组转发属性让**界面代码一行不用改** —— `self.toi_hist` 仍然
    # 读得到，只是读的是"当前在看的那个通道"的。这是刻意的：
    #   ① 纯搬运才好验等价（自检 t21 要逐点逐位比对改造前的输出）；
    #   ② 把通道维散成 60 个下标，漏一处就是"ch2 的数据写进 ch1 的历史"，
    #      而这种错在界面上看不出来。集中在一处反而能查。
    _FWD = ("win", "_keys", "_need", "_starved", "last_window",
            "cycle_dark", "dark_win", "_darksub", "_no_dark",
            "geom", "quality", "last_qflags", "_derived_err",
            "bl", "d_hist", "td_hist", "ta_hist", "auc_hist", "last_derived",
            "t_hist", "toi_hist", "thi_hist", "mua_hist",
            "last_I", "last_res", "last_n", "last_flags", "last_rejected",
            "_q_net", "_q_dark", "_last_used")

    def _cal_for(self, ch):
        return self.calibrations.get(ch, self.cal if self._share_legacy else self._uncalibrated)

    def _pipe_for(self, ch: int) -> ChannelPipeline:
        """取（必要时新建）某通道的流水线。

        新建的时机是**见到该通道的第一帧**，不是下发该通道的指令 ——
        延续本文件一贯的"以回传为准"：下发了不等于设备开了。
        """
        p = self.pipes.get(int(ch))
        if p is None:
            cal = self._cal_for(ch)
            geometry = hw.geometry(gain_correction=cal.gain, k=cal.k, b=cal.b,
                                   wavelengths_nm=cal.wavelengths_nm)
            p = self.pipes[int(ch)] = ChannelPipeline(
                ch, geometry, wl=cal.wavelengths_nm,
                rho=RHO, need=self._need_ui,
                kb_calibrated=cal.kb_set, timebase=self.tb,
                maxpts=MAXPTS, slot_frames=self._slot_by_ch[ch], mean_clip=self.mean_clip)
        return p

    @property
    def slot_frames(self) -> int:
        """当前查看通道的处理档长，不含输入框中尚未提交的修改。"""
        return self._slot_by_ch[self._view_ch]

    @property
    def pipe(self) -> ChannelPipeline:
        """界面当前在看的那条流水线。

        ⚠️ 必须跟着通道下拉走（`_on_channel` 改 `_view_ch`）。
           漏了这一步，界面会一直显示 1 号通道的曲线却标着别的通道号 ——
           自检 t19 的「选通道 3 却只收到通道 1 的帧 → 一个点都不出」
           就是靠这一条抓出来的。
        """
        return self._pipe_for(self._view_ch)

    def _now(self) -> float:
        """数据时刻，以第一帧为 0。还没收到帧时退回 0。"""
        return self.tb.now()

    # -- UI ----------------------------------------------------------------
    def _build_home(self, home):
        pair = QtWidgets.QHBoxLayout()
        self.cards = {ch: ChannelCard(ch, self) for ch in (1, 2)}
        for card in self.cards.values():
            pair.addWidget(card, 1)
            card.sync()
        home.addLayout(pair)
        charts = pg.GraphicsLayoutWidget()
        charts.setMinimumHeight(420)
        charts.ci.layout.setContentsMargins(4, 4, 4, 4)
        charts.ci.layout.setVerticalSpacing(4)
        charts.ci.layout.setHorizontalSpacing(12)
        home.addWidget(charts, 1)
        return charts

    def _build_trends(self, charts):
        """左右小图宽度只有 TOI 的一半，按时间范围同步，避免按屏幕坐标错位。"""
        self.trends = {}
        self.trend_plots = []
        self._trend_cache = {}
        for col, ch in enumerate(self.cards):
            curves = self.trends[ch] = {}
            for row, (label, series) in enumerate((
                    ("µM", (("d_hbo", "ΔHbO", "#ba4031"), ("d_hbr", "ΔHbR", "#226673"),
                            ("d_thb", "ΔtHb", "#53645c"))),
                    ("%", (("d_thi", "ΔTHI (%)", "#8e44ad"), ("d_toi", "ΔTOI (百分点)", "#1a7f5a"))),
                    ("%·min", (("auc", "AUC", "#b42327"),))), start=1):
                plot = charts.addPlot(row=row, col=col)
                self.trend_plots.append(plot)
                plot.showGrid(x=True, y=True, alpha=0.12)
                plot.setAutoVisible(y=True)
                plot.setMouseEnabled(x=False)
                plot.setLabel("left", f"CH{ch}  {label}", color=CHAN_COLOR[ch])
                plot.getAxis("left").setWidth(66)
                legend = "　　 ".join(f'<span style="color:{color}">━ {name}</span>'
                                     for _, name, color in series)
                plot.setTitle(legend, size="9pt")
                if row < 3:
                    plot.hideAxis("bottom")
                else:
                    plot.setLabel("bottom", "时间 (s)")
                for key, name, color in series:
                    line = plot.plot(name=name, pen=pg.mkPen(color, width=1.6))
                    line.setClipToView(True)
                    curves[key] = line
            charts.ci.layout.setColumnStretchFactor(col, 1)
        for row, weight in enumerate((5, 3, 3, 3)):
            charts.ci.layout.setRowStretchFactor(row, weight)
        self.p_toi.sigXRangeChanged.connect(self._sync_trend_range)

    def _sync_trend_range(self, _, bounds):
        for plot in self.trend_plots:
            plot.setXRange(*bounds, padding=0)

    def _refresh_home(self):
        now = time.monotonic()
        for ch, card in self.cards.items():
            p = self.pipes.get(ch)
            card.refresh(p, self.spn_avg.value(), now)
            if p is None:
                continue
            # 同一测量点会经过多次界面刷新，曲线只在历史真正变化时重画。
            stamp = (p.last_res, len(p.td_hist), len(p.ta_hist),
                     p.td_hist[-1] if p.td_hist else None,
                     p.ta_hist[-1] if p.ta_hist else None)
            old = self._trend_cache.get(ch)
            if old is not None and stamp[0] is old[0] and stamp[1:] == old[1:]:
                continue
            self._trend_cache[ch] = stamp
            curves = self.trends[ch]
            self._draw_derived(p, curves, curves["auc"])

    @staticmethod
    def _draw_derived(pipe, curves, auc_curve):
        ts = np.asarray(pipe.td_hist, dtype=float)
        for k, values in pipe.d_hist.items():
            y = np.asarray(values, dtype=float)
            curves[k].setData(ts, y * 100.0 if k == "d_thi" else y, connect="finite")
        auc_curve.setData(np.asarray(pipe.ta_hist, dtype=float),
                          np.asarray(pipe.auc_hist, dtype=float), connect="finite")

    def _build(self) -> None:
        self.setWindowTitle("在线 SRS · 双通道监测"
                            + ("（模拟器）" if self.simulate else ""))
        self.resize(1340, 940)
        self.setObjectName("onlineWindow")
        self.setStyleSheet("""
            QWidget#onlineWindow { background:#f3f5f4; color:#18231f; }
            QTabWidget::pane { border:1px solid #d9e1dd; background:#f3f5f4; }
            QTabBar::tab { padding:6px 20px; color:#53645c; }
            QTabBar::tab:selected { background:white; color:#18231f; font-weight:bold; }
            QPushButton { padding:4px 9px; border-radius:4px; background:white; border:1px solid #c8d2cd; }
            QPushButton:enabled:hover { border-color:#1a7f5a; }
            QPushButton:pressed { background:#e4eee9; }
            QPushButton:disabled { color:#85928b; }
            QSpinBox, QDoubleSpinBox, QComboBox, QLineEdit { min-height:24px; }
        """)
        pg.setConfigOption("background", "w")
        pg.setConfigOption("foreground", "k")
        root = QtWidgets.QVBoxLayout(self)

        bar = QtWidgets.QHBoxLayout()
        self.cmb_port = QtWidgets.QComboBox(); self.cmb_port.setMinimumWidth(210)
        self.cmb_port.setMaximumWidth(280)
        self.cmb_baud = QtWidgets.QComboBox(); self.cmb_baud.addItems(BAUDRATES)
        self.cmb_baud.setEditable(True)
        self.btn_refresh = QtWidgets.QPushButton("刷新")
        self.btn_conn = QtWidgets.QPushButton("连接")
        self.btn_conn.setStyleSheet("background:#233b32;color:white;font-weight:bold;padding:5px 16px")
        self.spn_avg = QtWidgets.QSpinBox()
        self.spn_avg.setRange(1, 300); self.spn_avg.setValue(DEFAULT_AVG)
        self.spn_avg.setSuffix(" 周期/点")
        self.btn_conn.setToolTip(
            f"默认只启动所选通道，光强 {DEFAULT_GEAR}、每档 {self._default_slot} 帧。\n"
            "启用自动调光后，连接时分别启动 CH1、CH2 并独立调光。")
        self.chk_auto_start = QtWidgets.QCheckBox("启动自动调节光强")
        self.chk_auto_start.setToolTip(
            "记住开关及两路上限。每次串口连接成功时分别调节 CH1 和 CH2。\n"
            "五个波长、两个距离各取 10 帧均值，亮档最高幅度目标为 75%～85%。\n"
            "亮档或全灭档均值达到 90% 时降档。试调帧仅归档，手动设置可接管本路。")
        self.chk_auto_start.setChecked(self._initial_auto)
        self.chk_auto_start.setEnabled(not self.simulate)
        self.chk_auto_start.toggled.connect(lambda on: self._save_auto("auto_start", on))
        self.spn_bright = QtWidgets.QSpinBox()
        self.spn_bright.setRange(BRIGHTNESS_MIN, BRIGHTNESS_MAX)
        self.spn_bright.setValue(BRIGHTNESS_DEFAULT)
        self.spn_bright.setSuffix(f"/{BRIGHTNESS_MAX}")
        self.spn_bright.setToolTip(
            f"光源档位 0~{BRIGHTNESS_MAX} 共 {BRIGHTNESS_MAX + 1} 档，"
            f"默认 {BRIGHTNESS_DEFAULT}。回车立即下发，连续调节在停顿 {BRIGHTNESS_SETTLE_MS} ms 后发送。\n"
            "⚠️ G(λ) 是在某个档位下标定的。换档位会不会改 LED 谱形尚未验证 ——\n"
            "   在线测量建议保持与标定时相同的档位。")
        self.spn_slot_frames = QtWidgets.QSpinBox()
        self.spn_slot_frames.setRange(SLOT_FRAMES_MIN, SLOT_FRAMES_MAX)
        self.spn_slot_frames.setSuffix(" 帧")
        self.spn_slot_frames.setValue(self.slot_frames)
        self.spn_slot_frames.setToolTip(
            f"当前通道的灭灯和五个波长共用档长（{SLOT_FRAMES_MIN}～{SLOT_FRAMES_MAX} 帧）。\n"
            f"回车立即发送，连续调节停顿 {BRIGHTNESS_SETTLE_MS} ms 后发送。\n"
            "与光强一起发送并启动本通道。更改档长会清除本通道曲线、基线和平均窗口。")
        self.lbl_slot_duration = QtWidgets.QLabel()
        self.spn_slot_frames.valueChanged.connect(self._sync_slot_duration)
        self._sync_slot_duration()
        # 光强和帧数共用一条指令，连续调节只发送一次最终组合。
        self._bright_timer = QtCore.QTimer(self)
        self._bright_timer.setSingleShot(True)
        self._bright_timer.setInterval(BRIGHTNESS_SETTLE_MS)
        self._bright_timer.timeout.connect(self._send_brightness)
        for spin in (self.spn_bright, self.spn_slot_frames):
            spin.setKeyboardTracking(False)
            spin.valueChanged.connect(lambda _value: self._bright_timer.start())
            spin.lineEdit().returnPressed.connect(self._send_brightness)
        self.cmb_chan = QtWidgets.QComboBox()
        for c in range(CHANNEL_MIN, CHANNEL_MAX + 1):
            self.cmb_chan.addItem(f"通道 {c}", c)
        self.cmb_chan.setCurrentIndex(self.cmb_chan.findData(self._view_ch))
        self.cmb_chan.setToolTip("\n".join((
            "选择 TOI 基线、警戒线及调试页的参考通道，不改变主页两张卡片。",
            "切换时不发指令。未启用自动调光时，连接成功后只启动所选通道。",
            f"各组档内采样率为 {SAMPLE_RATE_HZ:g} Hz。灭灯时各组独立回传、分别扣暗。",
            "光强和每档帧数按通道独立设置。",
            "标定只适用于对应探头。单独使用未标注通道的旧文件时沿用共用模式。")))
        self.cmb_chan.currentIndexChanged.connect(self._on_channel)
        self.lbl_chan = QtWidgets.QLabel("")
        self.lbl_chan.setWordWrap(True)
        self.lbl_chan.hide()
        self.lbl_chan.setStyleSheet("color:#8a5a00")
        # 每通道的开/关。档位沿用上面那个 spn_bright（它按"当前通道"下发，
        # 而档位本身是按通道生效的 —— 实测），这里只管启停。
        #
        # 为什么要独立的启停：通道是**累加**的，下发某通道的启动帧只会
        # "加上"它，没有任何指令能"只留这一个"。要关掉就得对它单独发
        # byte4=0x00 的停止帧。改造前界面上唯一的停止帧是硬编码的
        # 「关闭通道一」按钮，别的通道关不掉。
        self.chk_ch: dict[int, QtWidgets.QCheckBox] = {}
        self._gear_by_ch: dict[int, int] = {}
        for c in range(CHANNEL_MIN, CHANNEL_MAX + 1):
            cb = QtWidgets.QCheckBox(str(c))
            cb.setToolTip("\n".join((
                f"通道 {c} 的开/关。",
                f"  勾选 → 下发启动帧 byte4=01、byte6={c:02X}，档位用它自己的；",
                f"  取消 → 下发停止帧 byte4=00、byte6={c:02X}。",
                "",
                "⚠️ 勾上**不代表**设备真的开了 —— 右边的回传状态才算。",
                "   请以设备实际回传为准。")))
            cb.setChecked(c == self._view_ch)
            cb.toggled.connect(lambda on, ch=c: self._on_chan_toggle(ch, on))
            self.chk_ch[c] = cb
            self._gear_by_ch[c] = BRIGHTNESS_DEFAULT
        self.lbl_chan_live = QtWidgets.QLabel("")
        self.lbl_chan_live.setToolTip(
            "各通道的**回传**状态：● 在发帧　○ 静默。\n"
            "以解析出的回传通道为准，不看我们下发过什么。")
        self.lbl_avg = QtWidgets.QLabel()
        self.btn_reset = QtWidgets.QPushButton("清屏")
        self.btn_reset.setToolTip(
            "清掉**所有通道**的曲线、基线与 AUC，自动基线重新开始等稳定。")
        # ⚠️ 必须包一层 lambda。`clicked` 会把 checked(False) 当第一个实参传进去，
        #    _reset 现在有了 `channels` 形参，直接连会收到 channels=False
        #    → `for c in False` 抛 TypeError。自检 t21 盯着这条。
        self.btn_reset.clicked.connect(lambda: self._reset())
        for w in (QtWidgets.QLabel("串口"), self.cmb_port,
                  QtWidgets.QLabel("波特率"), self.cmb_baud,
                  self.btn_refresh, self.btn_conn, self.chk_auto_start):
            bar.addWidget(w)
        bar.addSpacing(10)
        # 原始归档：**默认开启**。连续监护设备出了异常必须能回看，
        # 而「忘了打开」正好发生在最需要它的时候。关闭是显式动作。
        self.chk_rec = QtWidgets.QCheckBox("原始归档")
        self.chk_rec.setChecked(True)
        self.chk_rec.setToolTip(
            "把串口来的原始帧原样落盘，供事后重放。\n"
            "目录 srs_cal/原始归档/，每小时一个文件，总量超上限自动删最旧。\n"
            "⚠️ 归档失败不会中断测量，只在这里提示。")
        self.lbl_rec = QtWidgets.QLabel("")
        self.lbl_rec.setWordWrap(True)
        self.lbl_rec.setStyleSheet("color:#888")
        bar.addWidget(self.chk_rec)
        bar.addWidget(self.lbl_rec, 1)
        self.lbl_tx = QtWidgets.QLabel()
        self.lbl_tx.setToolTip("仅表示串口驱动已写入完整指令。下位机不回读光强，请核对实际回传。")
        self.lbl_link = QtWidgets.QLabel("未连接")
        self.lbl_link.setStyleSheet("color:#888")
        link_status = QtWidgets.QVBoxLayout()
        link_status.setSpacing(1)
        link_status.addWidget(self.lbl_tx)
        link_status.addWidget(self.lbl_link)
        bar.addLayout(link_status)
        root.addLayout(bar)
        self.tabs = QtWidgets.QTabWidget()
        main, detail = QtWidgets.QWidget(), QtWidgets.QWidget()
        home, debug = QtWidgets.QVBoxLayout(main), QtWidgets.QVBoxLayout(detail)
        home.setContentsMargins(10, 8, 10, 6)
        for page, name in ((main, "主页"), (detail, "调试")):
            scroll = QtWidgets.QScrollArea()
            scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
            scroll.setWidgetResizable(True)
            scroll.setWidget(page)
            self.tabs.addTab(scroll, name)
        controls = self._build_bar2()
        controls.insertWidget(0, self.spn_avg)
        controls.insertWidget(0, QtWidgets.QLabel("平均"))
        controls.addWidget(QtWidgets.QLabel("参考 / 调试"))
        controls.addWidget(self.cmb_chan)
        controls.addWidget(self.lbl_avg)
        controls.addWidget(self.btn_reset)
        root.addLayout(controls)
        root.addWidget(self.tabs, 1)

        settings = QtWidgets.QHBoxLayout()
        self.lbl_avg.setWordWrap(True)
        for w in (QtWidgets.QLabel("启停"), *self.chk_ch.values(), self.lbl_chan_live,
                  QtWidgets.QLabel("光强"), self.spn_bright,
                  QtWidgets.QLabel("每档"), self.spn_slot_frames, self.lbl_slot_duration):
            settings.addWidget(w)
        settings.addStretch()
        settings.addWidget(self.btn_cmd_ch2)
        settings.addWidget(self.btn_cmd_stop)
        debug.addLayout(settings)
        baseline = QtWidgets.QHBoxLayout()
        for w in (QtWidgets.QLabel("本通道 TOI 基线"), self.spn_bl_toi, self.btn_bl_apply,
                  self.lbl_bl, self.lbl_auc):
            baseline.addWidget(w, 1 if w is self.lbl_bl else 0)
        debug.addLayout(baseline)
        debug.addWidget(self.lbl_chan)
        # 短按钮按当前字体留出边距，给串口状态、基线和事件名留空间。
        for btn in (self.btn_refresh, self.btn_conn, self.btn_reset,
                    self.btn_bl_apply, self.btn_mark):
            btn.setMaximumWidth(btn.fontMetrics().horizontalAdvance(btn.text()) + 28)
        self.chk_rec.toggled.connect(self._toggle_record)
        self.btn_refresh.clicked.connect(self._refresh_ports)
        self.btn_conn.clicked.connect(self._toggle_conn)
        if self.simulate:
            for w in (self.cmb_port, self.cmb_baud, self.btn_refresh, self.spn_slot_frames):
                w.setEnabled(False)

        # 标定状态横幅 —— 常驻，不可关闭
        self.lbl_cal = QtWidgets.QLabel()
        self.lbl_cal.setWordWrap(True)
        self._refresh_calibration()
        debug.addWidget(self.lbl_cal)

        # 大号读数
        mid = QtWidgets.QHBoxLayout()
        self.lbl_toi = QtWidgets.QLabel("—")
        f = QtGui.QFont("Consolas"); f.setPointSize(56); f.setBold(True)
        self.lbl_toi.setFont(f)
        self.lbl_toi.setAlignment(QtCore.Qt.AlignCenter)
        self.lbl_toi.setMinimumWidth(330)
        box = QtWidgets.QGroupBox("TOI (%)")
        bv = QtWidgets.QVBoxLayout(box)
        bv.addWidget(self.lbl_toi)
        self.lbl_sub = QtWidgets.QLabel("等待数据…")
        self.lbl_sub.setAlignment(QtCore.Qt.AlignCenter)
        self.lbl_sub.setStyleSheet("color:#666")
        self.lbl_sub.setWordWrap(True)
        bv.addWidget(self.lbl_sub)
        mid.addWidget(box, 1)
        mid.addWidget(self._build_cells(), 2)

        wavelengths_nm = self.cal.wavelengths_nm
        self.tbl = QtWidgets.QTableWidget(len(wavelengths_nm), 4)
        self.tbl.setHorizontalHeaderLabels(["I(3cm)", "I(4cm)", "斜率", "μa"])
        self.tbl.setVerticalHeaderLabels([f"{w:.0f} nm" for w in wavelengths_nm])
        self.tbl.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.tbl.horizontalHeader().setSectionResizeMode(
            QtWidgets.QHeaderView.Stretch)
        mono = QtGui.QFont("Consolas"); mono.setStyleHint(QtGui.QFont.Monospace)
        self.tbl.setFont(mono)
        self.tbl.setMinimumWidth(self.tbl.verticalHeader().width()
                                 + 4 * (self.tbl.fontMetrics().horizontalAdvance("8,388,607") + 10))
        mid.addWidget(self.tbl, 1)
        debug.addLayout(mid)
        glw = self._build_home(home)
        self.p_toi = glw.addPlot(row=0, col=0, colspan=2)
        self.p_toi.showGrid(x=True, y=True, alpha=0.14)
        self.p_toi.setLabel("left", "TOI (%)")
        self._toi_legend = None
        # 所有 TOI 共用时间轴。主页的派生量分左右两列，调试页跟随查看通道。
        self.c_toi_ch: dict[int, object] = {}
        self.c_clip_ch = {}
        for c in range(CHANNEL_MIN, CHANNEL_MAX + 1):
            cur = self.p_toi.plot(
                pen=pg.mkPen(CHAN_COLOR[c],
                             width=2 if c in self.cards else 1.6),
                name=f"TOI 通道 {c}")
            cur.setClipToView(True)
            self.c_toi_ch[c] = cur
            if self.mean_clip:
                self.c_clip_ch[c] = self.p_toi.plot(
                    pen=None, symbol="o", symbolSize=5, symbolBrush="#c33", symbolPen=None)
        # `c_toi` 保留成"当前查看通道那条" —— 既有代码与自检都按这个名字读。
        self.c_toi = self.c_toi_ch[self._view_ch]
        # 基线与 AUC 警戒线画成**数据曲线**而不是 InfiniteLine：后者不参与
        # 自动缩放，TOI 远高于警戒线时那条线会落在视野外，等于没画。
        self.c_bl_line = self.p_toi.plot(
            pen=pg.mkPen("#555555", width=1.4, style=QtCore.Qt.DashLine),
            name="查看通道基线")
        self.c_auc_line = self.p_toi.plot(
            pen=pg.mkPen("#c0392b", width=1.4, style=QtCore.Qt.DotLine),
            name=f"查看通道警戒线 ×{1 - AUC_REL_DROP:.1f}")
        # 第一个窗口攒满前画进度，而不是留一张空图 ——
        # 空图看起来是「坏了」，不是「在攒」。
        self.txt_toi = pg.TextItem(anchor=(0.5, 0.5), color="#8a5a00")
        self.p_toi.addItem(self.txt_toi)
        self._build_trends(glw)
        glw = pg.GraphicsLayoutWidget()
        glw.setMinimumHeight(700)
        debug.addWidget(glw, 1)

        # THI 绝对指数 = k·tHb，**不依赖基线**，开机就有；下面三格都要等基线。
        #
        # ⚠️ 2026-10-26 这一格加了、删了、又恢复。判据是竞品界面照片：
        #    第一张只看到「THI 2.83 / ΔTHI 1.83」，差恰为 1.00，判为归一化 → 删。
        #    第二张多出「BL 82 / rSO₂ 81」—— 病人是稳的，而 THI 2.83 若是
        #    「当前 tHb ÷ 基线 tHb」就意味着总血红蛋白涨到近 3 倍，不可能。
        #    故 THI 2.83 更可能是**绝对指数**，归一化那条恒等式是另一回事。
        #    两种读法都留在界面上，免得猜错又返工（比值在读数行，指数在这一格）。
        self.p_thi = glw.addPlot(
            row=1, col=0, title="THI　（血红蛋白指数，不依赖基线）")
        self.p_thi.showGrid(x=True, y=True, alpha=0.3)
        self.p_thi.setLabel("left", "tHb (µM)")
        self.c_thi = self.p_thi.plot(pen=pg.mkPen("#8e44ad", width=1.8))

        self.p_rel = glw.addPlot(
            row=2, col=0, title="ΔHbO / ΔHbR / ΔtHb　（SRS 绝对浓度 − 基线）")
        self.p_rel.showGrid(x=True, y=True, alpha=0.3)
        self.p_rel.setLabel("left", "Δc (µM)")
        self.p_rel.addLegend(offset=(-10, 8), labelTextSize="8pt")
        self.c_rel = {
            "d_hbo": self.p_rel.plot(pen=pg.mkPen("#d62728", width=1.8),
                                     name="ΔHbO"),
            "d_hbr": self.p_rel.plot(pen=pg.mkPen("#2a78d6", width=1.8),
                                     name="ΔHbR"),
            "d_thb": self.p_rel.plot(pen=pg.mkPen("#1a7f5a", width=1.4),
                                     name="ΔtHb"),
        }
        self.txt_rel = pg.TextItem(anchor=(0.5, 0.5), color="#8a5a00")
        self.p_rel.addItem(self.txt_rel)

        # ΔTHI 与 ΔTOI 同一格：都以 0 为中心、量级相近（%）。
        # THI 本身（基线处 = 100）在读数行里给。
        self.p_idx = glw.addPlot(row=3, col=0, title="ΔTHI / ΔTOI　（相对基线）")
        self.p_idx.showGrid(x=True, y=True, alpha=0.3)
        self.p_idx.setLabel("left", "%")
        self.p_idx.addLegend(offset=(-10, 8), labelTextSize="8pt")
        # ΔTHI 画成百分比（×100）才与 ΔTOI 的量级可比、共用一根 y 轴；
        # 读数行按 MOC400 的比值口径给（THI 1.39 / ΔTHI +0.39）。
        self.c_rel["d_thi"] = self.p_idx.plot(
            pen=pg.mkPen("#8e44ad", width=1.6), name="ΔTHI (%，=比值×100)")
        self.c_rel["d_toi"] = self.p_idx.plot(
            pen=pg.mkPen("#1a7f5a", width=1.8), name="ΔTOI (%O₂)")
        self.p_idx.addItem(pg.InfiniteLine(
            pos=0.0, angle=0, pen=pg.mkPen("#999999", width=1)))

        self.p_auc = glw.addPlot(row=4, col=0, title="AUC　（去饱和负荷）")
        self.p_auc.showGrid(x=True, y=True, alpha=0.3)
        self.p_auc.setLabel("left", "%·min")
        self.p_auc.setLabel("bottom", "时间 (s)")
        self.c_auc = self.p_auc.plot(pen=pg.mkPen("#c0392b", width=1.8))
        for c in (*self.c_rel.values(), self.c_auc, self.c_thi,
                  self.c_bl_line, self.c_auc_line):
            c.setClipToView(True)
        for p in (self.p_thi, self.p_rel, self.p_idx, self.p_auc):
            p.setXLink(self.p_toi)
        # y 轴只按**可见**时间段自动缩放 —— 否则看「1 分钟」时，
        # 一小时前的一次大波动会把 y 轴撑开，眼前的变化压成一条线。
        for p in (self.p_toi, self.p_thi, self.p_rel, self.p_idx, self.p_auc):
            p.setAutoVisible(y=True)
        self.p_mua = glw.addPlot(row=0, col=0, title="各波长 μa（反演中间量）")
        self.p_mua.showGrid(x=True, y=True, alpha=0.3)
        self.p_mua.setLabel("left", "μa (cm⁻¹)")
        self.p_mua.setLabel("bottom", "时间 (s)")
        self.p_mua.addLegend(offset=(-10, 8), labelTextSize="8pt")
        self.c_mua = {w: self.p_mua.plot(pen=pg.mkPen(COLOR[w], width=1.6),
                                         name=f"{w:.0f}")
                      for w in self.cal.wavelengths_nm}
        for c in self.c_mua.values():
            c.setClipToView(True)
        self.p_mua.setXLink(self.p_toi)
        self._refresh_home()

        self._refresh_ports()
        self._sync_avg()
        self.spn_avg.valueChanged.connect(self._sync_avg)

    # 每格：(键, 标题, 提示)。**标题必须自带限定词** ——
    # 「THI」单独出现指不清是指数还是比值，用户为此找不到读数两次。
    CELLS = (
        ("thi_abs", "THI 指数 (µM)", "k·tHb，**不依赖基线**，开机就有。\n"
                                    "k 来自 μs′ 假设，故只能叫指数、不是真浓度。"),
        ("d_hbo", "ΔHbO (µM)", "相对基线的含氧血红蛋白变化。"),
        ("d_hbr", "ΔHbR (µM)", "相对基线的脱氧血红蛋白变化。"),
        ("d_thb", "ΔtHb (µM)", "ΔHbO + ΔHbR。"),
        ("thi", "THI 比值", "当前 tHb ÷ 基线 tHb，**基线 = 1.00**。\n"
                            "这是与 MOC400 的 THI 读数同一族的量。"),
        ("d_thi", "ΔTHI", "THI − 1.00。"),
        ("d_toi", "ΔTOI (%O₂)", "当前 TOI − 基线 TOI。括号里是占基线的百分比。"),
        ("auc", "AUC (%·min)", "∫ max(警戒线 − TOI, 0) dt。\n"
                               "括号里是低于警戒线的累计时长。"),
    )

    def _build_cells(self) -> QtWidgets.QWidget:
        """带标签的读数格子。

        2026-10-26：原先是一行七项的长文本，用户两次找不到 THI。
        改成 MOC400 那样一格一个量、标题常驻 —— 扫一眼就能定位。
        """
        w = QtWidgets.QWidget()
        g = QtWidgets.QGridLayout(w)
        g.setSpacing(4)
        g.setContentsMargins(0, 0, 0, 0)
        mono = QtGui.QFont("Consolas"); mono.setPointSize(13); mono.setBold(True)
        self.cells: dict = {}
        for i, (key, title, tip) in enumerate(self.CELLS):
            fr = QtWidgets.QFrame()
            fr.setFrameShape(QtWidgets.QFrame.StyledPanel)
            fr.setToolTip(tip)
            v = QtWidgets.QVBoxLayout(fr)
            v.setSpacing(0); v.setContentsMargins(6, 3, 6, 3)
            cap = QtWidgets.QLabel(title)
            cap.setStyleSheet("color:#888;font-size:8pt")
            val = QtWidgets.QLabel("—")
            val.setFont(mono)
            val.setStyleSheet("color:#222")
            v.addWidget(cap); v.addWidget(val)
            g.addWidget(fr, i // 4, i % 4)
            self.cells[key] = val
        return w

    def _build_bar2(self) -> QtWidgets.QHBoxLayout:
        """第二行工具栏：基线 ｜ AUC ｜ 时间窗 ｜ 事件标记。

        基线与 AUC 各有各的按钮 —— 2026-10-26 前一个「校准基线」同时清 AUC，
        提示语里写着「重设会把 AUC 一并清零」，写出来了但没解决。
        MOC400 的设置页同样是两行：BL 基线、AUC 基线（各自复位）。
        """
        bar = QtWidgets.QHBoxLayout()

        # —— 基线 ——
        self.btn_capture = QtWidgets.QPushButton("抓取当前")
        self.btn_capture.setToolTip("\n".join((
            f"取之后 {BASELINE_N} 个有效点的均值"
            "作为基线，不等稳定判据。",
            "ΔHbO / ΔHbR / ΔtHb / THI / ΔTOI 全部相对它计算。",
            "",
            "开机后会自动设基线 —— 攒够点就设，**不等信号稳定**。",
            f"稳定判据（{SETTLE_WIN_S:.0f} s 内最强一路光强变化 < {SETTLE_MAX_REL:.0%}"
            f"、TOI 变化 < {SETTLE_MAX_TOI_PTS:.0f} 点）只在定基线那一刻读一次，",
            "不通过就把基线标成「未稳定」，由你决定要不要重抓。",
            "",
            "⚠️ 基线不抗漂移：SRS 为了保住绝对值不能高通，长时间监护后应重抓。",
            "   重抓**不影响 AUC**（AUC 有自己的参考点，用右边的「AUC复位」）。")))
        self.btn_capture.clicked.connect(self._on_capture)
        self.spn_bl_toi = QtWidgets.QDoubleSpinBox()
        self.spn_bl_toi.setRange(1.0, 100.0)
        self.spn_bl_toi.setDecimals(1)
        self.spn_bl_toi.setSuffix(" %")
        self.spn_bl_toi.setToolTip(
            "手填 TOI 基线（如术前已知值）。只改 TOI 基线，\n"
            "ΔHbO/ΔHbR/ΔtHb/THI 的浓度基线仍来自抓取 —— 浓度没法手填。\n"
            "所以要先有一次抓取或自动基线，才能手填。")
        self.btn_bl_apply = QtWidgets.QPushButton("应用")
        self.btn_bl_apply.clicked.connect(self._on_manual_toi)
        self.lbl_bl = QtWidgets.QLabel("基线：—")
        self.lbl_bl.setWordWrap(True)
        self.lbl_bl.setMinimumWidth(150)

        # —— AUC ——
        self.btn_auc_reset = QtWidgets.QPushButton("AUC复位")
        self.btn_auc_reset.setToolTip("\n".join((
            "AUC 清零，参考点取**当前基线的 TOI**。基线不动。",
            "",
            f"AUC = ∫ max(警戒线 − TOI, 0) dt，警戒线 = 参考 × {1 - AUC_REL_DROP:.1f}"
            f"（相对基线下 {AUC_REL_DROP:.0%}，不可改）。",
            "警戒线必须低于基线：若贴着基线，噪声负半边会被持续收进来 ——",
            "实测静止体模 10 分钟能凭空攒 662~1013 %·s。")))
        self.btn_auc_reset.clicked.connect(self._on_auc_reset)
        self.lbl_auc = QtWidgets.QLabel("警戒线：待基线")
        self.lbl_auc.setWordWrap(True)
        self.lbl_auc.setMinimumWidth(self.lbl_auc.sizeHint().width())

        # —— 时间窗 ——
        self.cmb_span = QtWidgets.QComboBox()
        for name, _ in SPAN_CHOICES:
            self.cmb_span.addItem(name)
        self.cmb_span.setCurrentIndex(DEFAULT_SPAN_IDX)
        self.cmb_span.setToolTip("曲线显示的时间范围。数据本身一直保留（约 8.5 小时）。")

        # —— 事件标记 ——
        self.txt_event = QtWidgets.QLineEdit()
        self.txt_event.setPlaceholderText("事件名（可空）")
        self.txt_event.setMinimumWidth(88)
        self.txt_event.setMaximumWidth(150)
        self.txt_event.returnPressed.connect(self._on_mark)
        self.btn_mark = QtWidgets.QPushButton("标记")
        self.btn_mark.setToolTip(
            "在当前时刻打一条竖线（如袖带充气 / 放气）。\n"
            "记录原始数据时同时写入归档旁的 <归档名>.events.csv，"
            "时刻与归档里的 t_host 同一个钟，可对齐回放。")
        self.btn_mark.clicked.connect(self._on_mark)

        # 快捷启停与各通道复选框共用相同的档长和光强设置。
        self.btn_cmd_ch2 = QtWidgets.QPushButton("启动通道2")
        self.btn_cmd_ch2.setToolTip(
            "使用通道 2 上次设置的光强和每档帧数。")
        self.btn_cmd_ch2.clicked.connect(self._on_cmd_start_ch2)
        self.btn_cmd_stop = QtWidgets.QPushButton("关闭通道一")
        self.btn_cmd_stop.setStyleSheet("color:#a33208;font-weight:bold")
        self.btn_cmd_stop.setToolTip(
            "向通道 1 发送停止帧，保留该通道的光强和每档帧数。")
        self.btn_cmd_stop.clicked.connect(self._on_cmd_stop_ch1)

        self.btn_capture.setText("抓取各路基线")
        self.btn_auc_reset.setText("各路 AUC 复位")
        for w in (self.btn_capture, self.btn_auc_reset, QtWidgets.QLabel("时间窗"),
                  self.cmb_span, self.txt_event, self.btn_mark):
            bar.addWidget(w)
        bar.addStretch()
        return bar

    def _sync_slot_duration(self) -> None:
        n = self.spn_slot_frames.value()
        self.lbl_slot_duration.setText(
            "模拟" if self.simulate else f"{1000 * n / SAMPLE_RATE_HZ:g} ms / 档")
        self.spn_avg.setToolTip("\n".join((
            "每收到一轮完整扫描，更新最近 N 个周期的滑动窗口。",
            ("实验模式下，反演波长或相邻灭灯任一组均值触顶或触底时剔除整轮。\n"
             "原始削顶率统计窗口内两端反演波长与相邻灭灯的取样段，共用灭灯只计一次。\n"
             "原始削顶的试算点也参与基线、相对量和 AUC 计算，结果可能失真。"
             if self.mean_clip else "反演波长或相邻灭灯档在取样段削顶时剔除整轮。"),
            "各反演波长、远近两端只共同平均同一批有效周期。",
            "窗口少于 4 个周期时停用 MAD，仍检查非正值和非有限值。",
            f"按每档 {n} 帧估计，单组每轮约 {grouped_cycle_seconds(1, n):g} 秒，"
            f"双组同档长共用灭灯时约 {grouped_cycle_seconds(2, n):g} 秒。"
            "首个结果还需等待下一次灭灯。")))

    def _sync_avg(self) -> None:
        """按当前通道的实测扫描周期显示窗口时长。"""
        n = self.spn_avg.value()
        cps = self._cycles_per_s()
        if cps > 0:
            self.lbl_avg.setText(f"窗口 ≈ {n / cps:.1f} s，"
                                 f"每轮 {1 / cps:.2f} s")
        else:
            st = getattr(self.worker, "stream", None)
            warning = (st.slot_warning(self.channel()) if self._fps > 0
                       and getattr(st, "wire_format", None) == WIRE_GROUPED else "")
            self.lbl_avg.setText(warning or "速率待测")

    def _n_active(self) -> int:
        """回传里还在发帧的通道数。**以回传为准**，不看我们下发过几个。"""
        st = getattr(self.worker, "stream", None)
        return getattr(st, "n_active", 1) if st is not None else 1

    def _cycles_per_s(self, ch=None) -> float:
        """按当前组的完整灭灯间隔计时，兼容有无等待帧的固件。"""
        if self._fps <= 0:
            return 0.0
        st = getattr(self.worker, "stream", None)
        version = getattr(st, "wire_format", WIRE_LEGACY)
        if version == WIRE_GROUPED:
            period = st.measured_cycle_seconds(self.channel() if ch is None else ch)
            return 1 / period if period else 0.0
        return self._fps / frames_per_cycle(self._n_active(), version)

    # -- 串口 --------------------------------------------------------------
    def _refresh_ports(self) -> None:
        """枚举串口，并把 DEFAULT_PORT 预选上（若在）。"""
        self.cmb_port.clear()
        try:
            from serial.tools import list_ports
            for p in list_ports.comports():
                self.cmb_port.addItem(f"{p.device} — {p.description}", p.device)
        except Exception:                                        # noqa: BLE001
            pass
        if self.cmb_port.count() == 0:
            self.cmb_port.addItem("未发现串口", None)
            return
        i = self.cmb_port.findData(DEFAULT_PORT)
        if i >= 0:
            self.cmb_port.setCurrentIndex(i)

    def _autostart(self) -> None:
        """启动时自动连 DEFAULT_PORT 并下发 DEFAULT_GEAR。

        ⚠️ 只在该串口**确实存在**时才动。找不到就什么都不做、只提示 ——
           不去连别的口：自动连到另一台设备上并给它下发最大光强，
           是个比"没自动连"糟糕得多的结果。
        """
        if self.simulate or self.worker is not None:
            return
        port = getattr(self, "auto_port", DEFAULT_PORT)
        if self.cmb_port.findData(port) < 0:
            self.lbl_link.setText(f"未发现 {port}，请手动选口")
            return
        i = self.cmb_port.findData(port)
        self.cmb_port.setCurrentIndex(i)
        self._toggle_conn(gear=getattr(self, "auto_gear", DEFAULT_GEAR))

    def _on_channel(self) -> None:
        """切换**查看**哪个通道。纯视角动作：不下发、不清屏。

        ⚠️ 2026-10-29 改。改造前这里会 `_send_brightness()`，而那条路
           末尾要清屏 —— 于是"看一眼 2 号再看回 1 号"会把两边的曲线**都清掉**，
           每次都得重新攒窗口。多通道同时计算的全部意义就是数据已经在后台
           算着了，切过去应该立刻就有，不该重来。

           设备控制现在归两个地方，各管各的：
             · 开/关某通道  → 工具栏的开关复选框（启动帧 / 停止帧）
             · 改光强或帧数 → 两个数值框（作用在当前查看的通道上）
        """
        self._view_ch = self.channel()
        self._refresh_calibration()
        # `c_toi` 的约定是"当前查看通道那条"，切视角时跟着换。
        self.c_toi = self.c_toi_ch[self._view_ch]
        self._show_channel_settings()
        self._sync_avg()
        self._refresh_chan_label()
        self._refresh()                  # 立刻换图，不等 10 Hz 的刷新定时器

    def _show_channel_settings(self) -> None:
        """丢弃待发送的输入。回填控件时不能触发下一次下发。"""
        self._bright_timer.stop()
        with QtCore.QSignalBlocker(self.spn_bright), QtCore.QSignalBlocker(self.spn_slot_frames):
            self.spn_bright.setValue(self._gear_by_ch[self._view_ch])
            self.spn_slot_frames.setValue(self.slot_frames)
        self._sync_slot_duration()

    def _on_chan_toggle(self, ch: int, on: bool) -> None:
        """某个通道的开/关复选框。

        勾 → 启动帧（byte4=01，档位用它自己的那个）；
        取消 → 停止帧（byte4=00，档位写 0）。
        两者都只作用在 byte6 指定的那一个通道上 —— 实测（162704）：
        停 1 号时 2 号继续流，再发启动帧 1 号恢复。
        """
        if self.worker is None:
            # 发不出去就别让复选框假装生效 —— 它会被当成"设备状态"读。
            cb = self.chk_ch[ch]
            cb.blockSignals(True)
            cb.setChecked(not on)
            cb.blockSignals(False)
            self.lbl_link.setText(f"未连接，通道 {ch} 的{'启动' if on else '停止'}指令未发送")
            return
        if ch == self.channel():
            self._show_channel_settings()
        g = self._gear_by_ch[ch] if on else 0
        self._send_cmd(build_cmd(on, g, ch, self._slot_by_ch[ch]))

    def _refresh_chan_live(self) -> None:
        """按协议层解析出的通道更新回传状态。"""
        st = getattr(self.worker, "stream", None)
        if st is None:
            self.lbl_chan_live.setText("")
            return
        seen = set(getattr(st, "channels_seen", ()))
        bits = []
        for c in range(CHANNEL_MIN, CHANNEL_MAX + 1):
            n = st.cycles_of(c) if c in seen else 0
            bits.append(f"<span style='color:{'#2a7' if n else '#bbb'}'>"
                        f"{'●' if n else '○'}{c}</span>")
        self.lbl_chan_live.setText("&nbsp;".join(bits))
        self.lbl_chan_live.setTextFormat(QtCore.Qt.RichText)

    def channel(self) -> int:
        return int(self.cmb_chan.currentData())

    def _send_brightness(self) -> None:
        """光强、档长一起提交到当前查看通道。回车提交时取消延迟重发。"""
        self._bright_timer.stop()
        if self._opening:
            return
        if self.worker is None:
            self.lbl_link.setText("未连接，光强和帧数未发送")
            return
        g, ch = self.spn_bright.value(), self.channel()
        self._send_cmd(build_brightness(g, ch, self.spn_slot_frames.value()))

    def _save_auto(self, key, value):
        self._settings.setValue(key, value)
        self._settings.sync()

    def _prepare_auto(self):
        """先验证两路参数，避免一路已启动后才发现另一路不能试调。"""
        return {
            ch: AutoBrightness(ch, max_gear=card.auto_max.value(), slot_frames=self._default_slot,
                               wavelengths=self._cal_for(ch).wavelengths_nm)
            for ch, card in self.cards.items()
        }

    def _try_gear(self, ch, gear, reason):
        self.cards[ch].auto_status.setToolTip(reason)
        self._send_cmd(build_cmd(True, gear, ch, self._auto[ch].slot_frames), auto=True)
        self._show_trial(ch, time.perf_counter())

    def _show_trial(self, ch, now):
        ctrl = self._auto[ch]
        waiting = ch in self._pending
        trial = ctrl.trials + int(waiting)
        state = "等待写入" if waiting else "调光中"
        elapsed = now - self._auto_started[ch]
        self.cards[ch].auto_status.setText(
            f"{state} · 第 {trial} 次 · {self._gear_by_ch[ch]} 档 · 耗时 {elapsed:.1f} s")

    def _finish_auto(self, ch, label, reason, *, warning=False):
        ctrl = self._auto.pop(ch)
        elapsed = time.perf_counter() - self._auto_started.pop(ch)
        status = self.cards[ch].auto_status
        status.setStyleSheet("color:#a33208" if warning else "color:#176244")
        detail = (reason if warning else
                  f"试调 {ctrl.trials} 次 · 亮档 10 帧均值最高 {ctrl.peak_fraction:.1%}")
        status.setText(f"{label} · 耗时 {elapsed:.1f} s · {detail}")
        status.setToolTip(reason)
        # 只清这一条的暗参考、滑窗、基线和 AUC。另一条可能已经开始出值。
        self._reset(channels=[ch])
        self._pipe_for(ch).quality.reset()
        self._rotate_record()

    def _check_auto(self):
        if not self._auto_session or not self._auto:
            return
        now = time.perf_counter()
        for ch, ctrl in list(self._auto.items()):
            if ch in self._pending:
                if now - self._pending[ch][0][1] > WRITE_TIMEOUT_S:
                    self._finish_auto(ch, "调光退出", "指令写入超时，请检查串口", warning=True)
                    continue
            elif event := ctrl.check_timeout(now):
                self._finish_auto(ch, "调光退出", event.reason, warning=True)
                continue
            self._show_trial(ch, now)

    def _feed_auto(self, frames):
        for ch, ctrl in list(self._auto.items()):
            if ch in self._pending:
                continue
            event = ctrl.feed(frames)
            if event is None:
                continue
            if event.action == "adjust":
                self._try_gear(ch, event.next_gear, event.reason)
            elif event.action == "failed":
                self._finish_auto(ch, "调光退出", event.reason, warning=True)
            else:
                label = "已锁定" if event.action == "locked" else "保留"
                note = "暗电平偏高，" if event.dark_warning else ""
                self._finish_auto(ch, f"{label} {event.gear} 档", note + event.reason,
                                  warning=event.dark_warning or event.action == "limited")

    def _queue_write(self, ch, frame):
        self._pending.setdefault(ch, deque()).append((frame, time.perf_counter()))
        self.worker.send(frame)

    def _command_written(self, frame: bytes) -> None:
        if self.sender() is not self.worker:
            return
        run, gear, ch = command_fields(frame)
        if ch in self._pending:
            queue = self._pending[ch]
            if frame != queue[0][0]:
                return
            queue.popleft()
            if not queue:
                del self._pending[ch]
            if self._stop_timer.isActive():
                if not self._pending:
                    self._finish_disconnect()
                return
            if run:
                self._written_gears[ch] = gear
            else:
                self._written_gears.pop(ch, None)
            self._gear_sent, self._chan_sent = gear, ch
            if ch in self._auto and ch not in self._pending:
                self._auto[ch].on_written(gear, time.perf_counter())
            self._rotate_record()
        action = f"光强 {gear}" if run else "停止"
        self.lbl_tx.setText(f"已写入 · 通道 {ch} · {action} · {command_slot_frames(frame)} 帧")
        if ch == self._view_ch:
            self._sync_avg()

    def _send_cmd(self, frame: bytes, *, auto=False) -> None:
        """发一条**已经造好**的指令帧，并走完换档位/换通道的全部善后。

        界面驱动的 `_send_brightness` 与两个固定帧按钮共用这一条路，
        否则「按钮发出去的帧」与「界面以为的状态」会分叉。
        """
        if self.worker is None or self._stop_timer.isActive():
            return
        run, g, ch = command_fields(frame)
        managed = self._auto_session and ch in self.cards
        if managed and not auto:
            self._auto.pop(ch, None)
            self._auto_started.pop(ch, None)
            status = self.cards[ch].auto_status
            status.setStyleSheet("")
            status.setText("手动调光" if run else "已请求停止")
            status.setToolTip("")
        count = command_slot_frames(frame) or self._slot_by_ch[ch]
        slot_changed = count != self._slot_by_ch[ch]
        prev = getattr(self, "_gear_sent", None)
        prev_ch = getattr(self, "_chan_sent", None)
        if managed:
            self._queue_write(ch, frame)
        else:
            self.worker.send(frame)
            self._gear_sent, self._chan_sent = g, ch
        if not self.simulate:
            self.lbl_tx.setText(f"通道 {ch} 等待写入")
        # 记住这个通道的档位 —— 切回来时档位框要显示它自己的，
        # 开/关复选框重新勾上时也要用它自己的，而不是别人的。
        # 停止帧（档位写 0）不算"这个通道的档位"，不记。
        gear_was = self._gear_by_ch.get(ch)
        if run:
            self._gear_by_ch[ch] = g
        # 清屏还是只断一刀？三种情况要分开 —— 这一条改造前是"一律清屏"，
        # 而那会把别的通道、以及只是停一下再开的通道的历史白白扔掉。
        #
        # ⚠️ 只清**这一个通道**。档位是按通道生效的（实测：对 2 号下发
        #    档位 100，1 号的 670/3cm 纹丝不动，693,722 → 674,276；
        #    对 1 号下发才掉到 342,014）。别的通道的光强没变，历史仍然有效。
        if slot_changed:
            self._slot_by_ch[ch] = count
        if slot_changed or (run and gear_was is not None and gear_was != g):
            # 档长不同，旧半档、扣暗参考、平均窗和基线都不能沿用。
            self._reset(channels=[ch])
            if slot_changed and ch == self._view_ch:
                self._refresh_calibration()
                self.lbl_avg.setText("速率待测")
        else:
            # 启停：数据本身没问题，只是中间有一段空档。
            # 留着历史、画一道断口 —— 清掉等于把"停之前是什么样"也扔了，
            # 而那恰恰是操作者停它的原因。
            self._pipe_for(ch).break_line()
        # 归档同理：换档位或换通道就开新文件，让每个归档文件的头里恰好
        # **一个**档位、**一个**通道。否则文件头记的是开始归档那一刻的值，
        # 中途改了就对不上 —— 而原始帧里**不含档位**（档位只在出站的指令帧里），
        # 事后无从还原。回传通道由协议层从数据帧中解析。
        #
        # ⚠️ 只在**真的变了**时轮转。`_send_brightness` 会被防抖定时器
        #    重复触发（同一档位也会再发一次），不加这个守卫会产生文件碎片。
        if not managed and (slot_changed or prev != g or prev_ch != ch):
            self._rotate_record()
        # 质量层的会话基线也不能跨档位沿用 —— 同样只重置这一个通道的。
        self._pipe_for(ch).quality.reset()
        # 复选框跟着这一帧走 —— 不管这帧是谁造的（档位框、固定按钮、
        # 还是复选框自己）。否则界面上的勾选与真正发出去的字节会分叉。
        cb = self.chk_ch.get(ch)
        if cb is not None:
            cb.blockSignals(True)
            cb.setChecked(run)
            cb.blockSignals(False)
        self._refresh_chan_label()
        # 自动换档不能吞掉用户正在输入、尚在防抖等待期的手动值。
        if ch in self.cards and not (auto and self.cards[ch].timer.isActive()):
            self.cards[ch].sync()
        if ch == self._view_ch and not (auto and self._bright_timer.isActive()):
            self._show_channel_settings()

    def _shortcut(self, ch: int, on: bool, name: str) -> None:
        """快捷按钮切换到目标组，复用开关的发帧逻辑。"""
        if self.worker is None:
            self.lbl_link.setText(f"未连接，「{name}」未发送")
            return
        self.cmb_chan.setCurrentIndex(self.cmb_chan.findData(ch))
        self._on_chan_toggle(ch, on)

    def _on_cmd_start_ch2(self) -> None:
        self._shortcut(2, True, "启动通道2")

    def _on_cmd_stop_ch1(self) -> None:
        self._shortcut(1, False, "关闭通道一")

    def _chan_counts(self) -> tuple[int, int]:
        """(当前查看通道收到的帧数, 其他通道收到的帧数)。

        ⚠️ 取的是**各条流水线自己的** `n_frames`，不是窗口级的累计计数。
           窗口级那两个是单通道年代的东西：切换查看通道时它们不归零
           （现在切视角不清屏了），于是会把"刚才看 1 号时收的帧"算到
           "现在看 3 号"头上，把「通道 3 无数据」说成「有 1140 帧」。
        """
        mine = self.pipe.n_frames
        other = sum(p.n_frames for c, p in self.pipes.items()
                    if c != self._view_ch)
        return mine, other

    def _refresh_calibration(self):
        cal = self._cal_for(self._view_ch)
        text, ok = cal.banner()
        if not self.simulate:
            text += f"　｜ 每档 {self.slot_frames} 帧，" + burst_description(self.slot_frames)
            text += "　｜ 实验模式 · 按组均值判削顶" if self.mean_clip else "　｜ 严格模式 · 按原始帧判削顶"
            file_cal = cal.calibrated and cal.hardware_ratio is None
            if file_cal and cal.doc.get("burst_method") != burst_method(self.slot_frames):
                text += "。标定文件未确认使用同一处理方法，TOI 可能偏移，建议重新标定。"
                ok = False
            elif file_cal and cal.doc.get("calibration_cycle_method") != CYCLE_METHOD:
                text += "。标定未确认采用同样的时间戳和轮次处理。"
                ok = False
        cfg = [flag.text for flag in self.quality.config_flags()
               if flag.code != "kb_uncalibrated"]
        if cfg:
            text += "　｜ " + "；".join(cfg)
        self.lbl_cal.setText(text)
        self.lbl_cal.setStyleSheet(
            "padding:7px;border-radius:4px;"
            + ("background:#e4f7ee;color:#0d6e4b;border:1px solid #1baf7a"
               if ok else
               "background:#fdf3e3;color:#8a5a00;border:1px solid #e0a94f;"
               "font-weight:bold"))

    def _refresh_chan_label(self) -> None:
        """通道状态。先报「收没收到」，再报标定是否适用 —— 前者更要紧。"""
        ch = self.channel()
        mine, other = self._chan_counts()
        if other and not mine:
            seen = "、".join(str(c) for c in sorted(self._chan_seen))
            self.lbl_chan.setText(
                f"✗ 通道 {ch} 无数据：收到 {other} 帧，"
                f"都标着通道 {seen} —— 该通道没有回传")
            self.lbl_chan.setStyleSheet("color:#c33;font-weight:bold")
            self.lbl_chan.show()
            return
        warning = ""
        if ch not in self.calibrations:
            warning = (f"⚠ 通道 {ch} 共用通道 {self.cal.channel} 的旧标定，仅供趋势参考"
                       if self._share_legacy and self.cal.calibrated else
                       f"⚠ 通道 {ch} 无对应标定，按 G=0 运行")
        self.lbl_chan.setText(warning)
        self.lbl_chan.setVisible(bool(warning))
        self.lbl_chan.setStyleSheet("color:#8a5a00")

    # ------------------------------------------------------------------
    # 原始归档（架构文档 R9）
    # ------------------------------------------------------------------
    def _start_record(self) -> None:
        """开始归档。失败只提示，不影响测量。"""
        if self.archive is not None or not self.chk_rec.isChecked():
            return
        try:
            kw = {} if self.archive_dir is None else {
                "directory": self.archive_dir}
            # 保留单值字段供旧版读取，另存每通道快照，便于回放不同档长。
            sent_ch = getattr(self, "_chan_sent", None)
            count = self._slot_by_ch[sent_ch or self._view_ch]
            slots = {str(ch): n for ch, n in self._slot_by_ch.items()}
            self.archive = RawArchive(**kw, meta={
                "source": "online.py",
                "cycle_method": MEAN_CLIP_CYCLE_METHOD if self.mean_clip else CYCLE_METHOD,
                "clip_policy": "group_mean" if self.mean_clip else "raw",
                "include_clipped_in_derived": self.mean_clip,
                "avg_cycles_at_start": self.spn_avg.value(),
                "burst_method": None if self.simulate else burst_method(count),
                **({} if self.simulate else {
                    "slot_frames": count,
                    "slot_frames_by_channel": slots,
                    "burst_method_by_channel": {ch: burst_method(n) for ch, n in slots.items()},
                }),
                "simulate": bool(self.simulate),
                "port": "SIM" if self.simulate else self.cmb_port.currentData(),
                "baud": None if self.simulate else self.cmb_baud.currentText(),
                # ⚠️ getattr：_gear_sent 只在发过光强指令后才存在。
                #    连上就立刻归档时它还没有，直接取会抛 AttributeError，
                #    被下面的 except 吞掉 → 归档静默不启动。
                "gear": getattr(self, "_gear_sent", None),
                # 这里记的是我们**下发**的通道号 —— 名字带 _sent 就是这个意思。
                # 实际回传通道由协议层从数据帧解析，
                # 读归档时用 archive.replay_channels()。两者可能不一致：
                # 下发了不等于设备开了，而且通道是累加的（开 2 号时 1 号还在）。
                "channel_sent": sent_ch,
                **({"gear_by_channel": {str(c): g for c, g in self._written_gears.items()},
                    "auto_tuning_channels": sorted(self._auto)} if self._auto_session else {}),
                "cal": self.cal.doc.get("version", "none"),
                "cal_by_channel": {str(ch): c.doc.get("created", c.doc.get("version"))
                                   for ch, c in self.calibrations.items()},
                "gain_correction_by_channel": {str(ch): c.gain.tolist() if c.gain is not None else None
                                               for ch, c in self.calibrations.items()},
                "shared_legacy_cal": self._share_legacy,
                "wavelengths_active_nm": self.cal.wavelengths_nm.tolist(),
                "rho_cm": [float(r) for r in RHO],
            })
        except Exception as e:                               # noqa: BLE001
            self.archive = None
            self.lbl_rec.setText(f"⚠ 归档未启动：{e}")
            self.lbl_rec.setStyleSheet("color:#c33")

    def _rotate_record(self):
        if self.archive is not None:
            self._stop_record()
            self._start_record()

    def _stop_record(self) -> None:
        if self.archive is not None:
            self.archive.close()
            self.lbl_rec.setText("已停止　" + self.archive.summary())
            self.archive = None

    def _toggle_record(self, on: bool) -> None:
        if on:
            if self.worker is not None and not self._opening:
                self._start_record()
        else:
            self._stop_record()

    def _set_opening(self, opening: bool) -> None:
        self._opening = opening
        self.chk_auto_start.setEnabled(not self.simulate and self.worker is None)
        self.spn_slot_frames.setEnabled(not opening and not self.simulate)
        for control in (self.cmb_chan, self.spn_bright, *self.chk_ch.values(),
                        self.btn_cmd_ch2, self.btn_cmd_stop):
            control.setEnabled(not opening)
        for card in self.cards.values():
            card.sync()

    def _disconnect(self) -> None:
        if self._stop_timer.isActive():
            return
        self._bright_timer.stop()
        self._auto.clear()
        self._auto_started.clear()
        if self._auto_session and self.worker is not None and self.worker.isRunning():
            # 自动连接启动过的两路即使被手动接管，也要等停灯写完再关串口。
            self.btn_conn.setEnabled(False)
            self._set_opening(True)
            self.lbl_link.setText("正在停灯")
            self._stop_timer.start(int(1000 * WRITE_TIMEOUT_S))
            for ch in self.cards:
                if self.chk_ch[ch].isChecked():
                    self._queue_write(ch, build_cmd(False, 0, ch, self._slot_by_ch[ch]))
            if self._pending:
                return
        self._finish_disconnect()

    def _finish_disconnect(self, error=""):
        self._stop_timer.stop()
        self._auto.clear()
        self._auto_started.clear()
        self._pending.clear()
        self._written_gears.clear()
        self._auto_session = False
        self.btn_conn.setEnabled(True)
        worker, self.worker = self.worker, None
        if worker is not None:
            worker.stop()
        self._stop_record()
        for card in self.cards.values():
            card.last_seen = None
            card.auto_status.setStyleSheet("")
            card.auto_status.setText("连接后自动调光 · 目标 80% ± 5 个百分点")
            card.auto_status.setToolTip("")
        self._set_opening(False)
        self.btn_conn.setText("连接")
        self.lbl_tx.clear()
        self.lbl_chan_live.clear()
        self._fps = 0.0
        self._refresh_home()
        self._sync_avg()
        self.lbl_link.setText("未连接")
        if error:
            QtWidgets.QMessageBox.critical(self, "串口错误", error)
        if self._close_after_stop:
            self._close_after_stop = False
            QtCore.QTimer.singleShot(0, self.close)

    def _toggle_conn(self, *, gear: int = DEFAULT_GEAR) -> None:
        self._bright_timer.stop()
        if self.worker is not None:
            self._disconnect()
            return
        if self.simulate:
            self.worker = SimWorker()
        else:
            port = self.cmb_port.currentData()
            if not port:
                QtWidgets.QMessageBox.warning(self, "无串口", "没有可用串口。")
                return
            try:
                baud = int(self.cmb_baud.currentText())
            except ValueError:
                QtWidgets.QMessageBox.warning(self, "波特率", "波特率必须是整数。")
                return
            if self.chk_auto_start.isChecked():
                try:
                    self._auto = self._prepare_auto()
                except ValueError as exc:
                    self.lbl_link.setText(f"未连接，{exc}")
                    return
            self.worker = SerialWorker(port, baud)
            # 预设接收端的检查长度。实际指令等串口打开成功再发。
            for ch in self.chk_ch:
                self.worker.stream.set_slot_frames(ch, self._default_slot)
            self.worker.commandWritten.connect(self._command_written)
            self.lbl_link.setText(f"正在打开 {port}")
        self._startup_gear = gear
        self._set_opening(True)
        self.worker.framesReady.connect(self._on_frames)
        self.worker.statusMsg.connect(self._serial_status)
        self.worker.failed.connect(self._on_failed)
        self.btn_conn.setText("断开")
        self.worker.start()

    def _serial_status(self, message: str) -> None:
        if self.worker is None or self.sender() is not self.worker or self._stop_timer.isActive():
            return
        self.lbl_link.setText(message)
        if not self._opening or not (self.simulate or message.startswith("已连接")):
            return
        self._set_opening(False)
        # 新连接不能沿用上次的半档、暗参考、平均窗或基线。
        self._slot_by_ch = dict.fromkeys(CHANNELS_ALL, self._default_slot)
        for card in self.cards.values():
            card.last_seen = None
        self._reset()
        self.tb.t = self.tb.t0 = None
        self._frames = self._last_frames = self._fps = 0
        for pipe in self.pipes.values():
            pipe.n_frames = 0
            pipe.quality.reset()
        self._chan_sent = self._gear_sent = None
        if not self.simulate:
            for ch, cb in self.chk_ch.items():
                self._gear_by_ch[ch] = DEFAULT_GEAR
                with QtCore.QSignalBlocker(cb):
                    cb.setChecked(not self._auto and ch == self.channel())
            if not self._auto:
                self._gear_by_ch[self._view_ch] = self._startup_gear
            self._show_channel_settings()
            self._refresh_calibration()
            self._sync_avg()
            if self._auto:
                self._auto_session = True
                for ch, ctrl in self._auto.items():
                    self._auto_started[ch] = time.perf_counter()
                    self._try_gear(ch, ctrl.start_gear, "按本通道上限二分试调")
            else:
                self._send_brightness()
            for card in self.cards.values():
                card.sync()
        self._start_record()

    def _on_failed(self, msg: str) -> None:
        if self.sender() is not None and self.sender() is not self.worker:
            return
        if self._auto_session:
            msg += "，无法确认停灯，请检查设备"
        self._finish_disconnect(msg)

    def _tick_rate(self) -> None:
        if self.worker is None or self._stop_timer.isActive():
            return
        fps = self._frames - self._last_frames
        self._last_frames = self._frames
        self._fps = float(fps)
        na = self._n_active()
        cps = self._cycles_per_s()
        rate = f"{cps:.2f} 周期/s" if cps else "周期待测"
        self.lbl_link.setText(
            f"{fps} 帧/s（{rate}"
            + (f"，{na} 通道" if na > 1 else "") + "）")
        self._refresh_chan_live()
        self._sync_avg()
        # 归档状态：有错就标红，这是操作者唯一能看到归档出问题的地方
        if self.archive is not None:
            st = self.archive.stats
            self.lbl_rec.setText("● 记录中　" + self.archive.summary())
            self.lbl_rec.setStyleSheet(
                "color:#c33" if st.n_errors else "color:#2a7")

    def _reset(self, channels=None) -> None:
        """清屏。`channels=None` 清全部（工具栏「清屏」按钮）；
        给了通道号就只清那几条（换档位时只清受影响的那一个）。

        ⚠️ 连 last_res 一起丢掉 —— 否则清屏后曲线空了、大数字和格子却停在旧值，
           进度条也因为「已有 last_res」而不出现，看起来像卡死。
           （搬进 ChannelPipeline 后它们是 None 而不是"属性不存在"，
            读的那一侧跟着改成了 `is None` 判断，语义一样。）
        """
        targets = (list(self.pipes) if channels is None
                   else [int(c) for c in channels])
        # 清屏连基线、AUC 一起清 —— 旧基线对应的是已经被清掉的那段数据。
        # 自动基线从「等待稳定」重新开始。
        for ch in targets:
            pipe = self._pipe_for(ch)
            pipe.slot_frames = self._slot_by_ch[ch]
            pipe.reset()
        # 下面这些画的是**当前在看的那个通道**。只有它被清了才该抹掉，
        # 否则在看 1 号、改了 2 号的档位，1 号的曲线会被无故清空。
        if self._view_ch in targets:
            self.lbl_toi.setText("—")
            self.lbl_toi.setStyleSheet("color:#888")
            for lab in self.cells.values():
                lab.setText("—")
            self.c_thi.setData([], [])
            for c in (*self.c_rel.values(), self.c_auc,
                      self.c_bl_line, self.c_auc_line):
                c.setData([], [])
        # 事件标记是全局的，只在全清时清；图上的线清掉，
        # 已写进 .events.csv 的不动。
        if channels is None:
            for ln in self._event_lines:
                for p, item in ln:
                    p.removeItem(item)
            self._event_lines.clear()
            self.events.clear()
        # 这些是"见过哪些通道"的链路事实，只在**全清**时归零。
        # 按通道清屏（换档位）时留着 —— 否则提示会说"没见过别的通道"，
        # 而它们明明还在发。
        if channels is None:
            self._n_chan_ok = 0
            self._n_chan_bad = 0
            self._chan_seen.clear()
        self._refresh_home()

    # -- 反演 --------------------------------------------------------------
    # 扣暗 → 滑窗 → 稳健聚合 → compute_toi → 派生相对量 这一整条，
    # 2026-10-29 搬进了 `chpipe.ChannelPipeline`（每通道一条）。
    # 本类只剩"分发帧"和"画图"。

    def _on_frames(self, frames: list) -> None:
        """滑动窗口：每收齐一个新扫描周期出一个点，每点平均最近 N 个周期。

        为什么滑动而不是攒满就清空（tumbling）：
          清空式每 N 个周期才出一个点，N=10 时界面一秒才跳一次，看着像死机。
          滑动窗口的**噪声完全一样**（都是 N 个周期的平均），但出点率是
          每周期一个 —— 快 N 倍。代价只是相邻点有重叠、彼此相关，这对
          实时显示无所谓（本来就是移动平均）。

        按扫描编号对齐反演用的全部组合，缺档则丢弃该轮；未参与反演的
        波长不参与跨周期筛选。原始归档保留全部数据。
        """
        if self.sender() is not None and self.sender() is not self.worker:
            return  # 断开后仍在 Qt 队列中的旧批次不能进入新会话。
        # ⚠️ 先归档再处理：存的必须是**未经任何加工**的原始帧。
        #    归档失败只计数，绝不中断测量（RawArchive.write 内部吞异常）。
        if self.archive is not None:
            self.archive.write(frames)
        if self._stop_timer.isActive():
            return
        # 一批内可能锁定或换档。按批次进入时的状态隔离，最后一批试调帧也不参与测量。
        tuning = self._auto.keys() | self._pending.keys()
        if self._auto_session and self._auto:
            self._feed_auto(frames)

        need = self.spn_avg.value()
        if need != self._need_ui:
            self._resize(need)
        received_at = time.monotonic()
        link = getattr(self.worker, "stream", None)
        want = self.channel()
        for f in frames:
            self._frames += int(f.raw_primary)
            # ⚠️ **通道以回传为准**：只认数据帧解析出的通道，不认我们
            #    下发了什么 —— 下发了不等于设备开了。
            #
            # 2026-10-29 起**每个回传过的通道各建一条流水线**，一起算。
            # 改造前这里是 `if f.channel != want: continue`，只留选中的那个
            # 通道；现在别的通道也照算，`want` 只决定界面在**看**哪一个。
            # 这样切换查看通道时不必重新攒窗口 —— 它一直在后台算着。
            self._chan_seen.add(f.channel)
            # 这两个累计数留给自检与旧代码读；**界面已不用它们**，
            # 因为切换查看通道时它们不归零（切视角不再清屏），
            # 会把"刚才看别的通道时收的帧"算到现在这个头上。
            # 权威数字是各条流水线自己的 `n_frames`，见 `_chan_counts`。
            if f.channel != want:
                self._n_chan_bad += int(f.raw_primary)
            else:
                self._n_chan_ok += int(f.raw_primary)
            if f.channel < CHANNEL_MIN or f.channel > CHANNEL_MAX:
                continue              # 协议范围外的通道号：帧本身有问题
            pipe = self._pipe_for(f.channel)
            pipe._link = link
            if f.channel in self.cards:
                self.cards[f.channel].last_seen = received_at
            if f.channel in tuning:
                pipe.n_frames += int(f.raw_primary)
                continue
            pipe.feed(f, need)

    def _resize(self, need: int) -> None:
        """平均窗口长度变了 —— 各通道都重建队列，保留已有样本的尾部。"""
        self._need_ui = need
        for p in self.pipes.values():
            p.resize(need)

    # -- 派生相对量 ---------------------------------------------------------
    # `_update_derived` / `_break_derived_line` 已搬进 ChannelPipeline。
    #
    # 基线与 AUC 的操作口径（2026-10-29 定）：**一次操作、各通道各算各存**。
    # 理由：抓基线是操作者在某个时刻的一个动作，这个时刻对所有通道相同；
    # 但每个通道的基线**数值**必然不同（不同探头、不同部位），
    # 所以动作广播、状态各存。

    def _on_capture(self) -> None:
        for p in self.pipes.values():
            p.capture_baseline()
            p.break_derived_line()

    def _on_manual_toi(self) -> None:
        # 先在"当前在看的"那条上试 —— 没有浓度基线时它会拒绝，
        # 此时不该把别的通道也改掉。
        if not self.pipe.bl.set_manual_toi(self.spn_bl_toi.value()):
            QtWidgets.QMessageBox.information(
                self, "手填基线",
                "还没有浓度基线 —— 先等自动基线，或点「抓取当前」。\n"
                "手填只改 TOI 基线；ΔHbO/ΔHbR/ΔtHb/THI 需要抓取得到的浓度基线。")
            return
        self.pipe.break_derived_line()
        # ⚠️ 手填的 TOI 基线**只给当前通道** —— 操作者填的是看着这一路的
        #    读数填的，广播给别的通道等于替它们编一个基线。
        #    这与「抓取当前」不同：抓取是各通道各取自己此刻的值。

    def _on_auc_reset(self) -> None:
        for p in self.pipes.values():
            p.reset_auc()

    def _on_mark(self) -> None:
        """事件标记：画竖线，并写进归档旁的 .events.csv。"""
        t = self._now()
        label = self.txt_event.text().strip() or f"事件 {len(self.events) + 1}"
        self.events.append((t, label))
        self.txt_event.clear()
        items = []
        for p in (self.p_toi, self.p_thi, self.p_rel, self.p_idx, self.p_auc, *self.trend_plots):
            ln = pg.InfiniteLine(
                pos=t, angle=90, pen=pg.mkPen("#e67e22", width=1.2),
                label=label if p is self.p_toi else None,
                labelOpts={"position": 0.92, "color": "#e67e22",
                           "fill": (255, 255, 255, 200)})
            p.addItem(ln)
            items.append((p, ln))
        self._event_lines.append(items)
        self._write_event(t, label)

    def _write_event(self, t: float, label: str) -> None:
        """追加写一行。失败只提示 —— 标记丢了不能中断测量。

        时刻写两份：`t_host`（与归档里每帧的 t_host 同一个钟，回放时对齐用）
        和墙钟（给人看）。
        """
        path = self.archive.current_path if self.archive is not None else None
        if path is None:
            self.lbl_rec.setText(f"⚠ 事件「{label}」未写入文件（未在记录）")
            return
        try:
            ev = path.with_name(path.stem + ".events.csv")
            new = not ev.exists()
            with ev.open("a", encoding="utf-8-sig", newline="") as fh:
                if new:
                    fh.write("wall_time,t_host,t_rel_s,label\n")
                wall = time.strftime("%Y-%m-%d %H:%M:%S")
                t_host = "" if self.tb.t is None else f"{self.tb.t:.6f}"
                safe = label.replace('"', "“")          # CSV 字段里不留裸引号
                fh.write(f'{wall},{t_host},{t:.3f},"{safe}"\n')
        except Exception as e:                               # noqa: BLE001
            self.lbl_rec.setText(f"⚠ 事件未写入：{e}")

    # -- 刷新 --------------------------------------------------------------
    def _refresh(self) -> None:
        # 基线 / AUC 状态放在早退之前：开头 SRS 还没出点时，
        # 这一行正该说清「在等什么」。
        self._refresh_home()
        self._refresh_bars()
        self._refresh_chan_label()
        # ⚠️ TOI 叠图画的是**所有通道**，与当前在看哪个无关 —— 必须放在下面
        #    那个早退之前。放在后面的话，一旦切到还没出值的通道，别的通道
        #    的曲线就会停在原地不动（它们明明还在算）。
        self._draw_toi_overlay()
        # 搬进 ChannelPipeline 后，「还没出过值」是 last_res is None
        # （改造前是"属性根本不存在"，由 _reset 里的 __dict__.pop 造出来）。
        # 两者语义相同，但 hasattr 对 property 恒为真，必须改成 None 判断。
        if self.last_res is None:
            # ⚠️ 必须先把读数清掉再早退。改造前换通道会 _reset()，顺带把
            #    大数字和格子抹成「—」；现在切视角不清屏，不抹的话
            #    **上一个通道的数字会原样留在屏上**，而曲线区同时显示
            #    「攒第一个平均窗 6/20」—— 一边说在攒、一边给着读数，
            #    看的人只会信那个数字。2026-10-30 用户实测发现。
            self._blank_readouts()
            self._refresh_wait()
            return
        self.txt_toi.setVisible(False)
        res, I = self.last_res, self.last_I
        if np.isfinite(res.toi):
            self.lbl_toi.setText(f"{res.toi:.1f}")
            failed = bool(self._starved) or any(f.severity == SEV_FAIL for f in self.last_qflags)
            self.lbl_toi.setStyleSheet("color:#c33" if failed else "color:#1a7f5a")
        else:
            self.lbl_toi.setText("—")
            self.lbl_toi.setStyleSheet("color:#c33")
        # 各量填进带标签的格子（见 _build_cells），**不再拼成一长行** ——
        # 原先七项挤一行，用户两次找不到 THI。这里只留状态与告警。
        self._fill_cells()
        sub = f"共同有效 {self.last_n}/{self.last_window} 周期"
        if not np.isfinite(res.toi):
            sub = "TOI 无效　｜ " + sub
        elif self.pipe.untrusted_toi:
            sub = (f"实验 TOI 不可信 · 窗内原始削顶 {self.pipe.last_raw_clipped / self.pipe.last_raw_samples:.2%}"
                   f"　｜ 采用 {self.last_n}/{self.last_window} 周期，派生量仅供试算")
        if not self._cal_for(self._view_ch).kb_set and not self.pipe.untrusted_toi:
            sub += "　｜ k/b 未标定 → 看趋势，不是绝对值"
        if self.bl.baseline is None:
            st = self.bl.state
            sub += f"　｜ 相对量等基线（采集中 {st.n_have}/{st.n_need}）"
        if self._derived_err:
            sub += "　｜ ⚠ 派生量出错：" + self._derived_err
        if self._starved:
            sub += "　｜ ⚠ 上一轮不完整，保留上次结果。请检查 " + "、".join(self._starved)
        # ⚠️ 用 summarize 而不是直接拼 res.flags：
        #    它会滤掉常驻配置项与 SEV_INFO，避免告警疲劳把真异常淹没。
        flags = self.last_qflags
        # 受影响时把原始削顶率放在首行，较长的探测器清单放入悬停详情。
        if self.pipe.untrusted_toi and np.isfinite(res.toi):
            flags = [q for q in flags if q.code != "adc_clip"]
        self.lbl_sub.setToolTip(summarize(self.last_qflags))
        qs = summarize(flags)
        if qs:
            sub += "　｜ " + qs
        self.lbl_sub.setText(sub)
        self.lbl_sub.setStyleSheet("color:#c33" if (qs or self._starved or self.pipe.untrusted_toi)
                                   else "color:#666")

        for j in range(len(self.cal.wavelengths_nm)):
            for c, txt in enumerate((f"{I[j,0]:,.0f}", f"{I[j,1]:,.0f}",
                                     f"{res.slope[j]:.4f}",
                                     f"{res.mua[j]:.5f}"
                                     if np.isfinite(res.mua[j]) else "—")):
                it = QtWidgets.QTableWidgetItem(txt if self.last_n else "—")
                it.setTextAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
                self.tbl.setItem(j, c, it)

        if self.t_hist:
            ts = np.fromiter(self.t_hist, float, len(self.t_hist))
            for w, c in self.c_mua.items():
                c.setData(ts, np.fromiter(self.mua_hist[w], float,
                                          len(self.mua_hist[w])),
                          connect="finite")
            self.c_thi.setData(ts, np.fromiter(self.thi_hist, float,
                                               len(self.thi_hist)),
                               connect="finite")
            # 基线与警戒线：横跨整段历史画平线（当前值）
            x2 = [ts[0], ts[-1]]
            b, thr = self.bl.baseline, self.bl.auc.threshold
            self.c_bl_line.setData(x2 if b else [], [b.toi] * 2 if b else [])
            self.c_auc_line.setData(x2 if thr is not None else [],
                                    [thr] * 2 if thr is not None else [])

        self._refresh_derived()

    def _draw_toi_overlay(self) -> None:
        """TOI 叠图：**每个通道各一条**，各用自己的时间轴（共享原点）。

        不能共用当前通道的 ts —— 各通道的点数可能差一两个（扣暗要等
        下一个暗时隙，谁先到谁先出点），长度对不上 setData 会报错。
        """
        visible = sorted(set(self.cards) | self._chan_seen)
        if self._toi_legend != (visible, self._view_ch):
            self._toi_legend = visible, self._view_ch
            legend = [f'<b style="color:{CHAN_COLOR[c]}">━ CH{c}</b>' for c in visible
                      if c in CHAN_COLOR]
            legend += [f"CH{self._view_ch} 基线 (虚线)", "警戒线 (点线)"]
            if self.mean_clip:
                legend.append('<span style="color:#b42327">● 原始削顶影响的试算值</span>')
            self.p_toi.setTitle("　　 ".join(legend), size="10pt")
        histories = [p.t_hist for p in self.pipes.values() if p.t_hist]
        for c, cur in self.c_toi_ch.items():
            p = self.pipes.get(c)
            if p is None or not p.t_hist:
                cur.setData([], [])
                if self.mean_clip:
                    self.c_clip_ch[c].setData([], [])
                continue
            n = min(len(p.t_hist), len(p.toi_hist))
            # connect="finite"：通道停一下再开会在历史里留一个 NaN，
            # 直连会画出一条横跨空档的假斜线。
            times = np.fromiter(p.t_hist, float, len(p.t_hist))[:n]
            toi = np.fromiter(p.toi_hist, float, len(p.toi_hist))[:n]
            cur.setData(times, toi, connect="finite")
            if self.mean_clip:
                marked = np.asarray(p.untrusted_hist, dtype=bool)[:n]
                self.c_clip_ch[c].setData(times[marked], toi[marked])

        if histories:
            span = SPAN_CHOICES[self.cmb_span.currentIndex()][1]
            hi = max(h[-1] for h in histories)
            lo = min(h[0] for h in histories)
            if span is not None:
                lo = max(lo, hi - span)
            self.p_toi.setXRange(lo, max(hi, lo + 1.0), padding=0.01)
            self.p_toi.enableAutoRange(axis="y")

    def _blank_readouts(self) -> None:
        """把「当前查看通道」的读数全部抹成「—」。

        用在该通道**还没出过值**的时候。只动显示，不动任何数据 ——
        别的通道照常在后台算，TOI 叠图也照常画（它在早退之前）。

        要抹的是 `_refresh` 在早退之后会写的每一处：大数字、八个格子、
        副标题、波长表，以及除 TOI 叠图外的全部曲线。少抹一处，那一处
        就会留着上一个通道的值 —— 而屏上同时写着「在攒第一个平均窗」。
        """
        self.lbl_toi.setText("—")
        self.lbl_toi.setStyleSheet("color:#888")
        for lab in self.cells.values():
            lab.setText("—")
        self.lbl_sub.setText("")
        self.lbl_sub.setToolTip("")
        self.tbl.clearContents()
        for c in (self.c_thi, self.c_auc, self.c_bl_line, self.c_auc_line,
                  *self.c_rel.values(), *self.c_mua.values()):
            c.setData([], [])

    def _fill_cells(self) -> None:
        """把各量填进格子。没有基线时相对量那几格显示「—」。"""
        d, auc = self.last_derived, self.bl.auc
        thi_abs = self.last_res.thb_uM if np.isfinite(self.last_res.toi) else np.nan
        txt = {"thi_abs": f"{thi_abs:.1f}" if np.isfinite(thi_abs) else "—"}
        if d is not None:
            txt.update({
                "d_hbo": f"{d.d_hbo:+.2f}", "d_hbr": f"{d.d_hbr:+.2f}",
                "d_thb": f"{d.d_thb:+.2f}", "thi": f"{d.thi:.2f}",
                "d_thi": f"{d.d_thi:+.2f}",
                "d_toi": f"{d.d_toi:+.1f}（{d.d_toi_rel:+.1f}%）"})
        if auc.ref_toi is not None:
            txt["auc"] = f"{auc.value_min:.1f}（{_mmss(auc.seconds)}）"
        for k, lab in self.cells.items():
            lab.setText(txt.get(k, "—"))

    def _refresh_wait(self) -> None:
        """第一个窗口还没攒满 —— 在 TOI 图里画进度。

        TOI 要攒满 N 个完整周期才出第一个点。**不出半成品**：
        实测 n=1 的 TOI 与 n=20 差到 23 点（103952 读 42、真值 74），
        非线性（μa ∝ μeff²）使单周期噪声有偏，不是散开。嫌慢就把「平均」调小。
        """
        n = min((len(d) for d in self.win.values()), default=0)
        need = self._need
        # ⚠️ 坐标轴只有在**一条曲线都没有**时才劫持成「0~需要的周期数」。
        # 不让还没出数的通道遮盖另一条 TOI 曲线。
        others = any(p.t_hist for c, p in self.pipes.items() if c != self._view_ch)
        if others:
            self.txt_toi.setPos(self.p_toi.viewRange()[0][0], self.p_toi.viewRange()[1][1])
            if self._view_ch in self.cards:
                self.txt_toi.hide()
                return
        else:
            self.p_toi.setXRange(0, max(need, 1), padding=0)
            self.p_toi.setYRange(0, 100, padding=0)
            self.txt_toi.setPos(need / 2.0, 50.0)
        if self._view_ch in self._auto:
            self.txt_toi.setText(f"CH{self._view_ch} 自动调光中，完成后开始测量")
            self.txt_toi.show()
            return
        # 一帧都没收到本通道的 —— 这不是「在攒」，是「没有」，要分开说
        mine, other = self._chan_counts()
        if other and not mine:
            seen = "、".join(str(c) for c in sorted(self._chan_seen))
            self.txt_toi.setHtml(
                "<div style='text-align:center;font-size:11pt;color:#c33'>"
                f"<b>通道 {self.channel()} 没有数据</b><br>"
                "<span style='font-size:9pt'>"
                f"收到 {other} 帧，都标着通道 {seen}。<br>"
                "该通道没有回传 —— 要么没发过它的启动帧、要么被停止帧关掉了、"
                "要么该通道无硬件</span></div>")
            self.txt_toi.setVisible(True)
            return
        cps = self._cycles_per_s()
        eta = f"，还差 {(need - n) / cps:.0f} s" if cps > 0 else ""
        if self._starved:
            eta += "，上一轮不完整，检查 " + "、".join(self._starved)
        self.txt_toi.setText(f"CH{self.channel()} 攒第一个平均窗　{n} / {need} 周期{eta}"
                             if mine else "等待通道数据")
        self.txt_toi.setVisible(True)

    def _refresh_bars(self) -> None:
        """第二行工具栏的状态文字。只读 BaselineManager 的状态，不做判断。"""
        st, b, auc = self.bl.state, self.bl.baseline, self.bl.auc
        if st.phase == self.bl.COLLECTING:
            how = "抓取" if st.collecting_mode == "captured" else "自动"
            txt = f"采集中 {st.n_have}/{st.n_need}（{how}）"
            if st.n_skipped:
                txt += f"　已跳过 {st.n_skipped} 点：{st.last_skip[:16]}"
            color = "#8a5a00"
        else:
            src = {"auto": "自动", "captured": "抓取", "manual": "手填"}.get(
                b.source, b.source)
            txt = f"已设 TOI {b.toi:.1f}（{src}，t={b.t:.0f}s）"
            warn = (["⚠ 设定时信号在变"] if b.unstable else []) + \
                   (["⚠ 低信号"] if b.low_signal else [])
            if warn:
                txt += "　" + " ".join(warn)
            # 当时不稳、现在稳了 → 提示重抓。**不自动改基线**（见 BaselineManager）
            if st.suggest_recapture:
                txt += "　→ 信号已稳定，建议重抓"
            color = "#c33" if warn else "#1a7f5a"
        # 实时的信号稳定性 —— 判据是指示灯，这里就是那盏灯。
        # 与基线上的标记分开：基线记的是「设定那一刻」，这里是「此刻」。
        if self.pipe.baseline_has_clipping:
            txt += "　｜ 基线含削顶数据，相对量仅供试算"
            color = "#c33"
        if st.phase == self.bl.SET or st.n_have:
            if not st.gate_ready:
                txt += f"　｜ 信号：攒满 {SETTLE_WIN_S:.0f}s 才能判"
            elif st.gate_stable:
                txt += "　｜ 信号：稳定"
            else:
                txt += (f"　｜ 信号：在变（{SETTLE_WIN_S:.0f}s 内光强 "
                        f"{st.gate_metric:.1%}、TOI "
                        + ("—" if not np.isfinite(st.gate_metric_toi)
                           else f"{st.gate_metric_toi:.1f}") + " 点）")
        self.lbl_bl.setText(txt)
        self.lbl_bl.setStyleSheet(f"color:{color}")
        # 手填要先有浓度基线
        for w in (self.spn_bl_toi, self.btn_bl_apply):
            w.setEnabled(b is not None)
        if b is not None and b is not getattr(self, "_bl_shown", None) \
                and not self.spn_bl_toi.hasFocus():
            self.spn_bl_toi.setValue(b.toi)        # 基线换了 → 框里预填新值
            self._bl_shown = b
        thr = auc.threshold
        auc_text = "警戒线：待基线" if thr is None else f"警戒线 {thr:.1f}%（参考 {auc.ref_toi:.1f}）"
        if self.pipe.auc_has_clipping:
            auc_text += "　｜ AUC 含削顶试算值"
        self.lbl_auc.setText(auc_text)
        self.lbl_auc.setStyleSheet("color:#c33" if self.pipe.auc_has_clipping else "")

    def _refresh_derived(self) -> None:
        """刷新相对量与 AUC 曲线。没有基线时在图里说明在等什么。"""
        b = self.bl.baseline
        if b is None:
            st = self.bl.state
            head = f"正在采集基线　{st.n_have}/{st.n_need}"
            tail = "保持探头不动"
            if self.pipe.baseline_has_clipping:
                tail = "基线含原始削顶数据，仅供试算"
            (x0, x1), (y0, y1) = self.p_rel.viewRange()
            self.txt_rel.setPos((x0 + x1) / 2, (y0 + y1) / 2)
            self.txt_rel.setHtml(
                "<div style='text-align:center;font-size:11pt'>"
                f"<b>{head}</b><br>"
                f"<span style='font-size:9pt;color:#8b8a84'>{tail}</span></div>")
            self.txt_rel.setVisible(True)
        else:
            self.txt_rel.setVisible(False)
        self._draw_derived(self.pipe, self.c_rel, self.c_auc)

    def closeEvent(self, e) -> None:                             # noqa: N802
        if self._auto_session and self.worker is not None:
            e.ignore()
            self._close_after_stop = True
            self._disconnect()
            return
        self._disconnect()
        e.accept()


# ---------------------------------------------------------------------------
# 把测量态转发到「当前在看的通道」的流水线上。
#
# 为什么用生成的 property 而不是手写 32 个：手写就是 32 处可以各自写错的
# 地方，而且以后往 ChannelPipeline 加状态时必然忘记同步。_FWD 是唯一的名单。
#
# 为什么连 setter 也给：`_on_capture` 之类的老代码会直接赋值
# （如 `self.last_derived = None`）。给了 setter，那些代码一行不用改。
def _install_forwarding(cls) -> None:
    for name in cls._FWD:
        def _mk(n=name):
            def _get(self):
                return getattr(self.pipe, n)

            def _set(self, v):
                setattr(self.pipe, n, v)
            return property(_get, _set, doc=f"转发到 self.pipe.{n}")
        if name in cls.__dict__:                 # 别覆盖手写的同名实现
            raise RuntimeError(f"{cls.__name__} 已自有 {name}，不能再转发")
        setattr(cls, name, _mk())


_install_forwarding(OnlineWindow)


# ---------------------------------------------------------------------------
def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="在线 SRS —— 实时 TOI")
    ap.add_argument("--cal", action="append", metavar="PATH",
                    help=f"默认两路仅补偿 {GAIN_4CM_OVER_3CM:g} 倍硬件增益。"
                         "指定 JSON 替换默认补偿，可重复指定。none 表示 G=0")
    ap.add_argument("--simulate", action="store_true", help="无硬件排练")
    ap.add_argument("--strict-clipping", action="store_true",
                    help="取样段任一原始帧削顶即排除整轮。默认按组均值判定，仅供实验")
    ap.add_argument("--archive-dir", default=None,
                    help="原始归档落点，默认 srs_cal/原始归档/")
    ap.add_argument("--no-archive", action="store_true",
                    help="启动时不开归档（默认开启）")
    ap.add_argument("--port", default=DEFAULT_PORT,
                    help=f"启动时自动连的串口，默认 {DEFAULT_PORT}")
    ap.add_argument("--gear", type=int,
                    help=f"指定启动档位并在本次启动时关闭自动调光，手动模式默认 {DEFAULT_GEAR}")
    ap.add_argument("--slot-frames", type=int, default=DEFAULT_SLOT_FRAMES,
                    help=f"连接时每档帧数，默认 {DEFAULT_SLOT_FRAMES}，连接后可按通道修改")
    ap.add_argument("--no-autostart", action="store_true",
                    help="不自动连口、不自动下发档位")
    a = ap.parse_args(argv)

    paths = a.cal or []
    loaded = []
    try:
        validate_slot_frames(a.slot_frames)
        for name in paths:
            if name.lower() == "none":
                if len(paths) != 1:
                    raise ValueError("不能同时指定 none 和标定文件")
                loaded.append(Calibration(wavelengths_nm=DEFAULT_WAVELENGTHS_NM))
                print("⚠ 未加载标定，G=0")
                break
            path = Path(name)
            if not path.is_absolute() and not path.exists():
                path = next((p for p in (CAL_DIR / name, _HERE / name) if p.exists()), CAL_DIR / name)
            cal = Calibration.load(path)
            loaded.append(cal)
            print(f"通道 {cal.channel} 已加载标定 {path}")
            for message in cal.doc.get("caveats", []):
                print(f"  ⚠ {message}")
        app = QtWidgets.QApplication(sys.argv if argv is None else [])
        win = OnlineWindow(loaded[0] if loaded else None, simulate=a.simulate, archive_dir=a.archive_dir,
                           extra_calibrations=loaded[1:], slot_frames=a.slot_frames,
                           mean_clip=not a.strict_clipping, fixed_start=a.gear is not None)
    except (OSError, ValueError, TypeError) as exc:
        ap.error(str(exc))
    win.auto_port = a.port
    win.auto_gear = DEFAULT_GEAR if a.gear is None else a.gear
    if a.no_archive:
        win.chk_rec.setChecked(False)
    win.show()
    # 自动连口 + 下发档位放在 show() 之后：失败时的提示框要有父窗口，
    # 否则弹不出来（或弹到屏幕外）。延一拍让事件循环先跑起来。
    if not a.no_autostart:
        QtCore.QTimer.singleShot(0, win._autostart)
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
