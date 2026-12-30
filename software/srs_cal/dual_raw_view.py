# -*- coding: utf-8 -*-
"""在一个窗口上下查看近端和远端逐帧 ADC。可直接运行，或在 software/ 下运行
python -m srs_cal.dual_raw_view [--archive 文件.srsraw]。

上图为近端 3 cm，下图为远端 4 cm，均按接收顺序显示一条曲线。
按通道保留全部样本，包括其他组亮灯时的等待帧。每组连续 500 Hz。
启用滤波后按接收顺序单向处理，跨全灭、等待、波长和扫描周期保留状态。
可在当前滤波器后串联一级独立带通，原始模式下也可单独启用该带通。
可按档内帧号每 10 帧分组显示均值。右侧频谱始终使用分组前的连续数据。
“启动自动调节光强”首次默认关闭，程序重启后沿用上次选择。
未勾选时，连接成功只启动选中的通道，光强 50、每档 50 帧。
勾选后，每次连接成功都启动 CH1 和 CH2，分别调光。默认在 1～250 档内二分，首试 125 档。
自动调光未通过时保留采集并提示原因。切换查看不发指令，暂停仅冻结显示。
光强框回车、启动和应用帧数均发送所选通道的光强与档长。
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from collections import deque
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from PyQt5 import QtCore, QtWidgets
from scipy import signal

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from srs_cal.serial_io import BAUDRATES, DEFAULT_PORT, DEFAULT_SLOT_FRAMES  # noqa: E402
from srs_cal.auto_brightness import AutoBrightness, Criteria, middle_gear
from srs_cal.workers import SerialWorker
from srs_cal.archive import DEFAULT_DIR, archive_sample_rate, read_header, read_records
from srs_cal.filter_view import FILTERS
from srs_cal.protocol import (
    ADC_FULL_SCALE, BRIGHTNESS_DEFAULT, BRIGHTNESS_MAX, BRIGHTNESS_MIN,
    CHANNELS_ALL, DEFAULT_BAUD, SAMPLE_RATE_HZ, OLD_SAMPLE_RATE_HZ, DUAL_FORMATS,
    SLOT_FRAMES_MIN, SLOT_FRAMES_MAX, FrameStream, WAVELENGTHS_NM as WAVELENGTHS,
    WIRE_GROUPED, build_cmd, command_fields, command_slot_frames, is_complete_slot,
)

HISTORY = 3000
AUTO_MAX_GEAR = 250  # 仅用于用户主动启用的自动调光。手动连接仍按 BRIGHTNESS_DEFAULT。
AUTO_START_KEY = "auto_start"
AUTO_CRITERIA = Criteria()
MEAN_FRAMES = 10
AUTO_GOAL = (f"亮档 {MEAN_FRAMES} 帧均值目标 {AUTO_CRITERIA.peak_target:.0%}"
             f" ± {AUTO_CRITERIA.peak_tolerance * 100:g} 个百分点")
WRITE_TIMEOUT_S = 2.0
COLORS = dict(zip(WAVELENGTHS, ("#ce3435", "#d57400", "#00855a", "#1464af", "#8441b7")))
COLORS[0.] = "#5c6877"
COLORS[None] = "#96733f"
LABELS = {w: f"{w:g} nm" for w in WAVELENGTHS}
LABELS.update({0.: "全灭", None: "本组等待"})
RAW_COLOR = "#173e58"
FILTERED_COLOR = "#c05219"
MAINS_HZ = 50.0


def _capture_rate(capture, stream):
    """时序 JSON 的 batch_end 保存相对秒数和累计字节数。用物理帧数估算每组速率。"""
    if "sample_rate_hz" in capture:
        return archive_sample_rate(capture)
    batches = capture.get("batch_end")
    if batches and stream.channels_seen:
        try:
            elapsed = float(batches[-1][0])
        except (ValueError, TypeError, KeyError, IndexError):
            raise ValueError("时序记录的 batch_end 格式有误") from None
        if elapsed >= 1:
            measured = stream.n_frames / len(stream.channels_seen) / elapsed
            return min((OLD_SAMPLE_RATE_HZ, SAMPLE_RATE_HZ), key=lambda hz: abs(hz - measured))
    return SAMPLE_RATE_HZ


def design_filter(mode, frequency, upper, quality, extra_band=None, *, sample_rate_hz=SAMPLE_RATE_HZ):
    """按信号经过的顺序拼接二阶节，由同一个单向 sosfilt 维护各级状态。"""
    sos = None
    if mode == "notch":
        b, a = signal.iirnotch(frequency, quality, fs=sample_rate_hz)
        sos = np.array([np.r_[b, a]])
    elif mode != "none":
        if mode == "bandpass" and upper <= frequency:
            raise ValueError("带通上限须大于下限")
        cutoff = (frequency, upper) if mode == "bandpass" else frequency
        sos = signal.butter(2, cutoff, btype=mode, fs=sample_rate_hz, output="sos")
    if extra_band is not None:
        low, high = extra_band
        if high <= low:
            raise ValueError("串联带通上限须大于下限")
        band = signal.butter(2, (low, high), btype="bandpass", fs=sample_rate_hz, output="sos")
        sos = band if sos is None else np.vstack((sos, band))
    return sos


class Traces:
    """每通道独立维护原始帧和连续滤波状态，近远端分别占一列。"""

    def __init__(self, sos=None):
        self.rows = deque(maxlen=HISTORY + SLOT_FRAMES_MAX)
        # 未下发设置的通道和归档只显示实收数。
        self.slot_frames = None
        self.last_light = None
        self.filtered = deque(maxlen=self.rows.maxlen)
        self.sos = sos
        self._zi = None
        self.last = None
        self.number = 0
        self.incomplete = 0
        self.first_slot = True
        self.updated = 0.

    def set_filter(self, sos):
        """只在参数变化或载入归档时，用保留的原始历史初始化新滤波器。"""
        self.sos = sos
        self._zi = None
        self.filtered.clear()
        if sos is not None and self.rows:
            self._filter(np.asarray(self.rows, dtype=float)[:, 2:])

    def _filter(self, samples):
        # 时间沿第 0 轴。两路各自按首帧稳态启动，后续只处理新增帧。
        if self._zi is None:
            self._zi = signal.sosfilt_zi(self.sos)[:, :, None] * samples[0]
        output, self._zi = signal.sosfilt(self.sos, samples, axis=0, zi=self._zi)
        self.filtered.extend(output)

    def set_slot_frames(self, count):
        # 设置可能在一档中途生效。只重新同步档边界，不打断连续滤波。
        self.slot_frames = count
        self.last = self.last_light = None
        self.first_slot = True
        self.incomplete = 0

    def append(self, far, near):
        key = far.slot_key
        if key != self.last:
            if self.last is not None:
                # 等待档由其他组的时序决定，不能按本组的帧数判断。
                if not self.first_slot and self.last[1] is not None:
                    if self.last[1] != 0:
                        self.last_light = (self.last[1], self.number)
                    if self.slot_frames is not None and not is_complete_slot(self.number, self.slot_frames):
                        self.incomplete += 1
                self.first_slot = False
            self.number = 0
            self.last = key
        self.number += 1
        self.rows.append((self.number, key[1], near.adc, far.adc))
        if self.sos is not None:
            self._filter(np.array([[near.adc, far.adc]], dtype=float))
        self.updated = time.monotonic()


def feed_pairs(buffers, frames):
    # 双探测器模式下 FrameStream 每次 feed 都输出完整的 (4 cm, 3 cm) 对。
    pairs = iter(frames)
    for far, near in zip(pairs, pairs):
        buffers[far.channel].append(far, near)


def make_series(trace, span, error=""):
    """仅截取显示窗口，档位边界只用于背景色带。"""
    # 档标识保留 None（等待），只把两列 ADC 转成浮点数。
    rows = np.asarray(list(trace.rows)[-span:], dtype=object).reshape(-1, 4)
    x = np.arange(1 - len(rows), 1)
    raw = rows[:, 2:].astype(float).T
    values = raw
    if trace.sos is not None:
        values = np.asarray(list(trace.filtered)[-span:], dtype=float).reshape(-1, 2).T
    cuts = np.unique(np.r_[0, np.flatnonzero(rows[:, 0] == 1), len(rows)])
    sections = [(i, j, rows[i, 1]) for i, j in zip(cuts[:-1], cuts[1:])]
    return x, raw, values, sections, error


def slot_means(trace, span):
    """以档内帧号对齐，每满 10 帧输出一个均值，返回相对组中心帧号和两路值。

    只向窗口左侧多取 9 帧，避免平移窗口导致首个可见组重新分组。
    每次切档、进入等待或重设档长都会重置帧号，余帧自然丢弃。
    """
    size = span + MEAN_FRAMES - 1
    rows = np.asarray(list(trace.rows)[-size:], dtype=float).reshape(-1, 4)
    ends = np.flatnonzero(rows[:, 0] % MEAN_FRAMES == 0)
    # 末帧必须位于可见窗口内，且起始帧仍在缓存中。
    ends = ends[ends >= MEAN_FRAMES - 1]
    data = rows[:, 2:] if trace.sos is None else np.asarray(
        list(trace.filtered)[-size:], dtype=float).reshape(-1, 2)
    indices = ends[:, None] + np.arange(1 - MEAN_FRAMES, 1)
    centers = ends - (len(rows) - 1) - (MEAN_FRAMES - 1) / 2
    return centers, data[indices].mean(axis=1).T


def mean_steps(centers, means):
    """每组画一个等宽台阶，未满组的位置留空。横轴保持原始帧号。"""
    edges = centers[:, None] + np.array([-0.5, 0.5]) * MEAN_FRAMES
    x = edges.ravel()
    y = np.repeat(means, 2, axis=1)
    gaps = 2 * (np.flatnonzero(np.diff(centers) != MEAN_FRAMES) + 1)
    if gaps.size:
        # 仅在档尾余帧留下的间隙断线，正常相邻组之间画垂直跳变。
        x = np.insert(x, gaps, x[gaps])
        y = np.insert(y, gaps, np.nan, axis=1)
    return x, y


def spectrum_db(raw, filtered=None, *, sample_rate_hz=SAMPLE_RATE_HZ):
    """沿最后一维计算单边功率谱密度，0 dB 对应 1 ADC 计数²/Hz。"""
    samples = raw[None, ...] if filtered is None else np.stack((raw, filtered))
    frequency, psd = signal.periodogram(
        samples, fs=sample_rate_hz, window="hann", detrend="constant", scaling="density")
    return frequency, 10 * np.log10(np.maximum(psd, 1e-12))


class DetectorPlot(QtWidgets.QWidget):
    def __init__(self, detector):
        super().__init__()
        self.sample_rate_hz = SAMPLE_RATE_HZ
        self.detector = detector
        self.span = None
        self.regions = []
        layout = QtWidgets.QGridLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        row = QtWidgets.QHBoxLayout()
        title = QtWidgets.QLabel("近端  3 cm" if detector == 0 else "远端  4 cm")
        title.setStyleSheet("color: #173e58; font-weight: bold; font-size: 11pt;")
        row.addWidget(title)
        row.addSpacing(12)
        self.status = QtWidgets.QLabel()
        self.status.setWordWrap(True)
        self.status.setMinimumWidth(1)
        row.addWidget(self.status, 1)
        layout.addLayout(row, 0, 0)

        self.plot = pg.PlotWidget(background="#ffffff")
        layout.addWidget(self.plot, 1, 0)
        self.spectrum_status = QtWidgets.QLabel()
        self.spectrum_status.setStyleSheet("color: #466070")
        self.spectrum_status.setWordWrap(True)
        self.spectrum_status.setMinimumWidth(1)
        layout.addWidget(self.spectrum_status, 0, 1)
        self.spectrum = pg.PlotWidget(background="#ffffff")
        layout.addWidget(self.spectrum, 1, 1)
        layout.setRowStretch(1, 1)
        layout.setColumnStretch(0, 3)
        layout.setColumnStretch(1, 2)
        self.plot.setLabel("left", "ADC 计数", color="#374b5e")
        self.spectrum.setLabel("left", "功率谱密度 (dB/Hz)", color="#374b5e")
        self.spectrum.setToolTip(
            "当前帧窗口去均值后加 Hann 窗，0 dB 对应 1 ADC 计数²/Hz。\n"
            "含灭灯和切灯瞬态。虚线标记 50 Hz，上方读数取最接近的频点。\n"
            "新版按组连续采样，保留等待帧。无等待帧的旧归档按所选组的样本拼接。")
        if detector == 1:
            self.plot.setLabel("bottom", "相对帧号（最新为 0）", color="#374b5e")
            self.spectrum.setLabel("bottom", "频率 (Hz)", color="#374b5e")
        for plot in (self.plot, self.spectrum):
            plot.showGrid(x=True, y=True, alpha=.19)
            for name in ("bottom", "left"):
                axis = plot.getAxis(name)
                axis.setTextPen("#384b5a")
                axis.setPen("#a3afba")
                axis.enableAutoSIPrefix(False)
        self.plot.getAxis("left").setWidth(86)
        self.spectrum.getAxis("left").setWidth(65)
        self.curve = self.plot.plot(pen=pg.mkPen(RAW_COLOR, width=1.15))
        self.raw_psd = self.spectrum.plot(pen=pg.mkPen(RAW_COLOR, width=1.2))
        self.filtered_psd = self.spectrum.plot(pen=pg.mkPen(FILTERED_COLOR, width=1.2))
        self.spectrum.addItem(pg.InfiniteLine(
            pos=MAINS_HZ, angle=90, pen=pg.mkPen("#79848c", style=QtCore.Qt.DashLine)),
            ignoreBounds=True)
        for level in (ADC_FULL_SCALE, -ADC_FULL_SCALE - 1):
            line = pg.InfiniteLine(pos=level, angle=0,
                                   pen=pg.mkPen("#d62e41", style=QtCore.Qt.DashLine))
            self.plot.addItem(line, ignoreBounds=True)

    def reset_view(self):
        if self.span:
            self.plot.setXRange(1 - self.span, 0, padding=.005)
            self.plot.enableAutoRange(axis=pg.ViewBox.YAxis)
        self.spectrum.setXRange(0, self.sample_rate_hz / 2, padding=0)
        self.spectrum.enableAutoRange(axis=pg.ViewBox.YAxis)

    def show_spectrum(self, enabled):
        self.spectrum_status.setVisible(enabled)
        self.spectrum.setVisible(enabled)
        self.layout().setColumnStretch(1, 2 if enabled else 0)

    def display_spectrum(self, spectra):
        if spectra is None:
            self.raw_psd.clear()
            self.filtered_psd.clear()
            self.spectrum_status.setText("等待频谱数据…")
            return
        freq, power = spectra
        db = power[:, self.detector]
        self.raw_psd.setData(freq, db[0])
        # 启动时窗口可能还未收满，显示实际频点，避免把邻频误标为 50 Hz。
        k = int(np.argmin(np.abs(freq - MAINS_HZ)))
        label = f"{freq[k]:.2f} Hz　{db[0, k]:.1f}"
        if len(db) == 2:
            self.filtered_psd.setData(freq, db[1])
            label += f" → {db[1, k]:.1f}"
        else:
            self.filtered_psd.clear()
        self.spectrum_status.setText(label + f" dB/Hz　·　Δf {freq[1]:.3g} Hz")

    def display(self, series, span, steps=None):
        x, raw, values, sections, error = series
        if self.span != span:
            self.span = span
            self.reset_view()
        # 重用色带。加在图底层，不对各波长分别画线。
        while len(self.regions) < len(sections):
            region = pg.LinearRegionItem(movable=False, pen=pg.mkPen(None))
            region.setZValue(-10)
            self.plot.addItem(region, ignoreBounds=True)
            self.regions.append(region)
        for region, (i, j, w) in zip(self.regions, sections):
            color = pg.mkColor(COLORS[w])
            color.setAlpha(29)
            region.setBrush(pg.mkBrush(color))
            region.setRegion((x[i] - .5, x[j - 1] + .5))
            region.show()
        for region in self.regions[len(sections):]:
            region.hide()

        y = raw[self.detector]
        plot_x, plotted = (x, values) if steps is None else steps
        displayed = plotted[self.detector]
        if len(plot_x):
            self.curve.setData(plot_x, displayed, connect="finite")
        else:
            self.curve.clear()
        clips = (y >= ADC_FULL_SCALE) | (y <= -ADC_FULL_SCALE - 1)
        status = []
        if error:
            status.append(error)
        if not len(x):
            status.append("等待所选通道的数据…")
        else:
            status.append(f"最新  {LABELS[sections[-1][2]]}   ·   原始 ADC {y[-1]:,.0f}")
            if steps is not None:
                if len(displayed) and len(x) - sections[-1][0] >= MEAN_FRAMES:
                    status.append(f"本档最新均值 {displayed[-1]:,.1f}")
                else:
                    status.append(f"等待满 {MEAN_FRAMES} 帧")
            if clips.any():
                counts = {w: 0 for w in COLORS}
                for i, j, w in sections:
                    counts[w] += int(clips[i:j].sum())
                details = "  ".join(f"{LABELS[w]} ×{n}" for w, n in counts.items() if n)
                status.append(f"原始削顶 {clips.sum()} 帧（{details}）")
            elif steps is None:
                status.append("原始峰值 {0:,.0f}".format(y.max()))
        self.status.setText("   ·   ".join(status))
        self.status.setStyleSheet("color: #bc2635" if error or clips.any() else "color: #466070")


class DualRawViewer(QtWidgets.QWidget):
    """上下两图共用横轴、串口和滤波设置，纵轴独立缩放。"""

    def __init__(self, *, settings: QtCore.QSettings | None = None):
        super().__init__()
        self._settings = settings if settings is not None else QtCore.QSettings("fNIRS", "dual_raw_view")
        self.setWindowTitle("fNIRS 双探测器原始波形")
        area = QtWidgets.QApplication.primaryScreen().availableGeometry()
        self.resize(min(1200, area.width() - 32), min(860, area.height() - 60))
        self.worker = None
        self._startup_channel = None
        self.sample_rate_hz = SAMPLE_RATE_HZ
        self._requested_gear = {}
        self._requested_frames = {}
        self._last_command = {}
        self._last_write = {}
        self._auto: dict[int, AutoBrightness] = {}
        self._auto_pending: dict[int, float] = {}  # 排队时刻，写完后才允许送入数据
        self._auto_owned = set()  # 自动启动、尚未手动接管的通道，断开连接时统一停灯
        self._auto_note = {}
        self._auto_times: dict[int, tuple[float, float | None]] = {}  # 每路本次调光的起止时刻
        self._auto_max = {ch: AUTO_MAX_GEAR for ch in CHANNELS_ALL}
        self._disconnect_timer = QtCore.QTimer(self)
        self._disconnect_timer.setSingleShot(True)
        self._disconnect_timer.timeout.connect(self._finish_disconnect)
        self.sos = None
        self.filter_error = ""
        self.buffers = self._empty_buffers()
        self.frozen = None
        self.dirty = True
        self.closing = False
        self.source = "未连接"
        self._build()
        self.refresh_ports()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._check_auto)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(80)
        self.refresh()

    @staticmethod
    def _empty_buffers(sos=None):
        return {ch: Traces(sos) for ch in CHANNELS_ALL}

    def _build(self):
        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(12, 10, 12, 8)
        layout.setSpacing(7)

        def toolbar(title):
            line = QtWidgets.QHBoxLayout()
            line.setSpacing(7)
            label = QtWidgets.QLabel(title)
            label.setStyleSheet("font-weight: bold; color: #173e58;")
            label.setMinimumWidth(self.fontMetrics().horizontalAdvance("串口") + 8)
            line.addWidget(label)
            return line

        row = toolbar("串口")
        self.port = QtWidgets.QComboBox()
        self.port.setEditable(True)
        self.port.setMinimumContentsLength(6)
        self.baud = QtWidgets.QComboBox()
        self.baud.addItems(BAUDRATES)
        self.baud.setEditable(True)
        self.baud.setToolTip("波特率")
        self.baud.setCurrentText(str(DEFAULT_BAUD))
        self.scan = QtWidgets.QPushButton("刷新")
        self.scan.clicked.connect(self.refresh_ports)
        self.link = QtWidgets.QPushButton("连接")
        self.link.setToolTip(f"默认启动所选通道，光强 {BRIGHTNESS_DEFAULT}，每档 {DEFAULT_SLOT_FRAMES} 帧。\n"
                             "勾选“启动自动调节光强”后，连接时启动 CH1 和 CH2 并分别调光。")
        self.link.clicked.connect(self.toggle_serial)
        self.open_file = QtWidgets.QPushButton("打开归档")
        self.open_file.clicked.connect(self.choose_file)
        self.chk_auto_start = QtWidgets.QCheckBox("启动自动调节光强")
        self.chk_auto_start.setToolTip(
            "记住此选项。勾选后，每次连接都启动 CH1 和 CH2，按各自的上限独立调光。\n"
            f"{AUTO_GOAL}。按五个波长、两个距离中最大的组均值幅度调光。\n"
            f"亮档或全灭档均值达到满量程的 {AUTO_CRITERIA.peak_limit:.0%} 即降档，单帧削顶只提示。\n"
            "暂停显示仍会调光，手动调光可接管当前通道。")
        self.chk_auto_start.setChecked(self._settings.value(AUTO_START_KEY, False, type=bool))
        self.chk_auto_start.toggled.connect(self._save_auto_start)
        self.spn_auto_max = QtWidgets.QSpinBox()
        self.spn_auto_max.setRange(1, BRIGHTNESS_MAX)
        self.spn_auto_max.setSuffix(" 档")
        self.spn_auto_max.setToolTip("当前通道下次连接时的调光上限。请按设备实测允许范围设置，"
                                     "默认上限不代表安全光强。")
        self.spn_auto_max.valueChanged.connect(self._set_auto_limit)
        self.pause = QtWidgets.QPushButton("暂停")
        self.pause.setCheckable(True)
        self.pause.toggled.connect(self.freeze)
        self.channel = QtWidgets.QComboBox()
        for ch in CHANNELS_ALL:
            self.channel.addItem(f"通道 {ch}", ch)
        reset = QtWidgets.QPushButton("恢复缩放")
        reset.clicked.connect(self.reset_views)
        for control in (self.port, self.scan, QtWidgets.QLabel("波特率"), self.baud,
                        self.link, self.open_file, self.chk_auto_start,
                        QtWidgets.QLabel("调光上限"), self.spn_auto_max):
            row.addWidget(control)
        row.addStretch()
        for control in (self.channel, self.pause, reset):
            row.addWidget(control)
        layout.addLayout(row)

        options = toolbar("显示")
        options.setSpacing(5)
        self.view = QtWidgets.QComboBox()
        self._set_spans()
        self.mean_toggle = QtWidgets.QCheckBox(f"每 {MEAN_FRAMES} 帧平均")
        self.mean_toggle.setToolTip(
            "每档从第 1 帧开始，每满 10 帧显示一个均值，尾数不跨档。\n"
            "全灭、等待、各波长及两路探测器独立分组。启用因果滤波时先滤波再平均。\n"
            "只改变左侧波形。自动调光始终按 10 帧均值判断，频谱和原始削顶统计保持不变。")
        self.mean_toggle.toggled.connect(self.mark_dirty)
        self.mode = QtWidgets.QComboBox()
        self.mode.addItem("原始", "none")
        self.mode.setToolTip("连续因果滤波，跨波长保留状态。切灯后可能出现短暂拖尾或振铃。")
        for name, key in FILTERS:
            if key != "none":
                self.mode.addItem(name, key)
        self.freq = self._spin(50)
        self.freq_sep = QtWidgets.QLabel("至")
        self.high = self._spin(70)
        self.freq.setToolTip("陷波中心频率、低通或高通截止频率、带通下限")
        self.high.setToolTip("带通上限")
        self.q = QtWidgets.QDoubleSpinBox()
        self.q.setRange(1, 100)
        self.q.setDecimals(1)
        self.q.setPrefix("Q ")
        self.q.setValue(5)
        self.extra_band = QtWidgets.QCheckBox("串联带通")
        self.extra_band.setToolTip(
            "在左侧滤波器之后再做一次带通。选择原始时只做这一级带通。\n"
            "串联两个带通时，重叠频段通过得最多。")
        self.band_low = self._spin(.5)
        self.band_high = self._spin(110)
        self.band_low.setToolTip("串联带通下限")
        self.band_high.setToolTip("串联带通上限")
        self.band_sep = QtWidgets.QLabel("至")
        for control in (self.view, self.mean_toggle, QtWidgets.QLabel("因果滤波"),
                        self.mode, self.freq, self.freq_sep, self.high, self.q, self.extra_band,
                        self.band_low, self.band_sep, self.band_high):
            options.addWidget(control)
        options.addStretch()
        self.spectrum_toggle = QtWidgets.QCheckBox("显示频谱")
        self.spectrum_toggle.setChecked(True)
        options.addWidget(self.spectrum_toggle)
        self.spn_bright = QtWidgets.QSpinBox()
        self.spn_bright.setRange(BRIGHTNESS_MIN, BRIGHTNESS_MAX)
        self.spn_bright.setSuffix(f" / {BRIGHTNESS_MAX}")
        self.spn_bright.setToolTip("回车或点击“启动 / 调光”同时发送当前光强和每档帧数。光强无设备回读。")
        self.spn_bright.lineEdit().returnPressed.connect(self.apply_brightness)
        self.spn_frames = QtWidgets.QSpinBox()
        self.spn_frames.setRange(SLOT_FRAMES_MIN, SLOT_FRAMES_MAX)
        self.spn_frames.setSuffix(" 帧")
        self.spn_frames.setToolTip(
            f"所选通道的全灭和五个波长共用，范围 {SLOT_FRAMES_MIN}～{SLOT_FRAMES_MAX}，"
            f"默认 {DEFAULT_SLOT_FRAMES}。启动、调光或应用帧数时一并发送。")
        self.duration = QtWidgets.QLabel()
        self.duration.setStyleSheet("color: #466070")
        self.spn_frames.valueChanged.connect(self._update_duration)
        self.btn_bright = QtWidgets.QPushButton("启动 / 调光")
        self.btn_bright.setToolTip("发送当前通道的光强和每档帧数。光强 0 仍为启动。")
        self.btn_bright.clicked.connect(self.apply_brightness)
        self.btn_frames = QtWidgets.QPushButton("应用帧数")
        self.btn_frames.setToolTip(self.btn_bright.toolTip())
        self.btn_frames.clicked.connect(self.apply_brightness)
        self.btn_stop = QtWidgets.QPushButton("停止通道")
        self.btn_stop.setToolTip("停止当前通道，保持串口连接。")
        self.btn_stop.clicked.connect(lambda: self._send_settings(False))
        self.auto_elapsed = QtWidgets.QLabel()
        self.auto_elapsed.setStyleSheet("color: #466070")
        self.auto_elapsed.setMinimumWidth(self.auto_elapsed.fontMetrics().horizontalAdvance("调光耗时 000.0 s"))
        self.auto_elapsed.setToolTip("当前通道从启动自动调光到锁定或退出的总用时，包含等待写入和换档。")
        self.auto_status = QtWidgets.QLabel()
        self.auto_status.setTextFormat(QtCore.Qt.PlainText)
        self.auto_status.setWordWrap(True)
        self.auto_status.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Preferred)
        self.channel.currentIndexChanged.connect(self._show_gear)
        self._enable_brightness(False)
        self._show_gear()
        controls = toolbar("光强")
        for widget in (self.spn_bright, QtWidgets.QLabel("每档"), self.spn_frames, self.duration):
            controls.addWidget(widget)
        controls.addStretch()
        for widget in (self.btn_bright, self.btn_frames, self.btn_stop):
            controls.addWidget(widget)
        layout.addLayout(controls)
        auto = toolbar("自动")
        auto.addWidget(self.auto_elapsed)
        auto.addSpacing(5)
        auto.addWidget(self.auto_status, 1)
        layout.addLayout(auto)
        layout.addLayout(options)
        self.info = QtWidgets.QLabel()
        self.info.setTextFormat(QtCore.Qt.PlainText)
        self.info.setWordWrap(True)
        self.info.setStyleSheet("color: #415568; padding: 4px 0 0; border-top: 1px solid #c5cdd3;")
        self.info.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Preferred)
        separator = QtWidgets.QFrame()
        separator.setFrameShape(QtWidgets.QFrame.HLine)
        separator.setFrameShadow(QtWidgets.QFrame.Sunken)
        layout.addWidget(separator)
        legend = QtWidgets.QHBoxLayout()
        key = "　".join(f'<span style="color:{COLORS[w]}">■ {LABELS[w]}</span>'
                       for w in (0., None, *WAVELENGTHS))
        bands = QtWidgets.QLabel(key)
        bands.setToolTip("全灭 00/00：各组均灭。等待 00/02：本组灭、其他组亮。\n"
                         "等待期间保留本组两路 ADC，连续参与滤波和频谱计算。")
        legend.addWidget(bands)
        legend.addStretch()
        self.spectrum_key = QtWidgets.QLabel()
        self.spectrum_key.setToolTip("频谱始终使用分组平均前的逐帧数据，保留原采样率。")
        legend.addWidget(self.spectrum_key)
        layout.addLayout(legend)
        self.panels = [DetectorPlot(i) for i in range(2)]
        for panel in self.panels:
            layout.addWidget(panel, 1)
        layout.addWidget(self.info)
        self.panels[1].plot.setXLink(self.panels[0].plot)
        self.panels[1].spectrum.setXLink(self.panels[0].spectrum)
        self.spectrum_toggle.toggled.connect(self.toggle_spectrum)
        for cb in (self.channel, self.view):
            cb.currentIndexChanged.connect(self.mark_dirty)
        self.mode.currentIndexChanged.connect(self.filter_changed)
        self.extra_band.toggled.connect(self.filter_changed)
        for spin in (self.freq, self.high, self.q, self.band_low, self.band_high):
            spin.valueChanged.connect(self.filter_changed)
        self.filter_changed()

    @staticmethod
    def _spin(value):
        spin = QtWidgets.QDoubleSpinBox()
        spin.setDecimals(1)
        spin.setRange(.1, SAMPLE_RATE_HZ / 2 - .1)
        spin.setValue(value)
        spin.setSuffix(" Hz")
        return spin

    def _set_spans(self):
        index = self.view.currentIndex()
        self.view.clear()
        for span in (int(5 * self.sample_rate_hz), 600, 1200, HISTORY, 250, 100):
            self.view.addItem(f"{span} 帧 ({span / self.sample_rate_hz:g} s)", span)
        self.view.setCurrentIndex(max(index, 0))

    def _set_rate(self, rate):
        self.sample_rate_hz = rate
        self._set_spans()
        for spin in (self.freq, self.high, self.band_low, self.band_high):
            with QtCore.QSignalBlocker(spin):
                spin.setMaximum(rate / 2 - .1)
        for panel in self.panels:
            panel.sample_rate_hz = rate
            panel.reset_view()
        self._update_duration(self.spn_frames.value())
        self.filter_changed()

    def mark_dirty(self):
        self.dirty = True

    def toggle_spectrum(self, enabled):
        self.spectrum_key.setVisible(enabled)
        for panel in self.panels:
            panel.show_spectrum(enabled)
        self.dirty = True

    def filter_changed(self):
        mode = self.mode.currentData()
        self.freq.setVisible(mode != "none")
        self.high.setVisible(mode == "bandpass")
        self.freq_sep.setVisible(mode == "bandpass")
        self.q.setVisible(mode == "notch")
        enabled = self.extra_band.isChecked()
        for control in (self.band_low, self.band_sep, self.band_high):
            control.setVisible(enabled)
        band = (self.band_low.value(), self.band_high.value()) if enabled else None
        self.filter_error = ""
        try:
            self.sos = design_filter(mode, self.freq.value(), self.high.value(), self.q.value(), band,
                                     sample_rate_hz=self.sample_rate_hz)
        except ValueError as exc:
            self.sos = None
            self.filter_error = f"{exc}，当前显示原始值"
        key = f'<span style="color:{RAW_COLOR}">━ 原始</span>'
        if self.sos is not None:
            label = "串联后" if enabled and mode != "none" else "滤波后"
            key += f'　<span style="color:{FILTERED_COLOR}">━ {label}</span>'
        self.spectrum_key.setText('逐帧频谱　' + key + '　<span style="color:#61707a">┊ 50 Hz</span>')
        for buffers in (self.buffers, self.frozen):
            if buffers is not None:
                for trace in buffers.values():
                    trace.set_filter(self.sos)
        self.dirty = True

    def _update_duration(self, count):
        self.duration.setText(f"{1000 * count / self.sample_rate_hz:g} ms / 档")

    def _enable_brightness(self, enabled):
        self._ready = enabled
        for widget in (self.spn_bright, self.spn_frames, self.btn_bright, self.btn_frames, self.btn_stop):
            widget.setEnabled(enabled)
        self._show_auto()

    def _show_gear(self):
        ch = self.channel.currentData()
        self.spn_bright.setValue(self._requested_gear.get(ch, BRIGHTNESS_DEFAULT))
        self.spn_frames.setValue(self._requested_frames.get(ch, DEFAULT_SLOT_FRAMES))
        with QtCore.QSignalBlocker(self.spn_auto_max):
            self.spn_auto_max.setValue(self._auto_max[ch])
        self._show_auto()

    def _save_auto_start(self, checked):
        self._settings.setValue(AUTO_START_KEY, checked)
        self._settings.sync()

    def _set_auto_limit(self, limit):
        self._auto_max[self.channel.currentData()] = limit
        self._show_auto()

    def _show_auto_time(self):
        times = self._auto_times.get(self.channel.currentData())
        if times is None:
            self.auto_elapsed.setText("调光耗时 —")
            return
        start, end = times
        elapsed = (time.perf_counter() if end is None else end) - start
        self.auto_elapsed.setText(f"调光耗时 {elapsed:.1f} s")

    def _show_auto(self):
        self._show_auto_time()
        ch = self.channel.currentData()
        self.spn_auto_max.setEnabled(ch not in self._auto and self._startup_channel is None)
        start = middle_gear(1, self._auto_max[ch])
        message = self._auto_note.get(ch, f"{AUTO_GOAL}　·　二分试调，首档 {start}")
        others = [f"CH{n}" for n in self._auto if n != ch]
        if others:
            message += "　·　" + "、".join(others) + " 调光中"
        self.auto_status.setText(f"CH{ch}　{message}")

    def _start_auto(self, ch, count):
        limit = self._auto_max[ch]
        try:
            control = AutoBrightness(ch, max_gear=limit, slot_frames=count, criteria=AUTO_CRITERIA)
        except ValueError as exc:
            self._auto_note[ch] = f"未启动调光，{exc}"
            self._show_auto()
            return
        self._auto[ch] = control
        self._auto_times[ch] = (time.perf_counter(), None)
        self._try_gear(ch, control.start_gear, "开始二分试调")

    def _try_gear(self, ch, gear, reason):
        self._auto_pending[ch] = time.perf_counter()
        self._auto_note[ch] = f"{reason}，等待写入 {gear} 档"
        if ch == self.channel.currentData():
            self.spn_bright.setValue(gear)
        self._queue_command(True, ch, gear, self._auto[ch].slot_frames)

    def _finish_auto(self, ch):
        # 停止本路计时并撤销调光，迟到的写完回调不能重新启动调光。
        if self._auto.pop(ch, None) is not None:
            start, _ = self._auto_times[ch]
            self._auto_times[ch] = (start, time.perf_counter())
        self._auto_pending.pop(ch, None)

    def _clear_auto(self):
        self._auto.clear()
        self._auto_pending.clear()
        self._auto_times.clear()

    def _exit_auto(self, ch, reason):
        self._finish_auto(ch)
        self._auto_note[ch] = f"{reason}　·　调光已退出，未发送停灯指令"
        self._show_auto()

    def _check_auto(self):
        now = time.perf_counter()
        for ch, control in list(self._auto.items()):
            if ch in self._auto_pending:
                if now - self._auto_pending[ch] > WRITE_TIMEOUT_S:
                    self._exit_auto(ch, "调光指令写入超时")
            elif event := control.check_timeout(now):
                self._exit_auto(ch, event.reason)
        if self.channel.currentData() in self._auto:
            self._show_auto_time()

    def _feed_auto(self, frames):
        for ch, control in list(self._auto.items()):
            if ch in self._auto_pending:
                continue
            event = control.feed(frames)
            if event is None:
                continue
            if event.action == "adjust":
                self._try_gear(ch, event.next_gear, event.reason)
            elif event.action in ("locked", "limited"):
                self._finish_auto(ch)
                label = "已锁定" if event.action == "locked" else "保留"
                warning = "　·　暗电平偏高，请复核" if event.dark_warning else ""
                self._auto_note[ch] = (f"{label} {event.gear} 档　·　试调 {control.trials} 次　·　"
                                       f"{event.reason}{warning}")
                self._show_auto()
            else:
                self._exit_auto(ch, event.reason)

    def apply_brightness(self):
        self._send_settings(True)

    def _send_settings(self, run):
        # 手动指令始终接管当前通道，其余通道继续试调或保持锁定。
        ch = self.channel.currentData()
        self._finish_auto(ch)
        self._auto_owned.discard(ch)
        self._auto_note.pop(ch, None)
        self._queue_command(run, ch, self.spn_bright.value(), self.spn_frames.value())

    def _queue_command(self, run, ch, gear, count):
        if self.worker is None or not self._ready or not self.worker.isRunning():
            return
        if run and ch in self._auto:
            self._auto_owned.add(ch)
        frame = build_cmd(run, gear if run else 0, ch, count)
        self._last_write.pop(ch, None)
        self._last_command[ch] = frame
        self._requested_gear[ch] = gear
        self._requested_frames[ch] = count
        if self.buffers[ch].slot_frames != count:
            self.buffers[ch].set_slot_frames(count)
        self.worker.send(frame)
        self._show_auto()
        self.refresh()

    def _on_command_written(self, frame):
        run, gear, ch = command_fields(frame)
        if frame != self._last_command.get(ch) or ch in self._last_write:
            return  # 同通道又提交了不同的设置，等待最新指令写完。
        self._last_write[ch] = QtCore.QTime.currentTime().toString("HH:mm:ss.zzz")
        if run and ch in self._auto_pending:
            self._auto_pending.pop(ch)
            control = self._auto[ch]
            control.on_written(gear, time.perf_counter())
            self._auto_note[ch] = f"第 {control.trials} 次试调　·　正在评估 {gear} 档　·　{AUTO_GOAL}"
        self._show_auto()
        self.refresh()
        if self._disconnect_timer.isActive() and not self._stops_pending():
            self._finish_disconnect()

    def refresh_ports(self):
        from serial.tools import list_ports

        previous = self.port.currentText().strip() or DEFAULT_PORT
        self.port.clear()
        try:
            self.port.addItems([p.device for p in list_ports.comports()])
        except OSError as exc:
            self.source = f"无法枚举串口 · {exc}"
        if not self.port.count() or self.port.findText(previous) >= 0:
            self.port.setCurrentText(previous)

    def _stops_pending(self):
        return any(ch not in self._last_write and not command_fields(cmd)[0]
                   for ch, cmd in self._last_command.items())

    def _disconnect(self):
        if not self.link.isEnabled():
            return
        self.link.setEnabled(False)
        self._startup_channel = None
        # send 只会排队。对仍由自动模式管理的通道先停灯，等串口写完再退出线程。
        self._clear_auto()
        for ch in self._auto_owned:
            self._auto_note[ch] = "正在断开，已请求停灯"
            self._queue_command(False, ch, self._requested_gear[ch], self._requested_frames[ch])
        self._auto_owned.clear()
        self._enable_brightness(False)
        if self._stops_pending() and self.worker.isRunning():
            self.source = "等待停止指令写入串口"
            self._disconnect_timer.start(int(WRITE_TIMEOUT_S * 1000))
        else:
            self._finish_disconnect()

    def _finish_disconnect(self):
        self._disconnect_timer.stop()
        if self._stops_pending():
            self.error = True
            self.source = "停止指令写入未确认，请检查设备"
        self.worker.stop()

    def toggle_serial(self):
        if self.worker is not None:
            self._disconnect()
            return
        port = self.port.currentText().strip()
        try:
            baud = int(self.baud.currentText())
            if not port or not 0 < baud <= 10_000_000:
                raise ValueError
        except ValueError:
            self.source = "请填写串口及有效波特率"
            return
        self.pause.setChecked(False)
        self.buffers = self._empty_buffers()
        self._set_rate(SAMPLE_RATE_HZ)
        self.worker = SerialWorker(port, baud)
        self.worker.commandWritten.connect(self._on_command_written)
        self.worker.framesReady.connect(self.on_frames)
        self.worker.failed.connect(self.failed)
        self.worker.statusMsg.connect(self.serial_status)
        self.worker.finished.connect(self.finished)
        self.link.setText("断开")
        for widget in (self.port, self.scan, self.baud, self.open_file):
            widget.setEnabled(False)
        self.source = f"正在打开 {port}"
        self.error = False
        self._startup_channel = self.channel.currentData()
        self.chk_auto_start.setEnabled(False)
        self._show_auto()
        self.worker.start()

    def serial_status(self, message):
        if not self.error:
            self.source = message
            ready = message.startswith("已连接") and self.link.isEnabled() and not self.closing
            self._enable_brightness(ready)
            if ready and self._startup_channel is not None:
                selected = self._startup_channel
                self._startup_channel = None  # 同一次连接的重复状态通知不再触发启动
                if self.chk_auto_start.isChecked():
                    # 只启动前额两路，协议支持的其他通道仍需手动启动。
                    for ch in (1, 2):
                        self._start_auto(ch, DEFAULT_SLOT_FRAMES)
                else:
                    self._queue_command(True, selected, BRIGHTNESS_DEFAULT, DEFAULT_SLOT_FRAMES)

    def failed(self, message):
        if self._auto_owned or self._stops_pending():
            message += "，无法确认停灯，请检查设备"
        self._clear_auto()
        self._auto_owned.clear()
        self._enable_brightness(False)
        self.error = True
        self.source = message

    def finished(self):
        self._disconnect_timer.stop()
        self._clear_auto()
        self._auto_owned.clear()
        self._auto_note.clear()
        self.chk_auto_start.setEnabled(True)
        self._enable_brightness(False)
        self._startup_channel = None
        self._requested_gear.clear()
        self._requested_frames.clear()
        self._last_command.clear()
        self._last_write.clear()
        self._show_gear()
        self.worker.deleteLater()
        self.worker = None
        self.link.setText("连接")
        for widget in (self.port, self.scan, self.baud, self.open_file, self.link):
            widget.setEnabled(True)
        if self.closing:
            self.close()

    def on_frames(self, frames):
        # 暂停、因果滤波和均值显示不改变调光输入。
        if self._auto:
            self._feed_auto(frames)
        feed_pairs(self.buffers, frames)
        if self.frozen is None:
            self.dirty = True

    def freeze(self, paused):
        import copy

        # 只冻结显示。串口继续接收，恢复后直接查看最新数据。
        self.frozen = copy.deepcopy(self.buffers) if paused else None
        self.pause.setText("继续" if paused else "暂停")
        self.dirty = True

    def choose_file(self):
        name, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "打开双探测器归档", str(DEFAULT_DIR), "原始归档和时序记录 (*.srsraw *.json)")
        if name:
            self.load_archive(Path(name))

    def load_archive(self, path):
        if self.worker is not None:
            return False
        try:
            buffers = self._empty_buffers()
            if path.suffix.lower() == ".json":
                # 串口时序记录保留了原始字节流，允许从半帧开始。按组帧序绘制。
                capture = json.loads(path.read_text(encoding="utf-8-sig"))
                if not isinstance(capture, dict) or not isinstance(capture.get("rxhex"), str):
                    raise ValueError("请选择含 rxhex 的串口时序记录")
                stream = FrameStream(wire_format=WIRE_GROUPED)
                data = bytes.fromhex(capture["rxhex"])
                for start in range(0, len(data), 8192):
                    feed_pairs(buffers, stream.feed(data[start:start + 8192]))
                rate = _capture_rate(capture, stream)
            else:
                header = read_header(path)
                version = header.get("wire_format")
                rate = archive_sample_rate(header)
                if version not in DUAL_FORMATS:
                    raise ValueError("仅支持双探测器同帧归档")
                stream = FrameStream(wire_format=version, sample_rate_hz=rate)
                for t, raw in read_records(path, last=(HISTORY + SLOT_FRAMES_MAX) * len(CHANNELS_ALL)):
                    feed_pairs(buffers, stream.feed(raw, t_host=t))
            if not stream.channels_seen:
                raise ValueError("没有可解析的数据帧")
        except (OSError, ValueError, AttributeError) as exc:
            QtWidgets.QMessageBox.warning(self, "打开失败", str(exc))
            return False
        self.pause.setChecked(False)
        self.buffers = buffers
        self._set_rate(rate)
        if self.channel.currentData() not in stream.channels_seen:
            self.channel.setCurrentIndex(self.channel.findData(stream.channels_seen[0]))
        self.source = f"归档末段 · {path.name}"
        self.dirty = True
        self.refresh()
        return True

    def refresh(self):
        ch = self.channel.currentData()
        trace = (self.frozen or self.buffers)[ch]
        span = self.view.currentData()
        mode = self.mode.currentData()
        if self.dirty:
            self.dirty = False
            series = make_series(trace, span, self.filter_error)
            steps = mean_steps(*slot_means(trace, span)) if self.mean_toggle.isChecked() else None
            for panel in self.panels:
                panel.display(series, span, steps)
            if self.spectrum_toggle.isChecked():
                _, raw, values, _, _ = series
                spectra = None
                if raw.shape[1] >= 10:
                    spectra = spectrum_db(raw, values if trace.sos is not None else None,
                                          sample_rate_hz=self.sample_rate_hz)
                for panel in self.panels:
                    panel.display_spectrum(spectra)

        state = self.source
        if self.frozen is not None:
            state += "  ·  已暂停显示"
        elif self.worker is not None and trace.updated and time.monotonic() - trace.updated > 2:
            state += "  ·  暂无新帧，保留上次波形"
        if trace.incomplete:
            state += f"  ·  非完整档 {trace.incomplete}"
        settings = f"通道 {ch}  ·  档内采样率 {self.sample_rate_hz:g} Hz  ·  {self.view.currentText()}"
        if self.btn_bright.isEnabled():
            if ch in self._last_command:
                frame = self._last_command[ch]
                run, gear, _ = command_fields(frame)
                count = command_slot_frames(frame)
                stamp = self._last_write.get(ch)
                settings += f"  ·  {stamp} 已写入串口" if stamp else "  ·  等待写入串口"
                settings += f"  ·  光强 {gear} 档（光强无回读）" if run else "  ·  停止"
                settings += f" / 每档 {count} 帧"
            else:
                settings += "  ·  未下发设置，光强框按回车或点击“启动 / 调光”"
        if trace.last_light:
            wl, count = trace.last_light
            settings += (f"  ·  上一亮档 {wl:g} nm 实收 {count} 帧"
                         f"（{1000 * count / self.sample_rate_hz:g} ms）")
        if self.sos is not None:
            stages = []
            if mode != "none":
                first = f"{self.mode.currentText()} {self.freq.value():g}"
                if mode == "bandpass":
                    first += f"–{self.high.value():g}"
                first += " Hz"
                if mode == "notch":
                    first += f"  Q {self.q.value():g}"
                stages.append(first)
            if self.extra_band.isChecked():
                stages.append(f"带通 {self.band_low.value():g}–{self.band_high.value():g} Hz")
            settings += "  ·  连续因果" + " → ".join(stages)
        else:
            settings += "  ·  原始 ADC"
        if self.mean_toggle.isChecked():
            ms = 1000 * MEAN_FRAMES / self.sample_rate_hz
            settings += f" → 每 {MEAN_FRAMES} 帧平均（{ms:g} ms）"
        self.info.setText(state + "\n" + settings)

    def reset_views(self):
        for panel in self.panels:
            panel.reset_view()

    def closeEvent(self, event):  # noqa: N802
        if self.worker is not None:
            self.closing = True
            event.ignore()
            self._disconnect()
            return
        self.timer.stop()
        super().closeEvent(event)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, help="载入双探测器 .srsraw 归档或含 rxhex 的时序 JSON")
    args = parser.parse_args(argv)
    app = QtWidgets.QApplication(sys.argv[:1])
    viewer = DualRawViewer()
    viewer.show()
    if args.archive:
        viewer.load_archive(args.archive)
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
