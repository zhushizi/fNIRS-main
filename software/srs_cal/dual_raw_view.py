# -*- coding: utf-8 -*-
"""在一个窗口上下查看近端和远端逐帧 ADC。可直接运行，或在 software/ 下运行
python -m srs_cal.dual_raw_view [--archive 文件.srsraw]。

上图为近端 3 cm，下图为远端 4 cm，均按接收顺序显示一条曲线。
启用滤波后按接收顺序单向处理，跨灭灯、波长和扫描周期保留状态。
可在当前滤波器后串联一级独立带通，原始模式下也可单独启用该带通。
右侧频谱取当前帧窗口的连续数据，比较原始和滤波后的功率谱密度。
连接和切换通道时不发指令。点击“应用光强”会启动所选通道并设置其光源档位。
"""

from __future__ import annotations

import argparse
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

from srs_cal.acquire import ADC_FULL_SCALE, BAUDRATES, DEFAULT_PORT, SerialWorker
from srs_cal.archive import DEFAULT_DIR, read_header, read_records
from srs_cal.filter_view import FILTERS, WAVELENGTHS
from srs_cal.protocol import (
    BRIGHTNESS_DEFAULT, BRIGHTNESS_MAX, BRIGHTNESS_MIN,
    CHANNELS_ALL, DEFAULT_BAUD, SAMPLE_RATE_HZ, SAMPLES_PER_SLOT, WIRE_PAIRED,
    FrameStream, build_brightness,
)

N = SAMPLES_PER_SLOT
HISTORY = 3000
COLORS = dict(zip(WAVELENGTHS, ("#ce3435", "#d57400", "#00855a", "#1464af", "#8441b7")))
COLORS[0.] = "#5c6877"
LABELS = {w: f"{w:g} nm" if w else "灭灯" for w in COLORS}
RAW_COLOR = "#173e58"
FILTERED_COLOR = "#c05219"
MAINS_HZ = 50.0


def design_filter(mode, frequency, upper, quality, extra_band=None):
    """按信号经过的顺序拼接二阶节，由同一个单向 sosfilt 维护各级状态。"""
    sos = None
    if mode == "notch":
        b, a = signal.iirnotch(frequency, quality, fs=SAMPLE_RATE_HZ)
        sos = np.array([np.r_[b, a]])
    elif mode != "none":
        if mode == "bandpass" and upper <= frequency:
            raise ValueError("带通上限须大于下限")
        cutoff = (frequency, upper) if mode == "bandpass" else frequency
        sos = signal.butter(2, cutoff, btype=mode, fs=SAMPLE_RATE_HZ, output="sos")
    if extra_band is not None:
        low, high = extra_band
        if high <= low:
            raise ValueError("串联带通上限须大于下限")
        band = signal.butter(2, (low, high), btype="bandpass", fs=SAMPLE_RATE_HZ, output="sos")
        sos = band if sos is None else np.vstack((sos, band))
    return sos


class Traces:
    """每通道独立维护原始帧和连续滤波状态，近远端分别占一列。"""

    def __init__(self, sos=None):
        self.rows = deque(maxlen=HISTORY + N)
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

    def append(self, far, near):
        key = (far.cycle_id, far.wavelength_nm)
        if key != self.last:
            if self.last is not None:
                # 打开串口或截取归档尾部时可能从半档开始，不计作丢帧。
                if not self.first_slot and self.number != N:
                    self.incomplete += 1
                self.first_slot = False
            self.number = 0
            self.last = key
        self.number += 1
        self.rows.append((self.number, far.wavelength_nm, near.adc, far.adc))
        if self.sos is not None:
            self._filter(np.array([[near.adc, far.adc]], dtype=float))
        self.updated = time.monotonic()


def feed_pairs(buffers, frames):
    # paired 模式下 FrameStream 每次 feed 都输出完整的 (4 cm, 3 cm) 对。
    pairs = iter(frames)
    for far, near in zip(pairs, pairs):
        buffers[far.channel].append(far, near)


def make_series(trace, span, error=""):
    """仅截取显示窗口，档位边界只用于背景色带。"""
    rows = np.asarray(list(trace.rows)[-span:], dtype=float).reshape(-1, 4)
    x = np.arange(1 - len(rows), 1)
    raw = rows[:, 2:].T
    values = raw
    if trace.sos is not None:
        values = np.asarray(list(trace.filtered)[-span:], dtype=float).reshape(-1, 2).T
    cuts = np.unique(np.r_[0, np.flatnonzero(rows[:, 0] == 1), len(rows)])
    sections = [(i, j, rows[i, 1]) for i, j in zip(cuts[:-1], cuts[1:])]
    return x, raw, values, sections, error


def spectrum_db(raw, filtered=None):
    """沿最后一维计算单边功率谱密度，0 dB 对应 1 ADC 计数²/Hz。"""
    samples = raw[None, ...] if filtered is None else np.stack((raw, filtered))
    frequency, psd = signal.periodogram(
        samples, fs=SAMPLE_RATE_HZ, window="hann", detrend="constant", scaling="density")
    return frequency, 10 * np.log10(np.maximum(psd, 1e-12))


class DetectorPlot(QtWidgets.QWidget):
    def __init__(self, detector):
        super().__init__()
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
        row.addWidget(self.status, 1)
        layout.addLayout(row, 0, 0)

        self.plot = pg.PlotWidget(background="#ffffff")
        layout.addWidget(self.plot, 1, 0)
        self.spectrum_status = QtWidgets.QLabel()
        self.spectrum_status.setStyleSheet("color: #466070")
        self.spectrum_status.setWordWrap(True)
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
            "含灭灯和切灯瞬态。虚线标记 50 Hz，上方读数取最接近的频点。")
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
        self.spectrum.setXRange(0, SAMPLE_RATE_HZ / 2, padding=0)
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

    def display(self, series, span):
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
        displayed = values[self.detector]
        if len(x):
            self.curve.setData(x, displayed, connect="finite")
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
            if clips.any():
                counts = {w: 0 for w in COLORS}
                for i, j, w in sections:
                    counts[w] += int(clips[i:j].sum())
                details = "  ".join(f"{LABELS[w]} ×{n}" for w, n in counts.items() if n)
                status.append(f"原始削顶 {clips.sum()} 帧（{details}）")
            else:
                status.append("原始峰值 {0:,.0f}".format(y.max()))
        self.status.setText("   ·   ".join(status))
        self.status.setStyleSheet("color: #bc2635" if error or clips.any() else "color: #466070")


class DualRawViewer(QtWidgets.QWidget):
    """上下两图共用横轴、串口和滤波设置，纵轴独立缩放。"""

    def __init__(self):
        super().__init__()
        self.setWindowTitle("fNIRS 双探测器原始波形")
        area = QtWidgets.QApplication.primaryScreen().availableGeometry()
        self.resize(min(1200, area.width() - 32), min(860, area.height() - 60))
        self.worker = None
        self._requested_gear = {}  # 仅记录本次连接中各通道的调光请求，数据帧不回传档位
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
        self.timer.timeout.connect(self.refresh)
        self.timer.start(80)
        self.refresh()

    @staticmethod
    def _empty_buffers(sos=None):
        return {ch: Traces(sos) for ch in CHANNELS_ALL}

    def _build(self):
        layout = QtWidgets.QVBoxLayout(self)
        row = QtWidgets.QHBoxLayout()
        self.port = QtWidgets.QComboBox()
        self.port.setEditable(True)
        self.port.setMinimumContentsLength(6)
        self.port.setToolTip("连接时不自动改变光强")
        self.baud = QtWidgets.QComboBox()
        self.baud.addItems(BAUDRATES)
        self.baud.setEditable(True)
        self.baud.setToolTip("波特率")
        self.baud.setCurrentText(str(DEFAULT_BAUD))
        self.scan = QtWidgets.QPushButton("刷新")
        self.scan.clicked.connect(self.refresh_ports)
        self.link = QtWidgets.QPushButton("连接")
        self.link.clicked.connect(self.toggle_serial)
        self.open_file = QtWidgets.QPushButton("打开归档")
        self.open_file.clicked.connect(self.choose_file)
        self.pause = QtWidgets.QPushButton("暂停")
        self.pause.setCheckable(True)
        self.pause.toggled.connect(self.freeze)
        self.channel = QtWidgets.QComboBox()
        for ch in CHANNELS_ALL:
            self.channel.addItem(f"通道 {ch}", ch)
        reset = QtWidgets.QPushButton("恢复缩放")
        reset.clicked.connect(self.reset_views)
        for control in (self.port, self.scan, self.baud, self.link, self.open_file,
                        self.channel, self.pause, reset):
            row.addWidget(control)
        layout.addLayout(row)

        options = QtWidgets.QHBoxLayout()
        self.view = QtWidgets.QComboBox()
        for span in (600, 1200, HISTORY, 250, 100):
            self.view.addItem(f"{span} 帧", span)
        self.mode = QtWidgets.QComboBox()
        self.mode.addItem("原始", "none")
        self.mode.setToolTip("连续因果滤波，跨波长保留状态。切灯后可能出现短暂拖尾或振铃。")
        for name, key in FILTERS:
            if key != "none":
                self.mode.addItem(name, key)
        self.freq = self._spin(50)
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
        for control in (QtWidgets.QLabel("窗口"), self.view, QtWidgets.QLabel("因果滤波"),
                        self.mode, self.freq, self.high, self.q, self.extra_band,
                        self.band_low, self.band_sep, self.band_high):
            options.addWidget(control)
        options.addStretch()
        self.spn_bright = QtWidgets.QSpinBox()
        self.spn_bright.setRange(BRIGHTNESS_MIN, BRIGHTNESS_MAX)
        self.spn_bright.setSuffix(f" / {BRIGHTNESS_MAX}")
        self.spn_bright.setToolTip("所选通道的光源档位，五个波长共用。输入值不代表设备回读。")
        self.btn_bright = QtWidgets.QPushButton("应用光强")
        self.btn_bright.setToolTip("发送启动及调光指令，仅作用于所选通道。0 档不等于停止指令。")
        self.btn_bright.clicked.connect(self.apply_brightness)
        self.channel.currentIndexChanged.connect(self._show_gear)
        self._show_gear()
        self._enable_brightness(False)
        options.addWidget(QtWidgets.QLabel("光强"))
        options.addWidget(self.spn_bright)
        options.addWidget(self.btn_bright)
        layout.addLayout(options)
        self.info = QtWidgets.QLabel()
        self.info.setTextFormat(QtCore.Qt.PlainText)
        self.info.setWordWrap(True)
        self.info.setStyleSheet("color: #415568")
        layout.addWidget(self.info)
        legend = QtWidgets.QHBoxLayout()
        key = "　".join(f'<span style="color:{COLORS[w]}">■ {LABELS[w]}</span>'
                       for w in (0., *WAVELENGTHS))
        legend.addWidget(QtWidgets.QLabel(key))
        legend.addStretch()
        self.spectrum_toggle = QtWidgets.QCheckBox("显示频谱")
        self.spectrum_toggle.setChecked(True)
        legend.addWidget(self.spectrum_toggle)
        self.spectrum_key = QtWidgets.QLabel()
        legend.addWidget(self.spectrum_key)
        layout.addLayout(legend)
        self.panels = [DetectorPlot(i) for i in range(2)]
        for panel in self.panels:
            layout.addWidget(panel, 1)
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
        self.q.setVisible(mode == "notch")
        enabled = self.extra_band.isChecked()
        for control in (self.band_low, self.band_sep, self.band_high):
            control.setVisible(enabled)
        band = (self.band_low.value(), self.band_high.value()) if enabled else None
        self.filter_error = ""
        try:
            self.sos = design_filter(mode, self.freq.value(), self.high.value(), self.q.value(), band)
        except ValueError as exc:
            self.sos = None
            self.filter_error = f"{exc}，当前显示原始值"
        key = f'<span style="color:{RAW_COLOR}">━ 原始</span>'
        if self.sos is not None:
            label = "串联后" if enabled and mode != "none" else "滤波后"
            key += f'　<span style="color:{FILTERED_COLOR}">━ {label}</span>'
        self.spectrum_key.setText(key + '　<span style="color:#61707a">┊ 50 Hz</span>')
        for buffers in (self.buffers, self.frozen):
            if buffers is not None:
                for trace in buffers.values():
                    trace.set_filter(self.sos)
        self.dirty = True

    def _enable_brightness(self, enabled):
        self.spn_bright.setEnabled(enabled)
        self.btn_bright.setEnabled(enabled)

    def _show_gear(self):
        ch = self.channel.currentData()
        self.spn_bright.setValue(self._requested_gear.get(ch, BRIGHTNESS_DEFAULT))

    def apply_brightness(self):
        if self.worker is None or not self.btn_bright.isEnabled() or not self.worker.isRunning():
            return
        ch = self.channel.currentData()
        gear = self.spn_bright.value()
        self.worker.send(build_brightness(gear, ch))
        self._requested_gear[ch] = gear
        # 调光只重置档位计数，保留滤波状态以观察调光瞬态。
        self.buffers[ch].last = None
        self.buffers[ch].first_slot = True
        self.refresh()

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

    def toggle_serial(self):
        if self.worker is not None:
            self._enable_brightness(False)
            self.link.setEnabled(False)
            self.worker.stop()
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
        self.buffers = self._empty_buffers(self.sos)
        self.dirty = True
        self.worker = SerialWorker(port, baud)
        self.worker.framesReady.connect(self.on_frames)
        self.worker.failed.connect(self.failed)
        self.worker.statusMsg.connect(self.serial_status)
        self.worker.finished.connect(self.finished)
        self.link.setText("断开")
        for widget in (self.port, self.scan, self.baud, self.open_file):
            widget.setEnabled(False)
        self.source = f"正在打开 {port}"
        self.error = False
        self.worker.start()

    def serial_status(self, message):
        if not self.error:
            self.source = message
            self._enable_brightness(message.startswith("已连接") and self.link.isEnabled()
                                    and not self.closing)

    def failed(self, message):
        self._enable_brightness(False)
        self.error = True
        self.source = message

    def finished(self):
        self._enable_brightness(False)
        self._requested_gear.clear()
        self._show_gear()
        self.worker.deleteLater()
        self.worker = None
        self.link.setText("连接")
        for widget in (self.port, self.scan, self.baud, self.open_file, self.link):
            widget.setEnabled(True)
        if self.closing:
            self.close()

    def on_frames(self, frames):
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
            self, "打开双探测器归档", str(DEFAULT_DIR), "原始归档 (*.srsraw)")
        if name:
            self.load_archive(Path(name))

    def load_archive(self, path):
        if self.worker is not None:
            return False
        try:
            if read_header(path).get("wire_format") != WIRE_PAIRED:
                raise ValueError("仅支持新版双探测器同帧归档")
            buffers = self._empty_buffers()
            stream = FrameStream(wire_format=WIRE_PAIRED)
            for t, raw in read_records(path, last=(HISTORY + N) * len(CHANNELS_ALL)):
                feed_pairs(buffers, stream.feed(raw, t_host=t))
            if not stream.channels_seen:
                raise ValueError("没有可解析的数据帧")
        except (OSError, ValueError, AttributeError) as exc:
            QtWidgets.QMessageBox.warning(self, "打开失败", str(exc))
            return False
        self.pause.setChecked(False)
        self.buffers = buffers
        for trace in buffers.values():
            trace.set_filter(self.sos)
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
            for panel in self.panels:
                panel.display(series, span)
            if self.spectrum_toggle.isChecked():
                _, raw, values, _, _ = series
                spectra = None
                if raw.shape[1] >= 10:
                    spectra = spectrum_db(raw, values if trace.sos is not None else None)
                for panel in self.panels:
                    panel.display_spectrum(spectra)

        state = self.source
        if self.frozen is not None:
            state += "  ·  已暂停显示"
        elif self.worker is not None and trace.updated and time.monotonic() - trace.updated > 2:
            state += "  ·  暂无新帧，保留上次波形"
        if trace.incomplete:
            state += f"  ·  非完整档 {trace.incomplete}"
        settings = f"通道 {ch}  ·  {SAMPLE_RATE_HZ:g} Hz  ·  {self.view.currentText()}"
        if self.btn_bright.isEnabled():
            gear = self._requested_gear.get(ch)
            settings += "  ·  未调光" if gear is None else f"  ·  光强请求 {gear} 档（无回读）"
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
        self.info.setText(state + "  ·  " + settings)

    def reset_views(self):
        for panel in self.panels:
            panel.reset_view()

    def closeEvent(self, event):  # noqa: N802
        if self.worker is not None:
            self.closing = True
            self._enable_brightness(False)
            event.ignore()
            self.worker.stop()
            return
        self.timer.stop()
        super().closeEvent(event)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, help="载入新版 .srsraw 归档末段")
    args = parser.parse_args(argv)
    app = QtWidgets.QApplication(sys.argv[:1])
    viewer = DualRawViewer()
    viewer.show()
    if args.archive:
        viewer.load_archive(args.archive)
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
