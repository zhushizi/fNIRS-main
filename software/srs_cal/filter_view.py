# -*- coding: utf-8 -*-
"""查看新串口协议的逐帧滤波效果。运行：python -m srs_cal.filter_view。"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from PyQt5 import QtCore, QtWidgets
from scipy import signal

# 直接运行 .py 时，Python 的搜索路径从 srs_cal/ 开始，补上包所在的 software/。
if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from srs_cal.serial_io import BAUDRATES, DEFAULT_PORT  # noqa: E402
from srs_cal.workers import SerialWorker  # noqa: E402
from srs_cal.archive import DEFAULT_DIR, archive_sample_rate, read_header, read_records  # noqa: E402
from srs_cal.protocol import (  # noqa: E402
    ADC_FULL_SCALE, CHANNELS_ALL, DISTANCES_CM as DISTANCES, FrameStream,
    SAMPLE_RATE_HZ, SAMPLES_PER_SLOT, WAVELENGTHS_NM as WAVELENGTHS,
    DUAL_FORMATS, is_complete_slot,
)


FILTERS = (("陷波", "notch"), ("低通", "lowpass"), ("高通", "highpass"),
           ("带通", "bandpass"), ("直通", "none"))


class SlotBuffer:
    """按通道保留完整波长档。档码切换时封口，每个探测器须有100个读数。"""

    def __init__(self) -> None:
        self.pending = {}
        self.latest = {}
        self.invalid = 0

    def feed(self, frames) -> bool:
        changed = False
        for f in frames:
            if f.is_waiting:
                continue
            channel = f.channel
            identity = f.slot_key
            pending = self.pending.get(channel)
            if pending is None or pending[0] != identity:
                if pending is not None:
                    (_, wavelength), counts, values = pending
                    if wavelength in WAVELENGTHS:
                        changed = True
                        if all(is_complete_slot(n) for n in counts):
                            self.latest[channel, wavelength] = np.asarray(values, dtype=float)
                        else:
                            self.invalid += 1
                pending = (identity, [0] * len(DISTANCES), [[] for _ in DISTANCES])
                self.pending[channel] = pending
            if f.is_dark:
                continue
            _, counts, values = pending
            detector = DISTANCES.index(f.distance_cm)
            counts[detector] += 1
            if counts[detector] <= SAMPLES_PER_SLOT:
                values[detector].append(f.adc)
        return changed


def filter_slot(values, mode: str, frequency: float, upper: float, quality: float,
                *, sample_rate_hz=SAMPLE_RATE_HZ):
    """在同一档内做双向滤波，输入可包含远近两个探测器。"""
    if mode == "none":
        return values.copy()
    nyquist = sample_rate_hz / 2
    if not 0 < frequency < nyquist:
        raise ValueError(f"频率须大于 0 且小于 {nyquist:g} Hz")
    if mode == "notch":
        b, a = signal.iirnotch(frequency, quality, fs=sample_rate_hz)
        return signal.filtfilt(b, a, values, axis=-1, method="gust")
    cutoff = frequency
    if mode == "bandpass":
        if not frequency < upper < nyquist:
            raise ValueError(f"带通上限须大于下限，且小于 {nyquist:g} Hz")
        cutoff = (frequency, upper)
    sos = signal.butter(2, cutoff, btype=mode, fs=sample_rate_hz, output="sos")
    return signal.sosfiltfilt(sos, values, axis=-1)


class FilterWindow(QtWidgets.QWidget):
    def __init__(self) -> None:
        super().__init__()
        self.worker: SerialWorker | None = None
        self.slots = SlotBuffer()
        self._serial_error = False
        self._dirty = True
        self._build()
        self._set_rate(SAMPLE_RATE_HZ)
        self.refresh_ports()
        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self.refresh)
        self._timer.start(150)

    def _build(self) -> None:
        self.setWindowTitle("fNIRS 串口滤波与频谱")
        self.resize(1220, 820)
        layout = QtWidgets.QVBoxLayout(self)
        connection = QtWidgets.QHBoxLayout()
        self.port = QtWidgets.QComboBox()
        self.port.setMinimumWidth(200)
        self.baud = QtWidgets.QComboBox()
        self.baud.addItems(BAUDRATES)
        self.baud.setEditable(True)
        self.scan = QtWidgets.QPushButton("刷新串口")
        self.scan.clicked.connect(self.refresh_ports)
        self.connect_button = QtWidgets.QPushButton("连接")
        self.connect_button.clicked.connect(self.toggle_connection)
        self.archive_button = QtWidgets.QPushButton("打开归档…")
        self.archive_button.clicked.connect(self.choose_archive)
        self.source = QtWidgets.QLabel("未连接")
        self.source.setTextFormat(QtCore.Qt.PlainText)
        for item in (QtWidgets.QLabel("串口"), self.port, QtWidgets.QLabel("波特率"),
                     self.baud, self.scan, self.connect_button, self.archive_button):
            connection.addWidget(item)
        connection.addWidget(self.source, 1)
        layout.addLayout(connection)

        controls = QtWidgets.QHBoxLayout()
        self.mode = QtWidgets.QComboBox()
        for label, mode in FILTERS:
            self.mode.addItem(label, mode)
        self.frequency_label = QtWidgets.QLabel("中心频率")
        self.frequency = self._frequency_input(50)
        self.upper_label = QtWidgets.QLabel("上限")
        self.upper = self._frequency_input(70)
        self.quality_label = QtWidgets.QLabel("Q")
        self.quality = QtWidgets.QDoubleSpinBox()
        self.quality.setRange(1, 100)
        # 500 Hz 的 100 帧只覆盖 0.2 s。缩短陷波响应时间，避免整档都处于瞬态。
        self.quality.setValue(5)
        self.quality.setToolTip("Q 越大，陷波带宽越窄")
        self.channel = QtWidgets.QComboBox()
        for channel in CHANNELS_ALL:
            self.channel.addItem(str(channel), channel)
        self.detector = QtWidgets.QComboBox()
        self.detector.addItems(["近端 3 cm", "远端 4 cm"])
        self.center = QtWidgets.QCheckBox("波形去均值")
        self.center.setChecked(True)
        self.center.setToolTip("显示各条曲线相对自身均值的波动")
        for item in (QtWidgets.QLabel("滤波方式"), self.mode, self.frequency_label,
                     self.frequency, self.upper_label, self.upper,
                     self.quality_label, self.quality, QtWidgets.QLabel("通道"),
                     self.channel, self.detector, self.center):
            controls.addWidget(item)
        controls.addStretch()
        layout.addLayout(controls)

        info = QtWidgets.QHBoxLayout()
        legend = QtWidgets.QLabel(
            "<span style='color:#254e78'>━ 滤波前</span>　"
            "<span style='color:#be4d22'>━ 滤波后</span>　·")
        info.addWidget(legend)
        self.rate_label = QtWidgets.QLabel()
        info.addWidget(self.rate_label)
        info.addStretch()
        self.summary = QtWidgets.QLabel()
        self.summary.setTextFormat(QtCore.Qt.PlainText)
        info.addWidget(self.summary)
        layout.addLayout(info)

        tabs = QtWidgets.QTabWidget()
        layout.addWidget(tabs, 1)
        self.waveforms = self._plots(tabs, "波形", "档内时间", "ms", "ADC")
        self.spectra = self._plots(tabs, "频谱", "频率", "Hz", "PSD (dB)")
        self.cutoff_lines = {}
        for wavelength, (plot, _, _) in self.spectra.items():
            lines = tuple(pg.InfiniteLine(angle=90, pen=pg.mkPen("#677985", style=QtCore.Qt.DashLine))
                          for _ in range(2))
            for line in lines:
                plot.addItem(line, ignoreBounds=True)
                line.hide()
            self.cutoff_lines[wavelength] = lines
        self.mode.currentIndexChanged.connect(self._mode_changed)
        self.channel.currentIndexChanged.connect(self._request_refresh)
        self.detector.currentIndexChanged.connect(self._request_refresh)
        self.center.toggled.connect(self._request_refresh)
        for spin in (self.frequency, self.upper, self.quality):
            spin.valueChanged.connect(self._request_refresh)
        self._mode_changed()

    @staticmethod
    def _frequency_input(default: float) -> QtWidgets.QDoubleSpinBox:
        spin = QtWidgets.QDoubleSpinBox()
        spin.setDecimals(1)
        spin.setRange(0.1, SAMPLE_RATE_HZ / 2 - 0.1)
        spin.setValue(default)
        spin.setSuffix(" Hz")
        return spin

    @staticmethod
    def _plots(tabs, name, x_label, x_units, y_label):
        canvas = pg.GraphicsLayoutWidget()
        canvas.setBackground("#fbfcfd")
        tabs.addTab(canvas, name)
        plots = {}
        first = None
        for row, wavelength in enumerate(WAVELENGTHS):
            plot = canvas.addPlot(row=row, col=0)
            plot.setTitle(f"{wavelength:.0f} nm", color="#263849", size="11pt")
            plot.showGrid(x=True, y=True, alpha=0.22)
            plot.setLabel("left", y_label)
            for axis in ("left", "bottom"):
                plot.getAxis(axis).setTextPen("#34485a")
            plot.getAxis("left").setWidth(85)
            if row == len(WAVELENGTHS) - 1:
                plot.setLabel("bottom", x_label, units=x_units)
            if first is None:
                first = plot
            else:
                plot.setXLink(first)
            raw = plot.plot(pen=pg.mkPen("#254e78", width=1.3))
            filtered = plot.plot(pen=pg.mkPen("#be4d22", width=1.8))
            plots[wavelength] = (plot, raw, filtered)
        return plots

    def _set_rate(self, rate: float) -> None:
        self.sample_rate_hz = rate
        self.rate_label.setText(
            f"档内采样率 {rate:g} Hz · 每波长最近一个完整 {SAMPLES_PER_SLOT} 帧档")
        for spin in (self.frequency, self.upper):
            spin.setMaximum(rate / 2 - 0.1)
        self._request_refresh()

    def _mode_changed(self) -> None:
        mode = self.mode.currentData()
        self.frequency_label.setText({"notch": "中心频率", "bandpass": "下限"}.get(mode, "截止频率"))
        self.frequency_label.setVisible(mode != "none")
        self.frequency.setVisible(mode != "none")
        self.upper_label.setVisible(mode == "bandpass")
        self.upper.setVisible(mode == "bandpass")
        self.quality_label.setVisible(mode == "notch")
        self.quality.setVisible(mode == "notch")
        self._request_refresh()

    def _request_refresh(self) -> None:
        self._dirty = True

    def refresh_ports(self) -> None:
        from serial.tools import list_ports

        previous = self.port.currentData() or DEFAULT_PORT
        self.port.clear()
        try:
            for port in list_ports.comports():
                self.port.addItem(f"{port.device} — {port.description}", port.device)
        except OSError as exc:
            self.source.setText(f"无法枚举串口 · {exc}")
        if not self.port.count():
            self.port.addItem("未发现串口", None)
        index = self.port.findData(previous)
        if index >= 0:
            self.port.setCurrentIndex(index)

    def _connection_controls(self, connected: bool) -> None:
        self.connect_button.setText("断开" if connected else "连接")
        for control in (self.port, self.baud, self.scan, self.archive_button):
            control.setEnabled(not connected)

    def toggle_connection(self) -> None:
        if self.worker is not None:
            self.worker.stop()
            return
        port = self.port.currentData()
        if port is None:
            self.source.setText("请选择设备串口")
            return
        try:
            baud = int(self.baud.currentText())
            if baud <= 0:
                raise ValueError
        except ValueError:
            self.source.setText("波特率须为正整数")
            return
        self.slots = SlotBuffer()
        self._set_rate(SAMPLE_RATE_HZ)
        self._serial_error = False
        self.worker = SerialWorker(port, baud)
        self.worker.framesReady.connect(self.on_frames)
        self.worker.statusMsg.connect(self._serial_status)
        self.worker.failed.connect(self._serial_failed)
        self.worker.finished.connect(self._serial_finished)
        self._connection_controls(True)
        self.source.setText(f"正在连接 {port} @ {baud}")
        self.worker.start()

    def on_frames(self, frames) -> None:
        if self.slots.feed(frames):
            self._request_refresh()

    def _serial_status(self, message: str) -> None:
        if not self._serial_error:
            self.source.setText(message)

    def _serial_failed(self, message: str) -> None:
        self._serial_error = True
        self.source.setText(message)

    def _serial_finished(self) -> None:
        if self.worker is not None:
            self.worker.deleteLater()
            self.worker = None
        self._connection_controls(False)

    def choose_archive(self) -> None:
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "选择新协议归档", str(DEFAULT_DIR), "串口归档 (*.srsraw)")
        if path:
            self.open_archive(Path(path))

    def open_archive(self, path: Path) -> bool:
        if self.worker is not None:
            return False
        try:
            header = read_header(path)
            version = header.get("wire_format")
            rate = archive_sample_rate(header)
            if version not in DUAL_FORMATS:
                raise ValueError("请选择双探测器同帧归档")
            slots = SlotBuffer()
            stream = FrameStream(wire_format=version, sample_rate_hz=rate)
            for t_host, raw in read_records(path, last=12_000):
                slots.feed(stream.feed(raw, t_host=t_host))
            if not slots.latest:
                raise ValueError("归档末尾未找到完整波长档")
        except (OSError, ValueError) as exc:
            self.source.setText(f"打开失败 · {exc}")
            return False
        self.slots = slots
        self._set_rate(rate)
        self.source.setText(f"归档末段 · {path.name}")
        return True

    def refresh(self) -> None:
        if not self._dirty:
            return
        self._dirty = False
        channel = self.channel.currentData()
        detector = self.detector.currentIndex()
        mode = self.mode.currentData()
        frequency, upper, quality = (spin.value() for spin in (self.frequency, self.upper, self.quality))
        t_ms = np.arange(SAMPLES_PER_SLOT) * 1000 / self.sample_rate_hz
        shown = 0
        invalid = self.slots.invalid
        error = ""
        if mode == "bandpass" and upper <= frequency:
            error = "带通上限须大于下限"
        for wavelength in WAVELENGTHS:
            title = f"{wavelength:.0f} nm"
            wave_plot, raw_wave, filtered_wave = self.waveforms[wavelength]
            freq_plot, raw_spectrum, filtered_spectrum = self.spectra[wavelength]
            slot = self.slots.latest.get((channel, wavelength))
            lower_line, upper_line = self.cutoff_lines[wavelength]
            lower_line.setValue(frequency)
            upper_line.setValue(upper)
            lower_line.setVisible(slot is not None and mode != "none" and not error)
            upper_line.setVisible(slot is not None and mode == "bandpass" and not error)
            if slot is None:
                for curve in (raw_wave, filtered_wave, raw_spectrum, filtered_spectrum):
                    curve.clear()
            else:
                shown += 1
                raw = slot[detector]
                clipped = np.count_nonzero((raw >= ADC_FULL_SCALE) | (raw <= -ADC_FULL_SCALE - 1))
                if clipped:
                    title += f"   ·   削顶 {clipped}/{SAMPLES_PER_SLOT} 帧"
                self._set_curves(raw, t_ms, raw_wave, raw_spectrum)
                if error or mode == "none":
                    filtered_wave.clear()
                    filtered_spectrum.clear()
                else:
                    try:
                        filtered = filter_slot(raw, mode, frequency, upper, quality,
                                               sample_rate_hz=self.sample_rate_hz)
                        self._set_curves(filtered, t_ms, filtered_wave, filtered_spectrum)
                    except ValueError as exc:
                        error = str(exc)
                        filtered_wave.clear()
                        filtered_spectrum.clear()
            wave_plot.setTitle(title, color="#263849", size="11pt")
            freq_plot.setTitle(title, color="#263849", size="11pt")
        summary = f"已收到 {shown}/{len(WAVELENGTHS)} 个波长"
        if invalid:
            summary += f"　·　跳过 {invalid} 个不完整档"
        self.summary.setText(error or summary)

    def _set_curves(self, values, t_ms, wave, spectrum) -> None:
        wave.setData(t_ms, values - values.mean() if self.center.isChecked() else values)
        frequency, power = signal.periodogram(values, fs=self.sample_rate_hz, window="hann")
        # dB 参考 1 ADC 计数²/Hz，避免恒定输入的 log10(0)。
        spectrum.setData(frequency, 10 * np.log10(np.maximum(power, 1e-12)))

    def closeEvent(self, event) -> None:  # noqa: N802
        if self.worker is not None:
            self.worker.stop()
            if self.worker.isRunning():
                event.ignore()
                return
        super().closeEvent(event)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, help="启动时查看新协议归档末段")
    args = parser.parse_args(argv)
    app = QtWidgets.QApplication([])
    window = FilterWindow()
    if args.archive:
        window.open_archive(args.archive)
    window.show()
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
