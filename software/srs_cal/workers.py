# -*- coding: utf-8 -*-
"""SRS 桌面数据源。串口和旧协议模拟器通过相同的 Qt 信号输出 Frame 列表。"""

from __future__ import annotations

from PyQt5 import QtCore

from srs_cal.protocol import (
    DISTANCES_CM as RHOS, WAVELENGTHS_NM as WLS, FrameStream, DEFAULT_WIRE_FORMAT, build_frame,
    command_fields, command_slot_frames,
)
from srs_cal.serial_io import read_batch


class SerialWorker(QtCore.QThread):
    framesReady = QtCore.pyqtSignal(list)
    statusMsg = QtCore.pyqtSignal(str)
    failed = QtCore.pyqtSignal(str)
    commandWritten = QtCore.pyqtSignal(bytes)  # 串口驱动已接收完整指令，固件不回读光强。

    def __init__(self, port: str, baud: int) -> None:
        super().__init__()
        self.port, self.baud = port, baud
        self._run = True
        self.stream = FrameStream(wire_format=DEFAULT_WIRE_FORMAT)
        self._pending: list[bytes] = []
        self._lock = QtCore.QMutex()

    def send(self, payload: bytes) -> None:
        """线程安全地排队一条指令，由 run() 在读循环里发出。"""
        self._lock.lock()
        try:
            self._pending.append(payload)
        finally:
            self._lock.unlock()

    def stop(self) -> None:
        self._run = False
        self.wait(1500)

    def run(self) -> None:
        try:
            import serial
        except ImportError:
            self.failed.emit("未安装 pyserial：pip install pyserial")
            return
        try:
            ser = serial.Serial(self.port, self.baud, timeout=0.05, write_timeout=1.0)
        except Exception as e:                                  # noqa: BLE001
            self.failed.emit(f"打开 {self.port} 失败：{e}")
            return
        self.statusMsg.emit(f"已连接 {self.port} @ {self.baud}")
        try:
            while self._run:
                self._lock.lock()
                out, self._pending = self._pending, []
                self._lock.unlock()
                for pay in out:
                    try:
                        written = ser.write(pay)
                        if written != len(pay):
                            raise OSError(f"仅写入 {written}/{len(pay)} 字节")
                    except (OSError, serial.SerialException) as e:
                        self.failed.emit(f"{self.port} 指令写入失败，{e}")
                        return
                    count = command_slot_frames(pay)
                    if count is not None:
                        _, _, channel = command_fields(pay)
                        self.stream.set_slot_frames(channel, count)
                    self.commandWritten.emit(pay)
                frames = read_batch(ser, self.stream)
                if frames:
                    self.framesReady.emit(frames)
        except Exception as e:                                  # noqa: BLE001
            self.failed.emit(f"串口读取中断：{e}")
        finally:
            try:
                ser.close()
            except Exception:                                   # noqa: BLE001
                pass
            self.statusMsg.emit("已断开")


# 模拟器沿用历史数据中的块名和参数。
DARK_CODE = "DARK"
AIR_CODE = "AIR"
ARM_CODE = "ARM"

# 模拟器的标度与噪声，全部由 2026-10-09 的 B3 实测反推，使排练贴近真机：
#   scale = LED功率 × PD响应 × 积分时间 × 增益（各格反推后取几何平均；
#           各格之间 14% 的离散就是仪器增益不齐，正是 G(λ) 要修的东西）
#   散粒系数 g 与加性本底由 fig_noise.py 的拟合给出
# 暗时隙的模拟。数值取自**真机带暗时隙的采集**（2026-10-10 的 B2 两份，
# 逐帧表 λ=0 行）：3cm 约 −44,500，4cm 约 +8,700。
#
# ⚠️ 曾按厂家给的一段 hex 示例设成 +855,936，那是错的 —— 实测不是那个量级。
#    示例帧只能用来核对**字段位置**，数值要以真机采集为准。
SIM_DARK = {3.0: -44_500.0, 4.0: 8_700.0}
SIM_DARK_DRIFT = 2_000.0        # 慢漂移幅度，实测 take 间差 1~3 千
SIM_DARK_NOISE = 500.0          # 暗样本自身白噪声，实测 474/588
SIM_SCALE = 1.119e10
SIM_SHOT_G = 22.5
SIM_FLOOR = {3.0: 8458.0, 4.0: 5156.0}


class SimWorker(QtCore.QThread):
    """模拟器：按体模正演模型造帧，让 UI 在没有硬件时可排练、可验证。"""

    framesReady = QtCore.pyqtSignal(list)
    statusMsg = QtCore.pyqtSignal(str)
    failed = QtCore.pyqtSignal(str)

    def __init__(self, block: str = "B3") -> None:
        super().__init__()
        self._run = True
        self.stream = FrameStream()
        self.block = block

    def set_block(self, block: str) -> None:
        self.block = block

    def send(self, payload: bytes) -> None:
        """模拟器只产生通道 1 的 legacy 帧，忽略硬件控制指令。"""

    def stop(self) -> None:
        self._run = False
        self.wait(1500)

    def run(self) -> None:
        import numpy as np
        from srs_cal import hardware as hw, phantom
        from srs_cal.forward import intensity_matrix
        self.statusMsg.emit("模拟器运行中（非真实数据）")
        rng = np.random.default_rng()
        wl = np.array(WLS)
        rho = np.array(RHOS)
        cache: dict[str, np.ndarray] = {}
        while self._run:
            blk = self.block
            if blk not in cache:
                if blk == DARK_CODE:
                    cache[blk] = np.full((len(WLS), len(RHOS)), 150.0)
                elif blk == ARM_CODE:
                    # 前臂量级：按头部组织 μeff≈2.1 的体模(D2/B4 之间)取，
                    # 比 D4 亮、比 C2 暗。**是量级，不是实测** ——
                    # 真机采到之前没有在体数据可依。搏动在下面逐帧叠加。
                    cache[blk] = np.array(
                        [[3.0e5, 1.1e4], [6.0e5, 2.6e4], [5.4e5, 2.4e4],
                         [8.5e5, 3.8e4], [1.4e6, 6.6e4]])[:len(WLS)]
                elif blk == AIR_CODE:
                    # 空测：没有体模，读数只剩板内串扰 —— 与波长弱相关、
                    # 与距离强相关。这里的量级是 2026-10-12 D4 数据拟
                    # I = A·R + X(ρ) 得到的 X，**是推测值，只为排练时
                    # 界面不至于空白，不可当实测**。
                    cache[blk] = np.array(
                        [[1.0e5, 2.8e3], [2.0e5, 6.3e3], [1.8e5, 6.0e3],
                         [2.7e5, 9.8e3], [4.3e5, 1.6e4]])[:len(WLS)]
                else:
                    i = phantom.BLOCK_CODES.index(blk)
                    mua, musp = phantom.interpolate_to(wl)
                    cache[blk] = intensity_matrix(mua[i], musp[i], rho,
                                                  phantom.REFRACTIVE_INDEX,
                                                  scale=SIM_SCALE)
            base = cache[blk]
            if blk == ARM_CODE:
                # 心搏：约 72 bpm，搏动幅度取总光强的 1.5%（在体典型 1~3%）。
                # 排练时能看到判定里的「搏动占比」亮起来，知道该期待什么。
                self._pulse = getattr(self, "_pulse", 0.0) + 2 * np.pi * 1.2 / 10.0
                base = base * (1.0 + 0.015 * np.sin(self._pulse))
            # 暗时隙：每周期最前，两个探测器各一帧。带慢漂移，量级取 SIM_DARK
            # （实测 3cm 约 −4.4 万、4cm 约 +0.9 万；两个探测器符号相反）。
            self._dark_phase = getattr(self, "_dark_phase", 0.0) + 0.05
            blob = b""
            for b_, r in enumerate(RHOS):
                dk = (SIM_DARK[r] + SIM_DARK_DRIFT * np.sin(self._dark_phase)
                      + rng.standard_normal() * SIM_DARK_NOISE)
                self._cur_dark = getattr(self, "_cur_dark", {})
                self._cur_dark[r] = dk
                blob += build_frame(0.0, r, int(dk))
            for a, w in enumerate(WLS):
                for b, r in enumerate(RHOS):
                    # 噪声按 B3 实测结构还原：散粒项 + 每探测器一个加性本底，
                    # 950 免除加性项（实测它落在散粒限上）。这样排练时看到的
                    # 「不合格」判定与真机一致，而不是乐观的假象。
                    sigma = np.sqrt(SIM_SHOT_G * base[a, b]
                                    + (0.0 if w in hw.WL_REFERENCE_ONLY_NM
                                       else SIM_FLOOR[r] ** 2))
                    v = (base[a, b] + sigma * rng.standard_normal()
                         + self._cur_dark[r])        # 真机读数里含暗偏置
                    blob += build_frame(w, r, int(np.clip(v, 0, 2 ** 31 - 1)))
            self.framesReady.emit(self.stream.feed(blob))
            # 仅用于排练，固定每秒约 10 个周期。
            self.msleep(100)
