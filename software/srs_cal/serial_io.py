# -*- coding: utf-8 -*-
"""桌面串口的默认设置和按批读取。调用方负责打开、写入及关闭串口。"""

from __future__ import annotations

import time

from srs_cal.protocol import BRIGHTNESS_DEFAULT, DEFAULT_BAUD, Frame, FrameStream

# 仅在指定端口存在时自动连接。不得给其他串口自动下发光强。
DEFAULT_PORT = "COM16"
DEFAULT_GEAR = BRIGHTNESS_DEFAULT
DEFAULT_SLOT_FRAMES = 50  # 体模采集、在线 SRS 和双探测器波形共用的桌面默认档长。
BRIGHTNESS_SETTLE_MS = 400
BAUDRATES = [str(DEFAULT_BAUD), "115200", "921600", "256000", "230400", "57600", "38400", "9600"]


def read_batch(ser, stream: FrameStream) -> list[Frame]:
    """等首字节到达就打时间戳，连同缓冲区剩余字节一并交给拆包器。"""
    head = ser.read(1)
    if not head:
        return []
    t_arrive = time.perf_counter()
    rest = ser.read(ser.in_waiting) if ser.in_waiting else b""
    return stream.feed(head + rest, t_host=t_arrive)
