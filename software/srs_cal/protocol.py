# -*- coding: utf-8 -*-
"""SRS 样机的帧定义、编解码、拆包和按通道计数。仅依赖标准库。

三种格式均为 26 字节，共用帧头、校验和指令。按入口或归档头显式选择版本。
    grouped（当前串口）组号、组内光源号，远、近两路 ADC，时隙状态。
    paired（旧归档）档码 = (通道 - 1) × 每通道档数 + 档序号，远近同帧。
    legacy（旧归档、模拟器）每帧一个距离，通道由独立字段给出。

ADC 以大端有符号 int32 传输，负数有效。设备无时间戳，整批帧共享
上位机接收时间。更改字段位置请同步检查构造、解析、诊断及历史回放。
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field, replace

# 通用帧头及串口参数。偏移从 0 开始，末字节为校验和。
HEADER = b"\x55\xAA"
FRAME_LEN = 26
FRAME_TYPE_DATA = 0x02
FRAME_TYPE_CMD = 0x01
WIRE_LEGACY = "legacy"
WIRE_PAIRED = "paired"
WIRE_GROUPED = "grouped"
DEFAULT_WIRE_FORMAT = WIRE_GROUPED
DUAL_FORMATS = (WIRE_GROUPED, WIRE_PAIRED)
DEFAULT_BAUD = 460800
SAMPLE_RATE_HZ = 500.0       # 每组独立采样。双组含等待帧时串口合计 1000 帧/秒。
OLD_SAMPLE_RATE_HZ = 250.0   # paired 和未记录采样率的早期 grouped 归档
SAMPLES_PER_SLOT = 100  # 兼容旧归档和协议接口。桌面程序显式传入 serial_io.DEFAULT_SLOT_FRAMES。
SLOT_FRAMES_MIN, SLOT_FRAMES_MAX = 10, 200
ADC_FULL_SCALE = 8_388_607  # 24 位有符号 ADC 的正满量程

# 档序号 0 表示灭灯。反演和界面使用不含灭灯的波长表。
WL_DARK_CODE = 0x00
WAVELENGTH_BY_CODE: dict[int, float] = {
    0x01: 670.0, 0x02: 770.0, 0x03: 810.0, 0x04: 850.0, 0x05: 950.0,
}
CODE_BY_WAVELENGTH = {v: k for k, v in WAVELENGTH_BY_CODE.items()}
DISTANCE_BY_CODE: dict[int, float] = {0x01: 3.0, 0x02: 4.0}
CODE_BY_DISTANCE = {v: k for k, v in DISTANCE_BY_CODE.items()}
WAVELENGTHS_NM = tuple(WAVELENGTH_BY_CODE[c] for c in sorted(WAVELENGTH_BY_CODE))
DISTANCES_CM = tuple(DISTANCE_BY_CODE[c] for c in sorted(DISTANCE_BY_CODE))
NEAR_CM, FAR_CM = DISTANCES_CM

EXPECTED_CHANNEL = 0x01
CHANNEL_MIN, CHANNEL_MAX = 0x01, 0x04
CHANNELS_ALL = tuple(range(CHANNEL_MIN, CHANNEL_MAX + 1))

# 单个通道的一轮。保留 FRAMES_PER_CYCLE 作为旧协议及模拟器的计数。
SLOTS_PER_CHANNEL = len(WAVELENGTHS_NM) + 1
FRAMES_PER_CYCLE = SLOTS_PER_CHANNEL * len(DISTANCES_CM)
PAIRED_FRAMES_PER_CYCLE = SLOTS_PER_CHANNEL * SAMPLES_PER_SLOT
CYCLE_START_DISTANCE_CM = NEAR_CM

# 字段边界同时用于收包、造帧和原始帧查看器。两种双探测器格式均按线上顺序先远后近。
_DATA_PREFIX = HEADER + bytes((FRAME_LEN, FRAME_TYPE_DATA))
_CODE = len(_DATA_PREFIX)
_LEGACY_DISTANCE = 5
_LEGACY_ADC = slice(6, 10)
_LEGACY_CHANNEL = 10
_LEGACY_RESERVED = slice(_LEGACY_CHANNEL + 1, FRAME_LEN - 1)
_PAIRED_ADC = {FAR_CM: slice(5, 9), NEAR_CM: slice(9, 13)}
_PAIRED_RESERVED = slice(_PAIRED_ADC[NEAR_CM].stop, FRAME_LEN - 1)
_GROUP = _CODE
_SOURCE = _GROUP + 1
_GROUPED_ADC = {FAR_CM: slice(6, 10), NEAR_CM: slice(10, 14)}
_GROUPED_STATUS = _GROUPED_ADC[NEAR_CM].stop
_GROUPED_RESERVED = slice(_GROUPED_STATUS + 1, FRAME_LEN - 1)
STATUS_ZERO = 0x00        # 全灭，旧版 grouped 的亮档也填 00
STATUS_ACTIVE = 0x01      # 本组亮
STATUS_WAITING = 0x02     # 本组灭、其他组亮，仍有两路原始 ADC
_DUAL_ADC = {WIRE_GROUPED: _GROUPED_ADC, WIRE_PAIRED: _PAIRED_ADC}
_RESERVED = {WIRE_GROUPED: _GROUPED_RESERVED, WIRE_PAIRED: _PAIRED_RESERVED,
             WIRE_LEGACY: _LEGACY_RESERVED}
_ADC_BYTEORDER = "big"
PAIRED_RESERVED_BYTES = _PAIRED_RESERVED.stop - _PAIRED_RESERVED.start
GROUPED_RESERVED_BYTES = _GROUPED_RESERVED.stop - _GROUPED_RESERVED.start
_CHECKSUM_RANGE = slice(len(HEADER), FRAME_LEN - 1)
CHECKSUM_EXPRESSION = f"sum(b[{_CHECKSUM_RANGE.start}:{_CHECKSUM_RANGE.stop}])"


def frames_per_cycle(n_active: int = 1, wire_format: str = WIRE_LEGACY, *,
                     include_waiting: bool = False, slot_frames: int = SAMPLES_PER_SLOT) -> int:
    """串口上一个完整扫描周期的帧数 = 单通道帧数 × 活跃通道数。

    默认每档 100 帧时双组共用灭灯，2.2 秒一轮。无等待帧时共 1200 帧，含等待帧共 2200 帧。

    `n_active` 应当取**回传里真的见过帧**的通道数（见 `FrameStream.n_active`），
    不是下发过几个通道 —— 下发了不等于设备开了。
    """
    n = max(1, int(n_active))
    count = validate_slot_frames(slot_frames)
    if wire_format == WIRE_GROUPED and include_waiting:
        return n * (1 + n * len(WAVELENGTHS_NM)) * count
    per = SLOTS_PER_CHANNEL * count if wire_format in DUAL_FORMATS else FRAMES_PER_CYCLE
    return per * n


def grouped_cycle_seconds(n_active: int, slot_frames: int = SAMPLES_PER_SLOT) -> float:
    """各组同档长时，按共用一次灭灯、亮灯按组轮发估算周期。"""
    n_active = max(1, int(n_active))
    return (1 + len(WAVELENGTHS_NM) * n_active) * validate_slot_frames(slot_frames) / SAMPLE_RATE_HZ


# 各版数据格式共用下行指令。桌面启动和快捷按钮沿用当前固件的上电光强。
CMD_START, CMD_STOP = 0x01, 0x00
BRIGHTNESS_BYTE_MAX = 0xFF
BRIGHTNESS_MIN, BRIGHTNESS_MAX = 0x00, BRIGHTNESS_BYTE_MAX
BRIGHTNESS_DEFAULT = 50  # 十进制光强，指令 byte5 = 0x32
_COMMAND_PREFIX = HEADER + bytes((FRAME_LEN, FRAME_TYPE_CMD))
_COMMAND_FIELDS = slice(len(_COMMAND_PREFIX), len(_COMMAND_PREFIX) + 4)


def command_preview(frame: bytes) -> str:
    """界面简写，省略指令字段与校验字节之间的填充。"""
    return f"{frame[:_COMMAND_FIELDS.stop].hex(' ').upper()} … {frame[-1]:02X}"


def data_frame_description(wire_format: str) -> str:
    """工作簿记录与对应解析版本相同的字段顺序。"""
    prefix = f"{HEADER.hex(' ').upper()} | {FRAME_LEN:02X} | {FRAME_TYPE_DATA:02X}"
    if wire_format == WIRE_GROUPED:
        wavelengths = "/".join(f"{wl:g}" for wl in WAVELENGTHS_NM)
        fields = (f"组号({CHANNEL_MIN:02X}~{CHANNEL_MAX:02X}) | 组内光源({WL_DARK_CODE:02X}=灭灯, "
                  f"01~{max(WAVELENGTH_BY_CODE):02X}={wavelengths}) | 远端{FAR_CM:g}cm | "
                  f"近端{NEAR_CM:g}cm（各4字节大端，24位符号扩展） | "
                  "状态(00=全灭或旧版，01=本组亮，02=本组等待)")
        reserved = GROUPED_RESERVED_BYTES
    elif wire_format == WIRE_PAIRED:
        distances = "、".join(f"{rho:g}cm" for rho in _PAIRED_ADC)
        fields = f"通道档码 | {distances}（各4字节大端有符号）"
        reserved = PAIRED_RESERVED_BYTES
    else:
        wavelengths = "/".join(f"{wl:g}" for wl in WAVELENGTHS_NM)
        fields = (f"波长({WL_DARK_CODE:02X}=暗时隙, 01~{max(WAVELENGTH_BY_CODE):02X}={wavelengths})"
                  " | 距离 | ADC(大端有符号 int32) | 通道")
        reserved = _LEGACY_RESERVED.stop - _LEGACY_RESERVED.start
    return f"{prefix} | {fields} | {reserved}B 保留 | 校验={CHECKSUM_EXPRESSION}&0xFF"


COMMAND_DESCRIPTION = (f"{HEADER.hex(' ').upper()} | {FRAME_LEN:02X} | {FRAME_TYPE_CMD:02X} | "
                       f"启停({CMD_STOP:02X}停/{CMD_START:02X}启) | 强度 | 通道 | "
                       f"每档帧数({SLOT_FRAMES_MIN}~{SLOT_FRAMES_MAX}) | 17B 填充 | 校验")
BRIGHTNESS_TEMPLATE = (f"{_COMMAND_PREFIX.hex(' ').upper()} {CMD_START:02X} "
                       f"<档位> <通道> {SAMPLES_PER_SLOT:02X} …")


def command_fields(frame: bytes) -> tuple[bool, int, int]:
    """兼容原有三项解包。每档帧数另由 command_slot_frames 读取。"""
    action, gear, channel, _ = frame[_COMMAND_FIELDS]
    return action == CMD_START, gear, channel


def validate_slot_frames(count: int) -> int:
    """帧数是十进制整数，线上占一个字节。越界不能静默截断。"""
    from operator import index

    try:
        value = index(count)
    except TypeError:
        raise ValueError("每档帧数必须为整数") from None
    if not SLOT_FRAMES_MIN <= value <= SLOT_FRAMES_MAX:
        raise ValueError(f"每档帧数范围为 {SLOT_FRAMES_MIN}～{SLOT_FRAMES_MAX}")
    return value


def command_slot_frames(frame: bytes) -> int | None:
    """读取每档帧数。兼容旧指令的 00，旧指令不更新档长统计。"""
    count = frame[_COMMAND_FIELDS.stop - 1]
    return validate_slot_frames(count) if count else None


def is_complete_slot(count: int, expected: int = SAMPLES_PER_SLOT) -> bool:
    """按单个探测器计数，少帧和超长档都整档拒绝。"""
    return count == expected


def checksum(frame: bytes) -> int:
    """协议校验：第 2 字节到第 24 字节求和取低 8 位。"""
    return sum(frame[_CHECKSUM_RANGE]) & 0xFF


def _valid_data_frame(raw: bytes) -> bool:
    return (len(raw) == FRAME_LEN and raw.startswith(_DATA_PREFIX)
            and checksum(raw) == raw[-1])


def _adc_bytes(value: int) -> bytes:
    return int(value).to_bytes(4, _ADC_BYTEORDER, signed=True)


def _finish_frame(buf: bytearray) -> bytes:
    buf[-1] = checksum(buf)
    return bytes(buf)


@dataclass(frozen=True)
class Frame:
    wavelength_nm: float
    distance_cm: float
    adc: int | float
    channel: int
    raw: bytes

    # 上位机为同批数据补接收时间，按通道独立分配周期号。
    # 从半轮接入时，第一次灭灯前 cycle_id 为 -1。
    t_host: float = 0.0
    cycle_id: int = -1
    wire_format: str = WIRE_LEGACY
    sample_count: int = 1
    # 合成档才填写。逐个探测器计数，饱和检测在分组、剔除离群值之前。
    clipped_count: int = 0
    clipped_after_skip: int = 0
    # 采样率不在上行字节中。旧 grouped 归档回放时由归档头覆盖。
    sample_rate_hz: float | None = None
    # 合成档附带的诊断信息，不占串口字节。None 表示没有逐组数据可核对。
    clipped_groups: int | None = None
    used_sample_count: int = 0  # 跳过切换段后、MAD 前的原始样本数

    @property
    def dual_detector(self) -> bool:
        return self.wire_format in DUAL_FORMATS

    @property
    def raw_primary(self) -> bool:
        """一物理帧只归档/计数一次，远近同帧时由远端携带主记录。"""
        return not self.dual_detector or self.distance_cm == FAR_CM

    @property
    def slot_key(self) -> tuple[int, float | None]:
        """本组等待用 None，和相邻的全灭档 0.0 分开。"""
        return (self.cycle_id, None if self.is_waiting else self.wavelength_nm)

    @property
    def checksum_ok(self) -> bool:
        return len(self.raw) == FRAME_LEN and checksum(self.raw) == self.raw[-1]

    @property
    def reserved(self) -> bytes:
        return self.raw[_RESERVED[self.wire_format]]

    @property
    def adc_bytes(self) -> bytes:
        """原始帧中本探测器的字节。档均值保留最后一个原始包，不反编码均值。"""
        region = _DUAL_ADC[self.wire_format][self.distance_cm] if self.dual_detector else _LEGACY_ADC
        return self.raw[region]

    @property
    def key(self) -> tuple[float, float]:
        return (self.wavelength_nm, self.distance_cm)

    @property
    def is_waiting(self) -> bool:
        """对侧点亮期间的本组原始读数，仅用于观察波形。"""
        return self.wire_format == WIRE_GROUPED and self.raw[_GROUPED_STATUS] == STATUS_WAITING

    @property
    def is_dark(self) -> bool:
        """只有全灭时隙可用于扣暗。"""
        return self.wavelength_nm == 0.0 and not self.is_waiting


def parse_frame(buf: bytes) -> Frame | None:
    """解析一个完整的 26 字节帧。任何一项不合法返回 None。

    暗时隙（波长码 0x00）解析为 `wavelength_nm = 0.0`，用 `is_dark` 判别。
    """
    if not _valid_data_frame(buf):
        return None
    wl = 0.0 if buf[_CODE] == WL_DARK_CODE else WAVELENGTH_BY_CODE.get(buf[_CODE])
    rho = DISTANCE_BY_CODE.get(buf[_LEGACY_DISTANCE])
    if wl is None or rho is None:
        return None
    return Frame(wavelength_nm=wl, distance_cm=rho,
                 adc=int.from_bytes(buf[_LEGACY_ADC], _ADC_BYTEORDER, signed=True),
                 channel=buf[_LEGACY_CHANNEL], raw=bytes(buf))


def _valid_adc24(value: int) -> bool:
    # 大端 int32 落在此范围，等价于高字节正确扩展了 bit 23 的符号。
    return -ADC_FULL_SCALE - 1 <= value <= ADC_FULL_SCALE


def _decode_pair(buf: bytes, channel: int, slot: int, version: str) -> tuple[Frame, Frame] | None:
    wl = 0.0 if slot == WL_DARK_CODE else WAVELENGTH_BY_CODE.get(slot)
    if channel not in CHANNELS_ALL or wl is None:
        return None
    raw = bytes(buf)
    regions = _DUAL_ADC[version]
    far = int.from_bytes(raw[regions[FAR_CM]], _ADC_BYTEORDER, signed=True)
    near = int.from_bytes(raw[regions[NEAR_CM]], _ADC_BYTEORDER, signed=True)
    if version == WIRE_GROUPED and not (_valid_adc24(far) and _valid_adc24(near)):
        return None
    rate = SAMPLE_RATE_HZ if version == WIRE_GROUPED else OLD_SAMPLE_RATE_HZ
    return (Frame(wl, FAR_CM, far, channel, raw, wire_format=version, sample_rate_hz=rate),
            Frame(wl, NEAR_CM, near, channel, raw, wire_format=version, sample_rate_hz=rate))


def parse_grouped_frame(buf: bytes) -> tuple[Frame, Frame] | None:
    """兼容原先状态字节恒为 00 的 grouped 帧，其他保留字节仍须全零。"""
    if not _valid_data_frame(buf) or any(buf[_GROUPED_RESERVED]):
        return None
    source = buf[_SOURCE]
    expected = STATUS_WAITING if source == WL_DARK_CODE else STATUS_ACTIVE
    if buf[_GROUPED_STATUS] not in (STATUS_ZERO, expected):
        return None
    return _decode_pair(buf, buf[_GROUP], source, WIRE_GROUPED)


def parse_paired_frame(buf: bytes) -> tuple[Frame, Frame] | None:
    """旧双探测器格式，组号和光源合并成一个档码。"""
    if not _valid_data_frame(buf):
        return None
    channel_index, slot = divmod(buf[_CODE], SLOTS_PER_CHANNEL)
    return _decode_pair(buf, channel_index + CHANNEL_MIN, slot, WIRE_PAIRED)


_PARSERS = {WIRE_LEGACY: parse_frame, WIRE_PAIRED: parse_paired_frame,
            WIRE_GROUPED: parse_grouped_frame}


@dataclass
class _ChannelState:
    """按物理帧更新，一次灭灯开始新周期，同时结算上一周期。"""

    cycles: int = 0
    short_cycles: int = 0
    last_time: float = 0.0
    legacy_frames: int = 0
    last_slot: int = -1
    dark_start: float | None = None
    period_s: float | None = None
    slot_counts: list[int] = field(default_factory=lambda: [0] * SLOTS_PER_CHANNEL)
    ordered: bool = True
    measured_slot_frames: int | None = None

    @property
    def cycle_id(self) -> int:
        return self.cycles - 1

    def advance_legacy(self, frame: Frame) -> None:
        if frame.is_dark and frame.distance_cm == CYCLE_START_DISTANCE_CM:
            if self.cycles and self.legacy_frames != FRAMES_PER_CYCLE:
                self.short_cycles += 1
            self.cycles += 1
            self.legacy_frames = 0
        self.legacy_frames += 1

    def advance_paired(self, slot: int, t_host: float, expected: int) -> None:
        if slot == WL_DARK_CODE and self.last_slot != WL_DARK_CODE:
            # 只用六档等长的完整一轮判断设备档长，半轮接入或偶发丢帧不提示误设。
            count = self.slot_counts[0]
            uniform = self.ordered and count > 0 and all(n == count for n in self.slot_counts)
            self.measured_slot_frames = count if uniform else None
            complete = uniform and is_complete_slot(count, expected)
            if self.cycles and not complete:
                self.short_cycles += 1
            # 两组的暗帧交替回传，各用本组第一帧的接收时间。半轮和同批时间不计。
            self.period_s = None
            if complete and self.dark_start is not None and t_host > self.dark_start:
                self.period_s = t_host - self.dark_start
            self.dark_start = t_host
            self.cycles += 1
            self.slot_counts = [0] * SLOTS_PER_CHANNEL
            self.ordered = True
        elif self.last_slot != -1 and slot not in (self.last_slot, self.last_slot + 1):
            self.ordered = False
        self.slot_counts[slot] += 1
        self.last_slot = slot


class FrameStream:
    """流式拆包，处理半包、粘包和噪声。物理包只计一次，周期按通道独立跟踪。

    cycle_id 属于最近一帧的通道，n_cycles 和 n_short_cycles 是各通道合计。
    通过 n_dropped 和 n_bad_checksum 区分失步字节数与校验错误帧数。
    """

    MAX_BUFFER = 64 * 1024

    # 判「这个通道还活着」的静默上限（秒）。取 5 s ≈ 3 个扫描周期：
    # 比周期长到不会被一次抖动误判，又比操作者点开关的反应时间短。
    ACTIVE_WINDOW_S = 5.0

    def __init__(self, clock=time.perf_counter, *, wire_format=WIRE_LEGACY,
                 sample_rate_hz: float | None = None) -> None:
        if wire_format not in _PARSERS:
            raise ValueError(f"未知协议版本：{wire_format}")
        self.wire_format = wire_format
        if sample_rate_hz is not None and sample_rate_hz not in (OLD_SAMPLE_RATE_HZ, SAMPLE_RATE_HZ):
            raise ValueError(f"不支持的每组采样率 {sample_rate_hz!r}")
        self.sample_rate_hz = sample_rate_hz
        self._parse = _PARSERS[wire_format]
        # 保留足以覆盖旧 paired 四通道整轮（9.6 秒）的静默阈值。
        if wire_format in DUAL_FORMATS:
            self.ACTIVE_WINDOW_S = 12.0
        self._buf = bytearray()
        self.n_frames = 0
        self.n_dropped = 0
        self.n_bad_checksum = 0
        self.has_waiting = False
        # --- 周期跟踪（按通道各一套）----------------------------------------
        self._slot_frames: dict[int, int] = {}
        self._clock = clock          # 可注入，便于自检里用确定性时钟
        self._cyc: dict[int, _ChannelState] = {}
        self._t_last = 0.0           # 最近一帧的 t_host，供 n_active 判静默
        self._last_ch = EXPECTED_CHANNEL   # 最近一帧的通道，供 cycle_id 兜底

    # -- 周期计数的对外口径 --------------------------------------------------
    # 多通道时：cycle_id 取最近一帧所属通道的（逐帧的那个值在 Frame 上，
    # 这里只是兜底），n_cycles / n_short_cycles 取各通道之和。
    @property
    def cycle_id(self) -> int:
        return self._cyc[self._last_ch].cycle_id if self._cyc else -1

    @property
    def n_cycles(self) -> int:
        return sum(v.cycles for v in self._cyc.values())

    @property
    def n_short_cycles(self) -> int:
        return sum(v.short_cycles for v in self._cyc.values())

    @property
    def channels_seen(self) -> tuple[int, ...]:
        """回传里出现过的通道号，升序。**以回传为准**，不含只下发过的。"""
        return tuple(sorted(self._cyc))

    def cycles_of(self, channel: int) -> int:
        """某个通道自己的周期数 —— 算该通道的周期率要用这个，不是 n_cycles。"""
        v = self._cyc.get(int(channel))
        return v.cycles if v else 0

    def measured_cycle_seconds(self, channel: int) -> float | None:
        """该组最近一个完整扫描周期的实测秒数。尚未完成或已静默时无值。"""
        state = self._cyc.get(int(channel))
        if state is None or self._t_last - state.last_time > self.ACTIVE_WINDOW_S:
            return None
        return state.period_s

    def slot_warning(self, channel: int) -> str:
        """当前通道上一整轮的实际档长与设置不符时提示，不自动改设备。"""
        state = self._cyc.get(channel)
        if state is None or self._t_last - state.last_time > self.ACTIVE_WINDOW_S:
            return ""
        actual = state.measured_slot_frames
        expected = self._slot_frames.get(channel, SAMPLES_PER_SLOT)
        if actual is None or actual == expected:
            return ""
        return f"通道 {channel} 每档实收 {actual} 帧，需 {expected} 帧"

    def set_slot_frames(self, channel: int, count: int) -> None:
        """由串口线程在写完命令后调用，仅更新对应组，不清空其他组。"""
        if channel not in CHANNELS_ALL:
            raise ValueError("channel 必须是 1~4")
        count = validate_slot_frames(count)
        if count != self._slot_frames.get(channel, SAMPLES_PER_SLOT):
            self._slot_frames[channel] = count
            state = self._cyc.get(channel)
            if state is not None:
                state.period_s = None
                state.measured_slot_frames = None

    @property
    def frames_per_cycle(self) -> int:
        """同帧数时按协议估算。异长共用灭灯的时序以实测周期为准。"""
        counts = [self._slot_frames.get(ch, SAMPLES_PER_SLOT)
                  for ch, state in self._cyc.items()
                  if self._t_last - state.last_time <= self.ACTIVE_WINDOW_S]
        if len(set(counts)) > 1 and self.wire_format in DUAL_FORMATS:
            if self.has_waiting:
                period = self.measured_cycle_seconds(self._last_ch)
                rate = self.sample_rate_hz or SAMPLE_RATE_HZ
                return round(period * rate) * len(counts) if period else 0
            return SLOTS_PER_CHANNEL * sum(counts)
        return frames_per_cycle(self.n_active, self.wire_format, include_waiting=self.has_waiting,
                                slot_frames=counts[0] if counts else SAMPLES_PER_SLOT)

    @property
    def n_active(self) -> int:
        """最近 `ACTIVE_WINDOW_S` 秒内还在发帧的通道数，至少 1。

        用「静默多久」而不是「出现过没有」：关掉一个通道后它不再发帧，
        若按「出现过」算，周期率换算会一直按旧通道数偏低。
        """
        if not self._cyc:
            return 1
        n = sum(1 for v in self._cyc.values()
                if self._t_last - v.last_time <= self.ACTIVE_WINDOW_S)
        return max(1, n)

    def reset(self) -> None:
        self._buf.clear()
        self.n_frames = self.n_dropped = self.n_bad_checksum = 0
        self.has_waiting = False
        self._cyc.clear()
        self._slot_frames.clear()
        self._t_last = 0.0
        self._last_ch = EXPECTED_CHANNEL

    def _stamp(self, frame: Frame, t_host: float) -> int:
        """每个物理包调用一次，配对探测器共用返回的周期号。"""
        ch = int(frame.channel)
        state = self._cyc.get(ch)
        if state is None:
            state = self._cyc[ch] = _ChannelState()
        if frame.is_waiting:
            # 等待帧也更新链路时间，但不启动新周期、不增加暗档样本数。
            self.has_waiting = True
        elif frame.dual_detector:
            slot = WL_DARK_CODE if frame.is_dark else CODE_BY_WAVELENGTH[frame.wavelength_nm]
            state.advance_paired(slot, t_host, self._slot_frames.get(ch, SAMPLES_PER_SLOT))
        else:
            state.advance_legacy(frame)
        self._last_ch = ch
        self._t_last = state.last_time = t_host
        return state.cycle_id

    def feed(self, data: bytes, t_host: float | None = None) -> list[Frame]:
        """`t_host` 留空则取 `self._clock()`；显式传入用于回放已归档的数据。"""
        t = self._clock() if t_host is None else float(t_host)
        self._buf.extend(data)
        if len(self._buf) > self.MAX_BUFFER:        # 异常流，别无限涨
            self.n_dropped += len(self._buf) - self.MAX_BUFFER
            del self._buf[:len(self._buf) - self.MAX_BUFFER]

        out: list[Frame] = []
        while True:
            i = self._buf.find(HEADER)
            if i < 0:
                # 保留末尾 1 字节，防止帧头被切在两次 feed 之间
                if len(self._buf) > 1:
                    self.n_dropped += len(self._buf) - 1
                    del self._buf[:-1]
                break
            if i > 0:
                self.n_dropped += i
                del self._buf[:i]
            if len(self._buf) < FRAME_LEN:
                break
            cand = bytes(self._buf[:FRAME_LEN])
            fr = self._parse(cand)
            if fr is None:
                # 可能是数据里恰好出现 55 AA。只吃掉这一个帧头再找下一个。
                if cand.startswith(_DATA_PREFIX) and checksum(cand) != cand[-1]:
                    self.n_bad_checksum += 1
                del self._buf[:len(HEADER)]
                self.n_dropped += len(HEADER)
                continue
            del self._buf[:FRAME_LEN]
            self.n_frames += 1
            samples = fr if isinstance(fr, tuple) else (fr,)
            cycle_id = self._stamp(samples[0], t)
            for sample in samples:
                out.append(replace(sample, t_host=t, cycle_id=cycle_id,
                                   sample_rate_hz=self.sample_rate_hz or sample.sample_rate_hz))
        return out


def split_fields(raw: bytes, wire_format: str = WIRE_LEGACY) -> list[str]:
    """按线上顺序分段，grouped 的状态字节独立显示。"""
    if raw.startswith(_COMMAND_PREFIX):
        fields = [HEADER, raw[len(HEADER):len(HEADER) + 1], raw[len(HEADER) + 1:_CODE]]
        fields.extend(bytes((value,)) for value in raw[_COMMAND_FIELDS])
        fields.extend((raw[_COMMAND_FIELDS.stop:-1], raw[-1:]))
        return [part.hex().upper() for part in fields]
    parts = [raw[:len(HEADER)]]
    parts.extend(bytes([raw[i]]) for i in range(len(HEADER), _CODE + 1))
    if wire_format in DUAL_FORMATS:
        if wire_format == WIRE_GROUPED:
            parts.append(raw[_SOURCE:_SOURCE + 1])
        parts.extend(raw[region] for region in _DUAL_ADC[wire_format].values())
        if wire_format == WIRE_GROUPED:
            parts.append(raw[_GROUPED_STATUS:_GROUPED_STATUS + 1])
        parts.append(raw[_RESERVED[wire_format]])
    else:
        parts.extend((raw[_LEGACY_DISTANCE:_LEGACY_DISTANCE + 1], raw[_LEGACY_ADC],
                      raw[_LEGACY_CHANNEL:_LEGACY_CHANNEL + 1], raw[_LEGACY_RESERVED]))
    parts.append(bytes([raw[FRAME_LEN - 1]]))
    return [part.hex().upper() for part in parts]


def format_frame(raw: bytes, wire_format: str = WIRE_LEGACY) -> str:
    """分段后的一行十六进制。"""
    return " ".join(split_fields(raw, wire_format))


def build_grouped_frame(wavelength_nm: float, far_adc: int, near_adc: int,
                        channel: int = EXPECTED_CHANNEL, *, status: int = STATUS_ZERO) -> bytes:
    """构造测试帧。默认保留早期 grouped 的零状态字节。"""
    if channel not in CHANNELS_ALL:
        raise ValueError("channel 必须是 1~4")
    if not (_valid_adc24(far_adc) and _valid_adc24(near_adc)):
        raise ValueError("ADC 必须在 24 位有符号范围内")
    b = bytearray(FRAME_LEN)
    b[:_GROUP] = _DATA_PREFIX
    b[_GROUP] = channel
    b[_SOURCE] = WL_DARK_CODE if wavelength_nm == 0 else CODE_BY_WAVELENGTH[wavelength_nm]
    expected = STATUS_WAITING if wavelength_nm == 0 else STATUS_ACTIVE
    if status not in (STATUS_ZERO, expected):
        raise ValueError("光源号与时隙状态不匹配")
    b[_GROUPED_STATUS] = status
    b[_GROUPED_ADC[FAR_CM]] = _adc_bytes(far_adc)
    b[_GROUPED_ADC[NEAR_CM]] = _adc_bytes(near_adc)
    return _finish_frame(b)


def build_paired_frame(wavelength_nm: float, far_adc: int, near_adc: int,
                       channel: int = 1) -> bytes:
    """旧版合并档码测试帧。"""
    if channel not in CHANNELS_ALL:
        raise ValueError("channel 必须是 1~4")
    slot = WL_DARK_CODE if wavelength_nm == 0 else CODE_BY_WAVELENGTH[wavelength_nm]
    b = bytearray(FRAME_LEN)
    b[:_CODE] = _DATA_PREFIX
    b[_CODE] = (channel - CHANNEL_MIN) * SLOTS_PER_CHANNEL + slot
    b[_PAIRED_ADC[FAR_CM]] = _adc_bytes(far_adc)
    b[_PAIRED_ADC[NEAR_CM]] = _adc_bytes(near_adc)
    return _finish_frame(b)


def build_cmd(run: bool, gear: int, channel: int = EXPECTED_CHANNEL,
              slot_frames: int | None = None) -> bytes:
    """byte4~7 为启停、光强、通道和每档帧数。

    启停和调光都发送每档帧数，省略参数时使用默认档长。
    显式指定的帧数仍须在 10～200 之间。填充和校验位置不变。
    保留逐通道启停。厂家资料中光强上限有 100、150 等口径，
    实机可响应 255，故此处仍使用原单字节上限。
    """
    if slot_frames is None:
        slot_frames = SAMPLES_PER_SLOT
    b = bytearray(FRAME_LEN)
    b[:_COMMAND_FIELDS.start] = _COMMAND_PREFIX
    b[_COMMAND_FIELDS] = bytes((
        CMD_START if run else CMD_STOP,
        max(BRIGHTNESS_MIN, min(BRIGHTNESS_MAX, int(gear))),
        max(CHANNEL_MIN, min(CHANNEL_MAX, int(channel))),
        validate_slot_frames(slot_frames),
    ))
    return _finish_frame(b)


# 快捷启停使用默认档长。
CMD_START_CH2 = build_cmd(True, BRIGHTNESS_DEFAULT, 0x02)
CMD_STOP_CH1 = build_cmd(False, 0x00, 0x01)


def build_brightness(gear: int, channel: int = EXPECTED_CHANNEL,
                     slot_frames: int | None = None) -> bytes:
    """光源档位指令（byte4 恒为**启动**）。gear = 0x00 ~ 0xFF，默认档位见 BRIGHTNESS_DEFAULT。

    `channel` 写进 byte6，指定这条指令作用在哪个采集通道上（1~4）。

    旧固件 2026-10-29 实测：
      · 下发 byte6=0x02 后数据帧的 byte10 确实回 0x02；
      · 通道**累加**不切换 —— 开了 2 号，1 号仍在跑；
      · **强度按通道分别生效**：对 2 号下发档位 100，1 号纹丝不动
        （693,722 → 674,276）；对 1 号下发 100，它才掉到 342,014。
        8 份文件口径一致。

    ⚠️ 档位是**一个字节**，超出范围时 build_cmd 会限幅。上限经历过
       0x0F → 0x96(150) → 0xFF(255) 三次上调；而厂家通讯协议文档写的是
       0~100（0x64）—— 口径不一致，见 build_cmd。

    byte7 为每档帧数，默认 100 帧（0x64）。

    ⚠️ 对 SRS 而言改档位是**安全**的：光强整体乘一个因子 B 时，
       A = −log10(B·I) = −log10(B) − log10(I)，两个探测器同减一个常数，
       **空间斜率完全不变**。所以不同体模块可以用不同档位迁就动态范围，
       不影响 G(λ)。但同一块的一次采集期间不要改。

       ① 五路 LED **不等比例** —— 2026-10-29 实测（同体模、探头不动，
          档位 255 与 100 各采一次）：十路的 100/255 比值在 0.384~0.507，
          极差 28.4%。等比例的话应当全都一样，所以这条**已被证伪**。
          *但它在 SRS 里抵消*：同一波长的两个距离上因子几乎相同
          （670: 0.507/0.505；770: 0.414/0.414），所以 I3/I4 基本不动，
          TOI 从 83.91 变到 83.67，只差 0.24 点。
          → 结论不变：**改档位对 SRS 安全**，但理由不是"等比例"，
            而是"同一波长的两个距离同比例"。
       ② 档位不改变 LED 峰值波长 —— **仍未验证**。文献上 LED 波长随驱动
          电流和结温漂移（0.1 nm/K 量级，调电流比 PWM 漂得多）。
          厂家通讯协议文档写「光源电流可调」，即是调电流 —— 漂得更多的那种。
          这条要上光谱仪才能验，不是软件能解决的。
    """
    return build_cmd(True, gear, channel, slot_frames)


def build_command(start: bool, brightness: int = BRIGHTNESS_DEFAULT,
                  channel: int = EXPECTED_CHANNEL, slot_frames: int | None = None) -> bytes:
    """旧接口，保留给既有调用方。

    ⚠️ 2026-10-29 修正：此前这里写「`start` 已无作用」并且**把 channel 也丢了**
       （函数体是 `build_brightness(brightness)`，两个参数都没传下去）。
       byte4 既然是启停位，`start` 就该生效。本仓库内无调用方，改之无碍。
    """
    return build_cmd(start, brightness, channel, slot_frames)


def build_frame(wavelength_nm: float, distance_cm: float, adc: int,
                channel: int = EXPECTED_CHANNEL) -> bytes:
    """造一个合法帧 —— 给模拟器和单元测试用。

    `wavelength_nm = 0.0` 造暗时隙帧（波长码 0x00）。
    """
    b = bytearray(FRAME_LEN)
    b[:_CODE] = _DATA_PREFIX
    b[_CODE] = WL_DARK_CODE if wavelength_nm == 0.0 else CODE_BY_WAVELENGTH[wavelength_nm]
    b[_LEGACY_DISTANCE] = CODE_BY_DISTANCE[distance_cm]
    b[_LEGACY_ADC] = _adc_bytes(adc)
    b[_LEGACY_CHANNEL] = channel
    return _finish_frame(b)
