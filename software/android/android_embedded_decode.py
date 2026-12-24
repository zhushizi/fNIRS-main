# -*- coding: utf-8 -*-
"""Android 进程内嵌解码服务 —— SRS 版（2026-10-30）。

Java 通过 Chaquopy 调 `dispatch_message()`，传入与现有 Host TCP Protocol
相同的 JSON 消息体；返回 JSON 数组字符串。**Java 侧一行不用改**：
信封（ver/type/seq/ts_ms/body）、消息类型、`channel` 字段、
`onLiveAnalysisBatch` 回调全部沿用。

与 APK 现有那份的唯一结构性差别就一处：

    旧： elif msg_type == "serial_data":  self._buffer.extend(payload)
         …                                （攒到 bye 之后才算一次）
    新： elif msg_type == "serial_data":  当场解帧 → 反演 → 逐点吐
                                          live_analysis_batch

为什么必须改这一处：设备是**连续监护**用的，"采完再算"拿不到实时读数。
当前串口按组号分流，每组档内采样率为 500 Hz。双组共用灭灯时段，各自回传暗帧。

⚠️ 两条必须在安卓界面上显形的限制，每个包里都带着：
   · `calibrated=false`  —— k/b 未标定，TOI 是**趋势量不是绝对血氧值**
   · `cal_channel`       —— 四通道共用 1 号的标定，
                            `channel != cal_channel` 时绝对值不可信
   不标出来，现场一定会把趋势量当可信血氧读数用。

⚠️ 还有一条在 `hello_ack` 里（不在每个包里，因为它一次会话不变）：
   · `cal_unit`          —— 这份 G(λ) 属于**哪一个物理探头/整机**。
                            G 修的是两个探测器之间的增益失配，是单台器件的
                            装配属性，**不跨机器转移**。null = 标定 JSON 没记，
                            现场无法回查「手机上这份 G 是哪台机器的」。
   量产时若仍是 null，第二台机器会用第一台的 G —— 不报错，只是悄悄偏。
"""
from __future__ import annotations

import base64
import binascii
import json
import time
import traceback
from typing import Any

from srs_cal.decoder import Decoder
from srs_cal.protocol import DEFAULT_WIRE_FORMAT

PROTOCOL_VERSION = 1
MAX_BODY_BYTES = 4 * 1024 * 1024        # 与 Java 侧 HOST_TCP_MAX_BODY_BYTES 一致
SERVER_ID = "fNIRS-SRS-Embedded-2.0"

_SERVICE: "EmbeddedDecodeService | None" = None


class EmbeddedDecodeService:
    """把 `Decoder` 包进现有的 JSON 消息信封里。本类不含任何算法。"""

    def __init__(self, server_id: str = SERVER_ID, *, wire_format: str = DEFAULT_WIRE_FORMAT) -> None:
        self.server_id = server_id
        self._seq = 0
        self._hello_ok = False
        self._decoder = Decoder(wire_format=wire_format)
        self._serial_bytes_total = 0
        self._serial_chunks = 0
        self._points_sent = 0

    # -- 信封 ----------------------------------------------------------
    def _next_seq(self) -> int:
        self._seq += 1
        return self._seq

    def _msg(self, msg_type: str, body: dict[str, Any]) -> dict[str, Any]:
        return {"ver": PROTOCOL_VERSION, "type": msg_type,
                "seq": self._next_seq(), "ts_ms": int(time.time() * 1000),
                "body": body}

    def _err(self, code: str, message: str,
             ref_seq: int | None = None) -> dict[str, Any]:
        body: dict[str, Any] = {"code": code, "message": message}
        if ref_seq is not None:
            body["ref_seq"] = ref_seq
        return self._msg("error", body)

    # -- 分发 ----------------------------------------------------------
    def handle_message(self, message: dict[str, Any]) -> list[dict[str, Any]]:
        out: list[dict[str, Any]] = []
        seq = message.get("seq")
        mtype = message.get("type")
        body = message.get("body") or {}

        if message.get("ver") != PROTOCOL_VERSION:
            return [self._err("VERSION_MISMATCH",
                              "Unsupported protocol version.", seq)]
        if not isinstance(body, dict):
            return [self._err("INVALID_JSON", "body must be an object.", seq)]

        if mtype == "hello":
            self._hello_ok = True
            out.append(self._msg("hello_ack", {
                "server_id": self.server_id, "ok": True,
                "client_id": body.get("client_id", ""),
                # 握手就把标定状态告诉安卓，不用等第一个数据包
                **{k: self._decoder.stats()[k]
                   for k in ("cal_version", "calibrated", "cal_channel",
                             "cal_unit", "python", "numpy")},
            }))
        elif mtype == "serial_data":
            out.extend(self._ingest_serial_data(body, seq))
        elif mtype == "heartbeat":
            # 心跳顺便把积压的点吐出去 —— 串口安静时也能把上一批收尾
            out.extend(self._emit(self._decoder.feed_bytes(None)))
        elif mtype == "capture_baseline":
            self._decoder.capture_baseline()
            out.append(self._msg("command_ack",
                                 {"ref_seq": seq, "ok": True,
                                  "command": "capture_baseline"}))
        elif mtype == "set_baseline_toi":
            ok = self._decoder.set_baseline_toi(
                float(body.get("toi", float("nan"))), body.get("channel"))
            out.append(self._msg("command_ack",
                                 {"ref_seq": seq, "ok": bool(ok),
                                  "command": "set_baseline_toi",
                                  "message": "" if ok else "还没有浓度基线"}))
        elif mtype == "reset_auc":
            self._decoder.reset_auc()
            out.append(self._msg("command_ack",
                                 {"ref_seq": seq, "ok": True,
                                  "command": "reset_auc"}))
        elif mtype == "set_avg":
            self._decoder.set_avg(int(body.get("n", 20)))
            out.append(self._msg("command_ack",
                                 {"ref_seq": seq, "ok": True,
                                  "command": "set_avg"}))
        elif mtype == "bye":
            # 收尾：把积压的点全吐完（分批，防一次返回过大）
            while True:
                pts = self._decoder.feed_bytes(None)
                if not pts:
                    break
                out.extend(self._emit(pts))
            out.append(self._msg("bye_ack", {
                "ref_seq": seq, "ok": True,
                "reason": body.get("reason", ""),
                "stats": self._decoder.stats()}))
        elif mtype == "error":
            pass                                 # 安卓上报的错误，记下即可
        else:
            out.append(self._err("UNSUPPORTED_TYPE",
                                 f"Unsupported message type: {mtype}", seq))
        return out

    def _ingest_serial_data(self, body: dict[str, Any],
                            seq: int | None) -> list[dict[str, Any]]:
        if not self._hello_ok:
            return [self._err("NOT_READY", "Send hello before serial_data.",
                              seq)]
        b64 = body.get("payload_b64", "")
        if not isinstance(b64, str):
            return [self._err("INVALID_BASE64",
                              "payload_b64 must be a string.", seq)]
        try:
            payload = base64.b64decode(b64, validate=True)
        except (binascii.Error, ValueError):
            return [self._err("INVALID_BASE64",
                              "payload_b64 is not valid standard Base64.",
                              seq)]
        n = body.get("byte_len")
        if n is not None and n != len(payload):
            return [self._err("LENGTH_MISMATCH",
                              "byte_len does not match payload length.", seq)]
        if len(payload) > MAX_BODY_BYTES:
            return [self._err("PAYLOAD_TOO_LARGE",
                              "serial_data payload too large.", seq)]
        if not payload:
            return []
        self._serial_bytes_total += len(payload)
        self._serial_chunks += 1
        # ⚠️ `t_host_ms`（可选）：这批字节**从串口读到的时刻**，毫秒。
        #
        #    给了就用它，没给才退回 Python 自己的时钟。为什么要 Java 给：
        #    插值扣暗是**按时间**在前后两个暗时隙之间插的，时间轴错了值就偏。
        #    而 Python 拿到的时刻是 JNI 调用那一刻，含 Java 侧的排队与
        #    批处理延迟；Java 在读串口那一行取 `SystemClock.elapsedRealtime()`
        #    要准得多。
        #
        #    实测这件事的量级：把同一段归档按"到达即当前时刻"喂进去
        #    （155 块在 111 ms 内跑完，等于把 100 秒压成 0.111 秒），
        #    TOI 末值 83.9631；按真实时刻喂是 84.1299 —— 差 0.17 个点。
        #    回放归档做黄金向量时也必须带它，否则不可复现。
        t_ms = body.get("t_host_ms")
        t_host = None if t_ms is None else float(t_ms) / 1000.0
        return self._emit(self._decoder.feed_bytes(payload, t_host=t_host))

    # -- 出站：把 Point 组装成 live_analysis_batch ----------------------
    def _emit(self, points) -> list[dict[str, Any]]:
        """每个点一条 `live_analysis_batch`。

        ⚠️ `replace_full_series=false` —— **逐点追加**（用户 2026-10-30 确认
           可以改）。旧链路是每秒整段重发，跑一小时就是 2400 点 × 8 条序列
           每秒重发一次，连续监护白白浪费带宽与安卓的解析时间。
           安卓重连 / 改基线 / 清屏时才需要整段重发，那几处另走。

        ⚠️ `cyt` **省略**（用户确认可选）：两波长解不出细胞色素，
           需 ≥4 波长且噪声降 11 倍。给不出就不给，不编。
        """
        out = []
        for p in points:
            self._points_sent += 1
            out.append(self._msg("live_analysis_batch", _body_of(p)))
        return out

    def stats(self) -> dict[str, Any]:
        d = dict(self._decoder.stats())
        d.update({"server_id": self.server_id, "hello_ok": self._hello_ok,
                  "serial_bytes_total": self._serial_bytes_total,
                  "serial_chunks": self._serial_chunks,
                  "points_sent": self._points_sent})
        return d


def _body_of(p) -> dict[str, Any]:
    """`Point` → `live_analysis_batch` 的 body。字段名对齐安卓既有解析。"""
    one = [p.t]
    return {
        "ok": True,
        "channel": p.channel,
        "times": one,
        # —— 绝对量（不依赖基线，开机就有）——
        "rso2": [p.rso2],                     # = TOI，百分数
        "hbo": [p.hbo], "hbr": [p.hbr],       # SRS 绝对浓度 µM
        "thi": [p.thi],                       # k·tHb 指数 µM
        # —— 相对基线的派生量（没有基线时全为 null）——
        #    ⚠️ 这一组 2026-10-30 补齐。第一版只发了 delta_thb / delta_thi，
        #    ΔHbO/ΔHbR/ΔTOI 和 AUC 全漏了 —— 写接入文档时才发现，
        #    文档里引用了 auc_min 而包体里根本没有这个字段。
        "delta_hbo": [p.d_hbo], "delta_hbr": [p.d_hbr],
        "delta_thb": [p.d_thb],
        "thi_ratio": [p.thi_ratio],           # 基线 = 1.00 的比值口径
        "delta_thi": [p.d_thi],               # thi_ratio − 1.00
        "delta_rso2": [p.d_toi],              # %O₂
        "delta_rso2_rel": [p.d_toi_rel],      # %
        # —— 去饱和负荷 ——
        "auc_min": p.auc_min,                 # %·min
        "auc_below_s": p.auc_below_s,         # 低于警戒线的累计秒数
        # —— 基线状态 ——
        "baseline_ready": p.baseline_ready,
        "latest_rso2_pct": p.rso2,
        "baseline_rso2_pct": p.baseline_rso2_pct,
        # —— 包的形状 ——
        "replace_full_series": False,         # 逐点追加，见 _emit 的说明
        "sample_count": 1,
        "window_start_s": p.t, "window_end_s": p.t,
        "unit": "uM",                         # 旧链路是 "M"（mol/L）
        "n_cycles": p.n_cycles,
        # —— 两条必须显形的限制 ——
        "calibrated": p.calibrated,
        "cal_channel": p.cal_channel,
        "flags": p.flags,
    }


# ---------------------------------------------------------------------------
# Chaquopy 调用的三个入口（签名与 APK 现有那份一致）
# ---------------------------------------------------------------------------
def _service() -> EmbeddedDecodeService:
    global _SERVICE
    if _SERVICE is None:
        _SERVICE = EmbeddedDecodeService()
    return _SERVICE


def dispatch_message(message_json: str) -> str:
    """:param message_json: 单条 JSON 消息（不含 4 字节长度头）
    :return: JSON 数组字符串，可能为空数组 []
    """
    try:
        message = json.loads(message_json)
        if not isinstance(message, dict):
            raise ValueError("message root must be a JSON object")
        replies = _service().handle_message(message)
    except Exception as exc:                                 # noqa: BLE001
        # ⚠️ 绝不把异常抛回 Java —— Chaquopy 那边是个 JNI 调用，
        #    抛过去只会变成一条没有上下文的崩溃。包成 error 消息返回。
        replies = [{"ver": PROTOCOL_VERSION, "type": "error",
                    "seq": 0, "ts_ms": int(time.time() * 1000),
                    "body": {"code": "INTERNAL_ERROR",
                             "message": f"{type(exc).__name__}: {exc}",
                             "traceback": traceback.format_exc()[-1500:]}}]
    return json.dumps(replies, ensure_ascii=False)


def get_stats_json() -> str:
    return json.dumps(_service().stats(), ensure_ascii=False)


def reset_service() -> None:
    """开新一次采集前调。清掉解码器状态，时间轴也重新起点。"""
    global _SERVICE
    _SERVICE = None


def build_command_hex(run: bool, gear: int, channel: int) -> str:
    """给 Java 用：造一条 26 字节指令帧，返回十六进制串。

    ⚠️ Python 侧**没有下行通路**（串口在 Java 手里），这里只造字节不发。
       提供它是为了避免两边各拼一份 —— APK 现有的 `build_command_frame`
       把 byte6（通道）恒置 0x00，于是没有办法单独关掉某个通道，
       而设备的通道是**累加**的：开了 2 号，1 号仍在跑。
    """
    return Decoder.build_command(run, gear, channel).hex().upper()
