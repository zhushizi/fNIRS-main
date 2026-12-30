# fNIRS SRS 解码器 —— 安卓接入说明

## 交付范围与版本核对

截至 2026-12-30，本文描述仓库中的 Python 解码包。目标 APK 的串口配置、界面和真机联调结果需要单独核实。

| 项目 | 安卓交付包 | 桌面 Online 默认 |
|---|---|---|
| 探测距离、采集波长 | 3 cm / 4 cm，670、770、810、850、950 nm | 相同 |
| 反演波长 | 670、770 nm | 770、810、850 nm |
| 增益 | `srs_cal/calibration_const.py` 内置 v5 双波长参数，沿用 CH1 标定 | CH1、CH2 分别补偿一次 2.136 倍硬件增益 |
| 每档帧数 | 100，双组 20 轮约 44 秒 | 50，双组 20 轮约 22 秒 |
| 取样段削顶 | 逐帧严格排除 | 默认按组均值判定，可切换为严格模式 |

两个入口都未做 k、b 绝对定标。前臂实验仅用于观察动态响应。不要直接把桌面 50 帧数据送给当前 100 帧配置，解码器会把不完整档排除。下文的协议和数值示例均以安卓入口为准。

### 生成与核验

从仓库根目录运行 `python software/tools/build_android_bundle.py`，默认输出 `software/dist/android_python/`，也可提供单独的输出目录。脚本按源清单生成文件并执行校验。交付时保留 `BUNDLE.json`，核对来源提交、工作区修改标记和各文件 SHA-256。修改源文件后重新生成，避免单独编辑交付副本。

运行 `python software/srs_cal/selftest.py`。第 22 组检查算法依赖，第 23 组核对标定常数、生成包、改动检出、子进程和 PC 同参数回放。记录档长、归档名和非零比对点数。2026-12-30 本机回放 `20261215_112005.srsraw`（旧 paired 协议，每档 100 帧）得到单通道 240 点，TOI 逐点相同。该结果不覆盖新 grouped 双通道 50 帧配置和 APK 真机。

## 串口数据协议（grouped）

安卓串口改为 **460800 baud、8N1**，每组档内采样率 **500 Hz**。
下行启停、调光指令的第 7 字节（从 0 计）为每档帧数，SRS 使用 100（`0x64`）。上行数据帧共 26 字节。

```text
偏移0..1  55 AA
偏移2     1A
偏移3     02
偏移4      组号 0x01..0x04，对应通道 1..4
偏移5      组内光源编号 0x00..0x05
偏移6..9   远端 4 cm ADC，大端 24 位有符号，符号扩展到 4 字节
偏移10..13 近端 3 cm ADC，格式同上
偏移14    状态 00 全灭（旧版亮档也填 00），01 本组亮，02 本组等待
偏移15..24 10 字节全零
偏移25     sum(bytes[2:25]) & 0xFF
```

每组光源编号 00..05 依次为灭灯、670、770、810、850、950 nm。例如 `02 05` 是第 2 组的 950 nm。
每档 100 帧时单组每轮 600 帧，约 1.2 秒。双组共用 0.2 秒的灭灯时段，各交替回传 100 帧暗值，分别扣暗。
五个亮灯档按组轮发，每组每档约 0.2 秒。双组每轮约 2.2 秒，共 2200 帧，含 1000 帧本组等待。等待帧不参与扣暗、档均值或周期判定。

500 Hz 下每档跳过前 40 帧（80 ms），后 60 帧每 10 帧（20 ms）分组平均，再按 MAD 剔除异常组。反演波长按相邻灭灯档插值扣暗。反演档或相邻灭灯档的取样段削顶时排除整轮，各路对同一批有效周期求均值。
一档在下一档到来时封口；非100帧的档丢弃并统计，连续暗帧只开启一个周期。
默认 20 周期窗口在单组时约覆盖 24 秒，双组时约覆盖 44 秒，首个TOI还需等待下一档暗值；相对量再等待20个有效TOI点建立基线。
原始帧全部保留，远/近两路共享主机接收时间。一批串口数据中的帧仍使用同一主机时刻，
这是接收时刻而非设备采样时间；设备目前未提供时间戳或序号。

`Decoder()` 和 `EmbeddedDecodeService()` 默认解析 `grouped`。历史归档按头部的 `wire_format` 指定版本，合并档码的旧双探测器数据用 `paired`，缺少该字段的旧归档用 `legacy`。
低层 `FrameStream()`、`parse_frame()`、`build_frame()` 为旧调用方保留 legacy 语义。新数据使用 `FrameStream(wire_format=DEFAULT_WIRE_FORMAT)`、`parse_grouped_frame()`、`build_grouped_frame()`。

Python包更新不能代替安卓Java侧的波特率设置，Java打开串口时也必须使用460800。

> 这份文档和代码在**同一个交付包**里。包由仓库生成，见 `BUNDLE.json`
> 里的 `source_commit`：现场任何时候都能回答「手机上这份是哪一版」。

---

## 一、放哪

把包里**除本文件与 `BUNDLE.json` 外的全部内容**拷进安卓工程的 Python 源码目录：

```
app/src/main/python/
    android_embedded_decode.py      ← 入口，Java 调它
    srs_cal/                        ← 9 个文件
    fnirs_pipeline/                 ← 5 个文件
```

入口文件 `android_embedded_decode.py` 必须来自同一份交付包。旧 APK 曾把编号 01/02 解释为 940/660 nm 并把负 ADC 当作无符号数。2026-10-30 的兼容性检查中，24 个波长映射全部错误，24 个 ADC 中 13 个解错。另一套 3 cm / 1 cm TCP 程序的编号 01 指 850 nm，也不能用于解析当前设备。迁移时同时检查协议版本、暗档、距离顺序、ADC 符号和通道分发。

### 依赖

解码包第三方依赖仅有 `numpy`。在目标 APK 的 Chaquopy 环境中核实安装及版本，可用握手返回的 `python`、`numpy` 字段做现场核对。

---

## 二、Java 怎么调

签名与你们现有的完全一致，`EmbeddedDecodeBridge.java` 那一行不用动：

```java
String reply = Python.getInstance()
        .getModule("android_embedded_decode")
        .callAttr("dispatch_message", messageJson)
        .toString();
```

返回的是一个 **JSON 数组字符串**，元素是若干条应答消息，可能为空数组 `[]`。
逐条按 `type` 分发：

```java
JSONArray arr = new JSONArray(reply);
for (int i = 0; i < arr.length(); i++) {
    JSONObject m = arr.getJSONObject(i);
    JSONObject body = m.getJSONObject("body");
    switch (m.getString("type")) {
        case "live_analysis_batch": callback.onLiveAnalysisBatch(body); break;
        case "hello_ack":           /* 读标定状态，见 §五 */           break;
        case "command_ack":         /* 基线/AUC 命令的回执 */           break;
        case "bye_ack":             /* body.stats 里有链路统计 */        break;
        case "error":               /* 见 §六 */                       break;
    }
}
```

另外三个入口：

| Python 函数 | 用途 |
|---|---|
| `get_stats_json() -> String` | 任何时候取链路与标定状态（JSON） |
| `reset_service()` | **开新一次采集前调**，清掉解码状态与时间原点 |
| `build_command_hex(run, gear, channel) -> String` | 造指令帧，见 §四 |

---

## 三、消息流程

```
reset_service()                          ← 新一次采集前

hello          →  hello_ack              ← 握手，顺带拿到标定状态
serial_data    →  [live_analysis_batch…] ← 每送一批串口字节，可能回 0~N 条
serial_data    →  [live_analysis_batch…]
…
bye            →  [剩余的点…] + bye_ack   ← 收尾，bye_ack.body.stats 是链路统计
```

### 3.1 `hello`（必须先发）

```json
{"ver":1,"type":"hello","seq":1,"ts_ms":1730000000000,
 "body":{"client_id":"android-app"}}
```

`hello_ack` 的 body 里带着 **`cal_version` / `calibrated` / `cal_channel` /
`cal_unit` / `python` / `numpy`** —— 不用等第一个数据包就能知道标定状态和
运行环境。`cal_unit` 见 §5.3。

### 3.2 `serial_data`（主通路）

```json
{"ver":1,"type":"serial_data","seq":2,"ts_ms":…,
 "body":{"payload_b64":"VaoaAgE…",
         "byte_len":260,
         "t_host_ms":123456.789}}
```

| 字段 | 必填 | 说明 |
|---|---|---|
| `payload_b64` | ✅ | 串口原始字节的标准 Base64（不是解析过的帧） |
| `byte_len` | 可选 | 给了就校验，对不上回 `LENGTH_MISMATCH` |
| `t_host_ms` | **强烈建议** | **这批字节从串口读到的时刻**，毫秒。见下 |

> ### ⚠️ `t_host_ms` 不给会怎样 —— 读数会系统性偏移
>
> 不给则退回 Python 自己的时钟，而那是 JNI 调用那一刻，含 Java 侧的
> 排队与批处理延迟。暗电平扣除是**按时间**在前后两个暗时隙之间插值的，
> 时间轴偏了读数就偏。
>
> 实测：把同一段数据按"到达即当前时刻"喂进去（155 块在 111 ms 内跑完，
> 等于把 100 秒压成 0.111 秒），TOI 末值 **83.9631**；
> 按真实时刻是 **84.1299**。差 0.17 个点。
>
> Java 侧在**读串口那一行**取 `SystemClock.elapsedRealtime()` 填进来即可。

> ### ⚠️ 分块别太大
>
> 一次调用里的所有帧共用一个时间戳，块越大时间分辨率越粗：
>
> | 每块字节 | 帧数 | TOI 末值 |
> |---|---|---|
> | 26 | 1 | 84.1299 ← 与 PC 完全一致 |
> | 130 | 5 | 84.1301 |
> | 260 | 10 | 84.0587 |
> | 1040 | 40 | 84.1154 |
>
> 差值在 0.07 点以内，远低于噪声底（σ 0.047~0.118），**实用上无所谓**。
> 按串口自然读到多少就送多少即可，不必刻意攒。

### 3.3 控制命令（安卓 → 解码器）

| type | body | 说明 |
|---|---|---|
| `capture_baseline` | — | 重新采一轮基线，**广播到所有通道** |
| `set_baseline_toi` | `{"toi":65.0,"channel":1}` | 手填 TOI 基线，**只作用于该通道** |
| `reset_auc` | — | AUC 清零，参考点取当前基线的 TOI |
| `set_avg` | `{"n":20}` | 平均窗口（周期数），默认 20 |
| `heartbeat` | — | 串口安静时把积压的点吐出来 |
| `error` | 任意 | 安卓上报自己那侧的错误。解码器**收下但不回**（返回空数组），只作记录 |

前五种都回 `command_ack`：`{"ref_seq":…, "ok":true, "command":"…"}`。
`ok:false` 时 `message` 里有原因 —— 例如还没有浓度基线就发
`set_baseline_toi`（见 §3.4）。

### 上行消息一览（共 9 种）

`hello`、`serial_data`、`heartbeat`、`capture_baseline`、
`set_baseline_toi`、`reset_auc`、`set_avg`、`bye`、`error`。

其余任何 type 都回 `error`，code 为 `UNSUPPORTED_TYPE`。

### 下行消息一览（共 5 种）

`hello_ack`、`live_analysis_batch`、`command_ack`、`bye_ack`、`error`。

基线与 AUC 的语义比较绕，单列一节 —— 见 §3.4。

---

### 3.4 基线与 AUC 的语义

> 这一整套判断都在解码器里（`BaselineManager`）。
> **不要在安卓侧另写一套** —— 两边各判一次，出了分歧无从查起。
> 安卓只负责发命令、读状态。

#### 基线：三条路

| 怎么来的 | 要发什么 | 说明 |
|---|---|---|
| **自动** | 什么都不用发 | 开机后攒够 **20 个点**（约 30 s）自动设上；带异常标志的点会被跳过 |
| **抓取当前** | `capture_baseline` | **重新攒 20 个点**再设上 —— 不是拿此刻那一个点 |
| **手填 TOI** | `set_baseline_toi` | **只改 TOI 那一项**，HbO/HbR/tHb 的基线不动 |

```json
{"ver":1,"type":"capture_baseline","seq":5,"ts_ms":…,"body":{}}
{"ver":1,"type":"set_baseline_toi","seq":6,"ts_ms":…,
 "body":{"toi":65.0,"channel":1}}
```

两处容易踩的：

- **作用范围不一样。** `capture_baseline` 广播到所有通道，各通道各取自己
  此刻的值（一次操作、各存各算）。`set_baseline_toi` **只作用于
  `channel` 指定的那一个**；不给 `channel` 就是 1 号。
  为什么不广播：操作者填的数是看着某一路的读数填的，广播给别的通道
  等于替它们编一个基线。
- **没有浓度基线时手填会被拒。** 返回 `command_ack` 的 `ok:false`，
  `message` 为「还没有浓度基线」。因为 ΔHbO/ΔHbR/ΔtHb 需要抓取得到的
  浓度基线，手填只能改 TOI 那一项。先等自动基线或点「抓取当前」。

基线状态从每条 `live_analysis_batch` 里读：`baseline_ready`、
`baseline_rso2_pct`。基线没建立前，`delta_*` 系列全是 `null`。

#### AUC：基准值**不单独设**，取当前基线的 TOI

```json
{"ver":1,"type":"reset_auc","seq":7,"ts_ms":…,"body":{}}
```

三个量的关系：

```
参考点 ref_toi = 复位那一刻的基线 TOI
警戒线         = ref_toi × (1 − 0.20)          ← 即基线的 80%
AUC            = ∫ max(警戒线 − TOI, 0) dt     ← 单位 %·min，字段 auc_min
```

**警戒线固定是基线 TOI 的 80%，不可通过接口配置**（要改得改解码器里的
`AUC_REL_DROP` 常量并重新出包）。

#### ⚠️ AUC 与基线是**解耦**的

照 MOC400 的设计：**BL 随时可重抓、可手填，而 AUC 是整台手术的累计账，
不该跟着被清掉。**

| 发了什么 | 基线 | AUC 参考点 | AUC 累计值 |
|---|---|---|---|
| `capture_baseline` | 重设 | **不动** | **不清零** |
| `set_baseline_toi` | 只改 TOI | **不动** | **不清零** |
| `reset_auc` | **不动** | 取当前基线 TOI | 清零 |

所以：**重抓基线不会把已经累计的去饱和负荷抹掉**；反过来 AUC 复位也不碰
基线。要让 AUC 跟着新基线走，**得在抓完基线之后再发一次 `reset_auc`**。

`ref_toi` 为空时（还没有基线、或从未复位过）**AUC 不累计**，
包里的 `auc_min` / `auc_below_s` 是 `null`。

### 3.5 `bye`

回 `bye_ack`，body 里有 `stats`：

```json
{"n_frames":1544,"n_dropped":0,"n_bad_checksum":0,"n_short_cycles":0,
 "channels":[1,2],"cycles_by_channel":{"1":65,"2":65},"n_active":2,
 "calibrated":false,"cal_channel":1,"cal_unit":null,
 "python":"3.9.23","numpy":"2.0.2"}
```

`n_dropped` / `n_bad_checksum` 不为零说明串口链路有问题，该查线。

---

## 四、`live_analysis_batch` 的字段

每次反演出一条，**逐点追加**（`replace_full_series:false`），数组长度恒为 1。

```json
{"ver":1,"type":"live_analysis_batch","seq":90,"ts_ms":1730000012345,
 "body":{
   "ok": true,
   "channel": 1,
   "times": [97.653],

   "rso2": [84.1299],
   "hbo": [11.0847], "hbr": [2.0910],
   "thi": [13.1757],

   "delta_hbo": [0.0601], "delta_hbr": [-0.1032],
   "delta_thb": [-0.0431],
   "thi_ratio": [0.9967], "delta_thi": [-0.0033],
   "delta_rso2": [0.3285], "delta_rso2_rel": [0.3919],

   "auc_min": 0.0, "auc_below_s": 0.0,

   "baseline_ready": true,
   "latest_rso2_pct": 84.1299,
   "baseline_rso2_pct": 83.8014,

   "replace_full_series": false,
   "sample_count": 1,
   "window_start_s": 97.653, "window_end_s": 97.653,
   "unit": "uM",
   "n_cycles": 20,
   "calibrated": false,
   "cal_channel": 1,
   "flags": []
 }}
```

**缺测处理**　当没有共同有效周期、血红蛋白浓度解为负或 TOI 在校正前后越界时，保留时间和 `flags`。`rso2`、`hbo`、`hbr`、`thi` 及相对量返回 `[null]`，`latest_rso2_pct` 返回 `null`。界面显示缺测并断开曲线，不补零、不延用上一点。AUC 保留累计值，跳过缺测区间。有效的 `delta_rso2` 可以为负，表示相对基线下降。

**绝对量**（不依赖基线，首次满窗后开始返回）

| 字段 | 含义 | 与旧版的差别 |
|---|---|---|
| `channel` | 采集通道 1~4，当前协议直接读取 byte4 的组号 | 旧版恒1 |
| `times` | 数据时刻，秒（相对本次采集第一个样本） | 同 |
| `rso2` | **TOI，百分数** | SRS 反演值，绝对值标定状态见 `calibrated` |
| `hbo` / `hbr` | SRS 绝对浓度，µM | **旧版这两个是 ΔHbO/ΔHbR** |
| `thi` | k·tHb 指数，µM | 同 |

**相对基线的派生量**（基线未建立时**全为 `null`**）：

| 字段 | 含义 | 单位 |
|---|---|---|
| `delta_hbo` / `delta_hbr` / `delta_thb` | 相对基线的浓度变化 | µM |
| `thi_ratio` | THI 比值口径，**基线 = 1.00** | — |
| `delta_thi` | `thi_ratio − 1.00` | — |
| `delta_rso2` | TOI 相对基线的变化 | %O₂ |
| `delta_rso2_rel` | 同上的相对百分比 | % |

**去饱和负荷**（AUC 参考点未设时为 `null`，见 §3.4）：

| 字段 | 含义 | 单位 |
|---|---|---|
| `auc_min` | ∫ max(警戒线 − TOI, 0) dt | %·min |
| `auc_below_s` | 低于警戒线的累计时长 | 秒 |

**包的形状与状态**：

| 字段 | 含义 | 与旧版的差别 |
|---|---|---|
| `baseline_ready` / `baseline_rso2_pct` | 基线是否已建立、基线的 TOI | 后者不再是固定 65.0 |
| `latest_rso2_pct` | 本点的 TOI（= `rso2[0]`，给只取单值的界面用） | 同 |
| `sample_count` | 本包里有几个点，**恒为 1**（逐点追加） | 旧版是这一批的点数 |
| `window_start_s` / `window_end_s` | 本包覆盖的时间范围，逐点模式下两者相等 | 同 |
| `unit` | `"uM"`（微摩尔） | **旧版是 `"M"`（摩尔），差 10⁶** |
| `replace_full_series` | `false` = 追加这一点 | 旧版恒 `true`，每秒整段重发 |
| `n_cycles` | 本点共同保留的扫描周期数，0 表示没有有效轮次 | 新增 |
| `cyt` | **不再出现** | 两波长解不出细胞色素，需 ≥4 波长 |
| `calibrated` | **新增**，见 §五 | — |
| `cal_channel` | **新增**，见 §五 | — |
| `flags` | **新增**，物理判据与质量标志（中文串数组） | — |

> 没有值的量一律是 `null`，**不是 `0`**。把 `null` 当 0 画，
> 基线建立之前那段会画出一条假的"零线"。

> `replace_full_series` 的整段替换分支**请保留**。安卓重连、改基线后全段
> 重算、清屏这三种情况仍会置 `true` 并一次性回整段。

---

## 五、⚠️ 两条必须在界面上显形的限制

这两条不标出来，现场一定会把趋势量当可信血氧读数用。

### 5.1 `calibrated: false` —— 不是绝对血氧值

当前标定 `k=1.0 / b=0.0`，即**尚未做降氧定标**。此时 TOI 是**趋势量**：
变化方向和幅度有意义，绝对数值不代表真实血氧饱和度。

需要合格的动脉阻断实验才能定标。**`calibrated` 为 `false` 时，
界面上必须有明确提示**（例如读数旁常驻「未标定 · 仅供趋势参考」）。

### 5.2 `cal_channel` —— 别的通道用的是 1 号的标定

四个采集通道当前**共用 1 号通道的标定**。换通道 = 换一整套光学器件，
增益修正 G(λ) 不跨套件转移。

**`channel != cal_channel` 时，该通道的绝对值不可信**，只能看相对变化。
界面上同样要标出来。

### 5.3 `cal_unit` —— 这份标定属于哪一台机器

在 `hello_ack` 里给（一次会话不变，不随每个包重复）。

上一节那条「G(λ) 不跨套件转移」的理由再往上一层就是：**G 也不跨机器转移。**
它修的是两个探测器之间的增益失配 —— 那是单台器件的**装配属性**，不是型号属性。

`cal_unit` 是这份 G 所属的物理探头/整机编号。

> ⚠️ **当前为 `null`** —— 标定 JSON 里没有记录。
> 也就是说现在无法回答「手机上这份 G 是哪台机器标出来的」。

对安卓端的影响：

- **现在只有一台机器，没有实际风险。**
- **量产时如果还是 `null`，第二台机器会用第一台的 G** —— 不报错，不越界，
  只是读数悄悄偏掉。这比报错危险。
- 所以安卓端建议：**`cal_unit` 为 `null` 时在工程/调试界面上提示一下**，
  别让它无声无息地过去。正式界面不用显示（它不是给临床看的）。

解决方向有两条，由 PC 侧决定，安卓侧只需知道结论：
**一机一包**（每台机器装自己的包），或**由设备上报 G**（需固件加读回通路）。

---

## 六、错误处理

Python 侧**绝不向 Java 抛异常**（JNI 那头只会变成一条没有上下文的崩溃）。
任何内部错误都包成一条消息返回：

```json
{"ver":1,"type":"error","seq":0,"ts_ms":…,
 "body":{"code":"INTERNAL_ERROR","message":"…","traceback":"…"}}
```

| code | 含义 |
|---|---|
| `VERSION_MISMATCH` | `ver` 不是 1 |
| `INVALID_JSON` | `body` 不是对象 |
| `NOT_READY` | 没先发 `hello` 就发 `serial_data` |
| `INVALID_BASE64` | `payload_b64` 不是合法标准 Base64 |
| `LENGTH_MISMATCH` | `byte_len` 与实际长度不符 |
| `PAYLOAD_TOO_LARGE` | 单次超过 4 MB |
| `UNSUPPORTED_TYPE` | 未知的 `type` |
| `INTERNAL_ERROR` | 其余，`traceback` 里有现场 |

### 线程

`dispatch_message` **内部加了锁**，多线程调用安全。
但同一次采集请用同一个进程状态；开新采集前调 `reset_service()`。

### 性能

当前双组固件全程交替回传，串口合计约 1000 帧/秒（26,000 字节/秒）。解码耗时应在目标设备上实测。

单次 `dispatch_message` 最多返回 **64** 个点，超出的留到下次调用继续吐，
一个都不丢（防止一次返回撞上 4 MB 消息上限）。

---

## 七、Java 侧按通道下发指令

Java 负责串口写入，Python 的 `build_command_hex` 返回完整十六进制指令。旧版函数把 byte6 固定为 0，迁移时须改为目标通道编号，同时传输 byte7 的档长。启动通道 2 后通道 1 仍会运行，停止时也需要单独指定通道。

```java
String hex = Python.getInstance()
        .getModule("android_embedded_decode")
        .callAttr("build_command_hex", true, 50, 2)    // 启动通道2，默认光强50
        .toString();
// "55AA1A01013202640000000000000000000000000000000000B4"  → 转成 byte[] 往串口写
```

安卓端显式传入光强。当前默认值为十进制 50（`0x32`）。启动、调光及停止时 byte7 均带默认 100 帧（`0x64`）。

| 动作 | 调用 | 产出（前 8 字节） |
|---|---|---|
| 启动通道 1，档位 50 | `build_command_hex(true, 50, 1)` | `55 AA 1A 01 01 32 01 64` |
| 启动通道 2，档位 50 | `build_command_hex(true, 50, 2)` | `55 AA 1A 01 01 32 02 64` |
| 关闭通道 1 | `build_command_hex(false, 0, 1)` | `55 AA 1A 01 00 00 01 64` |

**档位是按通道分别生效的**（实测：对 2 号下发档位 100，1 号的读数纹丝不动）。

---

## 八、自检清单（接入后照着过一遍）

1. `hello_ack` 回来了，`numpy` 字段不为空 → Chaquopy 和 numpy 都正常
2. 送几块 `serial_data` 后开始收到 `live_analysis_batch` → 实时通路通
3. `body.channel` 与设备实际开的通道一致 → 通道分发正常
4. `bye_ack.body.stats.n_dropped` 和 `n_bad_checksum` 都是 0 → 串口链路干净
5. `n_short_cycles` 是 0 → 没丢帧
6. 界面上能看到 `calibrated=false` 的提示 → §5.1 落实了
7. 关掉某个通道后，该通道不再有 `live_analysis_batch` → §七 的字节加对了
8. `live_analysis_batch` 按 `channel` 逐点追加，核对 `unit="uM"`、`replace_full_series=false`、`cyt` 缺省及 `null` 的断线处理。检查 `cal_channel` 不匹配提示和 `cal_unit` 是否记录。
9. 一路停启或切换查看时，另一路的滑窗与基线应保持连续。用同一段原始帧及相同的 `t_host_ms` 对比丢帧、削顶、空值、基线、AUC 和 TOI。若迁移到每档 50 帧，先同步下行命令、解析器、聚合器、波长与增益配置，再进行双通道真机验收。

第 1~5 条有一条不过，先别往下接，把它查清楚 —— 后面出的数都建立在它上面。
