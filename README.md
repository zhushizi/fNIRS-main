# fNIRS 上位机

当前 3 cm / 4 cm 双探测器样机使用 [SRS 串口程序](software/srs_cal/)。查看实时 TOI 请运行 `srs_cal.online`。参见 [Online 算法与优化计划](docs/Online算法与优化计划.md)、[硬件增益与体模交叉验证](docs/SRS硬件增益与体模交叉验证.md)和[文档索引](docs/README.md)。

## 常用操作

在已有的 `fnris` 环境中，从仓库根目录进入 `software`。以下命令按需单独运行。

```powershell
cd software
python -m srs_cal.online --no-autostart    # 查看在线界面，手动选择串口和档位
python -m srs_cal.online --strict-clipping --no-autostart  # 恢复按原始帧严格判定
python -m srs_cal.acquire --no-autostart   # 体模采集，导出 Excel
python -m srs_cal.filter_view              # 五波长原始波形、滤波和频谱
python -m srs_cal.dual_raw_view            # 单组近端和远端连续波形、因果滤波和频谱
python -m srs_cal.calibrate_srs --help     # 查看离线标定选项，旧入口 run_srs_v1 也可用
python -m srs_cal.selftest                 # 无需连接硬件
```

`online` 和 `acquire` 省略 `--no-autostart` 时会尝试自动连接并下发档位。两者都支持 `--simulate`。同一个串口一次只由一个程序打开。

单独配置桌面 SRS 环境可参考 [requirements-srs.txt](software/requirements-srs.txt)，其中记录了 Python 3.9 下核对过的直接依赖。原有 [requirements.txt](software/requirements.txt) 供旧流程使用。

## 修改 SRS 串口协议

| 修改内容 | 入口 |
|---|---|
| 帧布局、波长与通道映射、采样率、默认光强、每档帧数、校验、启停与调光指令 | [protocol.py](software/srs_cal/protocol.py) |
| 桌面默认端口、串口读批和接收时间戳 | [serial_io.py](software/srs_cal/serial_io.py) |
| Qt 串口线程、发送队列和模拟器 | [workers.py](software/srs_cal/workers.py) |
| 档内跳帧、分组、异常值剔除和均值 | [robust.py](software/srs_cal/robust.py) |

桌面串口和安卓解码器使用 `grouped` 格式。波特率 460800，启停和调光共用 26 字节指令，整帧偏移从 0 开始。

| 下行偏移 | 内容 |
|---|---|
| 0–3 | `55 AA 1A 01` |
| 4–6 | 运行 `01` 或停止 `00`、光强 0～255（默认十进制 50 写 `32`）、通道 1～4 |
| 7 | 启动、调光和停止均带每档帧数，十进制 10～200。桌面默认 50 帧写 `32`，100 帧写 `64` |
| 8–24 | 17 个 `00` |
| 25 | `sum(frame[2:25]) & 0xFF`，含帧数 |

`acquire`、`online`、`dual_raw_view` 共用 `protocol.BRIGHTNESS_DEFAULT`，当前为 50。自动启动时可通过 `--gear` 覆盖 `acquire` 和 `online` 的启动光强。

`acquire`、`online` 和 `dual_raw_view` 共用 `serial_io.DEFAULT_SLOT_FRAMES`。默认设置下，串口连接成功后，程序向所选通道发送一次启动指令，光强 50、每档 50 帧（500 Hz 下为 100 ms）。仅切换查看通道不会发送指令。

在 `dual_raw_view` 顶部的“打开归档”右侧勾选“启动自动调节光强”后，每次连接都会启动 CH1 和 CH2，分别调光和计时。该选项首次使用默认关闭，重启后保留上次选择。切换查看通道可分别设置两路的“调光上限”，默认上限 250 档，首试 125 档，每档 50 帧。连接后可用“启动 / 调光”手动接管当前通道。

`online` 使用同一套自动调光算法，开关和两路上限单独记忆，首次默认关闭。连接前在顶部勾选“启动自动调节光强”，在主页 CH1、CH2 卡片分别设置上限。连接后各自显示档位、次数和耗时。若程序已经自动连接，先断开再勾选，或用 `--no-autostart` 启动。显式指定 `--gear` 时本次启动使用固定档位，不改已保存的偏好。模拟模式不自动调光。每档少于 30 帧时无法自动调光，可取消勾选或增加启动档长。

试调期间，`online` 继续保存原始帧，各路的试调帧不进入血氧平均窗、基线或 AUC。各路结束调光后独立开始测量，失败时提示原因并继续采集。修改光强、帧数或手动启停只接管对应通道。自动模式断开或退出时会向仍在运行的 CH1、CH2 请求停灯并等待写入。自动模式归档头的 `gear_by_channel` 记录各路已写入串口的运行档位，`auto_tuning_channels` 标出仍在试调的通道。

自动调光按每档从第 1 帧起，每 10 帧分别计算近端、远端的有符号 ADC 均值，再取绝对值。默认每档 50 帧，共 5 组。亮档以五个波长、两个距离中的最大组均值幅度为准，目标为满量程的 75%～85%。亮档或全灭档的组均值幅度达到 90% 时降档。单帧削顶仍在原始波形中标红，可能被均值掩盖，锁定后仍需检查原始波形。显示区的均值和滤波选项不影响调光。

`online` 的“光强”和“每档”按通道独立保存。按回车立即发送，连续点箭头后停顿 400 ms 只发最后一组值。两项合并成一条启动指令，会开启当前查看的通道。若只需查看，请用通道下拉框。顶部“已写入”表示串口驱动收到了完整指令，设备不回读光强。

改变光强或每档帧数会清除该通道的曲线、基线和平均窗口，并新开一份原始归档。其他通道保留原设置和历史。双通道共享全灭时段，建议使用相同档长并留意实收帧数提示。未启用自动调光时，手动重连恢复光强 50 和启动档长，默认 50 帧。可用 `--slot-frames 100` 等参数指定启动档长，范围为 10～200。协议接口和独立解码器仍默认 100 帧。

在波形窗口的光强框按回车、点击“启动 / 调光”或“应用帧数”都会同时发送当前光强和每档帧数。所选通道的全灭和五个波长共用该帧数。切换通道、仅编辑数字或打开归档均不发送。“停止通道”发送停止指令和光强 0，保留帧数和串口连接。状态栏显示指令写入时间和上一个亮档的实收帧数。

`acquire` 第二行的“每档”控制全灭和各波长的物理帧数（10～200），“每次采集”控制扣暗后要收集的档均值总量。光强框或每档帧数框按回车立即发送，箭头连续调节会在停顿 400 ms 后合并发送。采集期间锁定设置。

`acquire` 在本次连接内独立记忆各通道的光强和帧数。切换采集通道只恢复该通道的设置，取消尚未发出的调节，不改变任何通道的开关。停止时发送光强 0，保留启动设置。重新勾选开关或点击“启动通道2”会使用目标通道记忆的设置。未下发过的通道显示默认值，Excel 中的光强记为“未知”。“已写入串口”表示串口驱动已接收完整指令，设备没有光强回读，实际亮度变化需结合未削顶的同波长 ADC 判断。

上行数据帧共 26 字节。

| 整帧偏移 | 内容 |
|---|---|
| 0–3 | `55 AA 1A 02`，帧头、长度、数据帧标识 |
| 4 | 组号 `01`–`04`，对应通道 1–4 |
| 5 | 组内光源 `00`–`05`，依次为灭灯、670、770、810、850、950 nm |
| 6–9、10–13 | 先远端 4 cm，后近端 3 cm。各为大端 24 位有符号数，符号扩展到 4 字节 |
| 14 | 状态。全灭为 `00`，本组亮为 `01`，本组等待为 `02`。旧版 grouped 此字节恒为 `00` |
| 15–24 | 10 字节全零 |
| 25 | `sum(frame[2:25]) & 0xFF` |

桌面默认每档 50 帧。每组按 500 Hz 采样，每档约 0.1 秒。每帧同时给出远、近两个读数，按 `raw_primary` 计数和归档一次。单组每轮共 300 帧，约 0.6 秒。

双组共用 0.1 秒全灭时段，随后每个波长先亮通道 1，再亮通道 2，每组 0.1 秒。新固件全程交替回传两组，串口约 1000 帧/秒，每组 500 Hz。整轮约 **1.1 秒**，每组 550 帧（全灭 50、本组亮 250、等待 250），共 1100 个物理帧。默认 20 轮滑窗覆盖约 22 秒，收齐后每轮更新一次。

光源号和状态为 `00/00` 时才可扣暗，`00/02` 表示对侧亮灯。等待帧保留在原始归档、连续波形、因果滤波和频谱里，不参与扣暗、档均值或新周期判定。`dual_raw_view` 默认显示所选组最近 2500 帧（新固件 5 秒），支持打开双探测器 `.srsraw` 归档和含 `rxhex` 的时序 JSON。

在 `dual_raw_view` 的“显示”行勾选“每 10 帧平均”，左侧就会按档内帧号画出不重叠的均值台阶。500 Hz 下每组 20 ms，每档 50 帧显示 5 组。全灭、等待、各波长分别计数，换档时不足 10 帧的尾数留空。若同时启用因果滤波，先连续滤波再平均。右侧频谱仍使用分组前的逐帧数据。该选项默认关闭，仅用于显示，不跳过切换段，也不做扣暗或 MAD 筛选。

标定采集和在线 SRS 按当前设置检查每档完整性，实收帧数过多或不足都丢弃该档。500 Hz 下，默认 50 帧跳过前 10 帧，用后 40 帧分成 4 组。配置为 100 帧时跳过前 40 帧，用后 60 帧分成 6 组。每组取 10 帧均值，按 MAD 剔除异常组后平均。全灭和亮档采用相同处理。

桌面 `online` 默认使用**实验模式**。在档内 MAD 之前检查取样段的每个组均值。反演波长或相邻全灭档的任一探测器有一组均值达到 ADC 正负量程端点，就排除整轮。两轮共用的全灭档超限会同时排除这两轮。其余扣暗、联合 MAD 和 TOI 有效性检查保持不变。

原始削顶率按当前窗口两端反演波长和全灭档的取样段统计，共用全灭只计一次。若最终保留的周期有原始削顶，TOI 会标红，历史曲线用红点标记。实验模式也会用通过原有有效性检查的试算点建立基线，显示吸收系数和 THI，计算 ΔHbO、ΔHbR、ΔtHb、ΔTHI、ΔTOI 和 AUC。默认收满 20 个合格的反演结果后才会显示相对量。低于参考 TOI 的 80% 时才累计 AUC。

平均无法恢复削顶损失的幅值。使用了削顶数据的基线和 AUC 会保留警告，相关数值仅供实验，不可当作有效血氧读数。信号恢复后可用“抓取当前”重建基线。重抓不会自动改变 AUC 的历史或参考值。如需重新累计，等新基线建立后再复位 AUC。

用 `--strict-clipping` 恢复严格模式，取样段任一原始样本削顶就剔除整轮。标定采集、离线标定和独立解码器仍使用严格判据。在线原始归档保留逐帧数据，头部 `clip_policy` 记录 `group_mean` 或 `raw`，`include_clipped_in_derived` 记录是否允许削顶试算值参与派生量计算。

建议选 10 的倍数。其他档长也从档尾取完整的 10 帧组，零头留在开头。80 帧及以上保留至少 40 帧切换保护。50～79 帧保留最后 4 组。少于 50 帧时尽量跳过首组并至少保留一组，少于 4 组直接平均。10 帧档使用全部 10 帧，无法避开切换段。Excel 按次保存档长和处理方式，离线标定请分开使用不同档长的数据。

在线串口归档在头部用 `slot_frames_by_channel` 和 `burst_method_by_channel` 记录各通道配置，保留 `slot_frames` 和 `burst_method` 表示最近一次下发的通道。回放旧归档时仍按原来的单值字段读取。

新归档记录每组采样率 `sample_rate_hz`。缺少该字段的双探测器 `.srsraw` 归档按原 250 Hz 回放。历史归档按头部的 `wire_format` 回放。合并档码的旧双探测器归档使用 `paired`，缺少该字段时沿用 `legacy`。直接解码新串口数据请用 `FrameStream(wire_format=DEFAULT_WIRE_FORMAT)` 或 `parse_grouped_frame()`。在 `software/` 下运行 `python -m srs_cal.selftest` 可离线验证协议。

## 按硬件和任务找代码

| 用途 | 入口 | 协议和参数 |
|---|---|---|
| 桌面 SRS 采集与在线计算 | [acquire.py](software/srs_cal/acquire.py) · [online.py](software/srs_cal/online.py) | [srs_cal/protocol.py](software/srs_cal/protocol.py) · 460800 波特率，远近端同帧，五波长采集，默认 770 / 810 / 850 nm 反演 |
| 安卓端本地 SRS 解码 | [接入说明](software/android/README_安卓接入.md) · [decoder.py](software/srs_cal/decoder.py) | 共用 SRS 协议和 [通道处理](software/srs_cal/chpipe.py)，当前内置 [670 / 770 nm 标定常数](software/srs_cal/calibration_const.py) |
| 旧设备 MBLL 相对量计算 | [fnirs_pipeline/mbll.py](software/fnirs_pipeline/mbll.py) · [软件验证报告](docs/历史资料/软件验证报告.md) | 供旧设备处理流程调用。当前桌面 Online 的 ΔHbO、ΔHbR 由 SRS 反演结果减去各路基线得到。 |
| 旧设备，安卓 TCP 转发至 PC | [fNIRS_processing.py](software/fNIRS_processing.py) · [处理流程](software/fNIRS_processing_pipeline.md) | [protocol.py](software/protocol.py) 和 [config.py](software/config.py) · 3 cm / 1 cm，每帧一个探测器 |

两套设备都使用 26 字节帧，波长码和 ADC 字段不同。当前样机采用灭灯加五个波长，档内采样率 500 Hz。每档 50 帧时单组每轮约 0.6 秒，双组每轮约 1.1 秒。每档 100 帧时分别约 1.2 秒和 2.2 秒。

## 标定与文件位置

- **原始记录**在 `software/srs_cal/原始归档/`，采集表在 [标定采集](software/srs_cal/标定采集/)。[离线标定](software/srs_cal/calibrate_srs.py) 读取 `--data` 指定目录直接包含的 `标定采集_*.xlsx`。默认通道 1，波长 770、810、850 nm。

在 `software` 目录下复核 12 月 15 日的通道 1 记录，可运行以下命令。

```powershell
python -m srs_cal.calibrate_srs --data "srs_cal/标定采集/20261215" --channel 1 --wl 770,810,850 --exclude C2 --emit-cal
```

- `--include A2,A3,A4,B3` 可限定体模。每次运行仅标定一个通道。指定波长需升序、至少两个，950 nm 仅用于工程对照。每次采集按末尾最多 `--window 20` 个完整轮聚合，同一块内各次采集等权，体模之间等权。
- 新采集表保留接收时刻、周期号和削顶数。离线使用档均值 adc_raw，复用在线严格模式的相邻全灭插值、完整轮配对、取样段削顶排除及联合 MAD。默认采集 210 个亮档均值以覆盖 20 轮及末端全灭。旧单组六档表按名义时刻近似，无法恢复档内 100 帧。无通道号的旧表只用 `--legacy` 对照。
- `--emit-cal` 自动在标定参数目录按通道、波长、时间生成 JSON 与同名 Markdown 报告，也可显式指定输出文件。省略该选项仅打印报告，`--report 文件.md` 可单独保存，`--fig` 另存验证图。留一 μa 相对误差衡量体模反演，不能作为血氧准确度。
- 在线加载用 `python -m srs_cal.online --cal "通道1.json" --cal "通道2.json" --no-autostart`。可仅传一份，同窗口各通道需选择相同的波长组合。新文件按通道分配，其他通道按 G=0 提示未标定。单独使用无通道字段的历史 JSON 时，保留原有共享标定和跨通道警告。
- **桌面在线**在未指定 `--cal` 时，CH1、CH2 均对 770、810、850 nm 做一次 4 cm 相对 3 cm 的 **2.136 倍硬件增益补偿**。指定参数文件会替换默认补偿，`--cal none` 使用 G=0。生成 JSON 不会改变启动配置或安卓内置常数。当前 k、b 未做绝对值定标，TOI 仅供工程趋势验证。见 [A3、B3 回放](docs/SRS硬件增益与体模交叉验证.md)。
- **共享计算**在 [fnirs_pipeline](software/fnirs_pipeline/)，包括 [SRS 反演](software/fnirs_pipeline/srs.py) 和 [消光系数表](software/fnirs_pipeline/tables/)。[tools](software/tools/) 包含独立验证、常数生成与 [安卓打包脚本](software/tools/build_android_bundle.py)。`software/dist/` 是本机交付副本，版本可能与源码不同。

<details>
<summary>旧设备的 Android TCP 协议、启动命令、CSV 输出与历史脚本</summary>

软件接收 `S1_D1`（长距 3.0 cm）与 `S1_D2`（短距 1.0 cm）两个接收源、五个光源波长（850 / 810 / 770 / 730 / 700 nm）的光强数据，完成采集、配对、短距回归校正（SSR）、广义 MBLL 与 rSO₂ 估算，输出 **HbO / HbR / Cyt** 三色团浓度变化以及 **rSO₂**。

> 数据链路：安卓 App 独占 UART 启停，把设备串口字节经 **TCP/JSON** 转发给 PC 解码端（PC 作为 TCP Server 被动接收）。PC 端在采集中并行做在线分析并把结果回传安卓绘图，采集结束后再做一次离线终算落盘。

<a id="当前协议摘要"></a>

## TCP 转发设备的协议摘要

- **波特率**：`115200`
- **帧头**：`0x55 0xAA`
- **固定帧长**：`0x1A`（26 字节）
- **帧类型**：
  - `0x01`：指令帧（上位机 -> 下位机）
  - `0x02`：数据帧（下位机 -> 上位机）
  - `0x03`：应答帧（双向 ACK）
- **payload**：`21B`
- **校验**：从长度字节到 payload 末尾的累加和低字节
- **当前固件不回 ACK**：`protocol.send_frame_with_ack` 暂时跳过 ACK 判断（由安卓侧控制 UART）

<a id="当前几何与算法假设"></a>

## TCP 转发设备的几何与算法假设

- **物理通道**：双接收源
  - `S1_D1`：源探距离默认 `3.0 cm`（长距，配置在 `software/config.py`）
  - `S1_D2`：源探距离默认 `1.0 cm`（短距，用于短距回归校正）
- **波长编码**（数据帧 payload byte0 = `Wavelength`）：
  - `0x00`：未点亮（OFF，配对前丢弃）
  - `0x01`：850nm
  - `0x02`：810nm
  - `0x03`：770nm
  - `0x04`：730nm
  - `0x05`：700nm
- **接收源编码**（数据帧 payload byte1 = `DetectorId`）：
  - `0x01`：`S1_D1`
  - `0x02`：`S1_D2`
- **采样值**：payload `byte2:6`，4 字节大端无符号
- **采集通道编码**（数据帧 payload byte6 = `ChannelId`，与接收源/波长正交）：
  - `0x01`：通道1
  - `0x02`：通道2
  - `0x00`/缺省：归入通道1
  - 每个采集通道内部各有完整的双接收源×五波长，反演链路在每个通道内各跑一套；回传安卓时用 `channel` 字段区分
- **反演**：分步广义 MBLL 先解 HbO/HbR，再从残差投影估 Cyt（oxCCO，UCL-NIR 差分消光系数）
- **rSO₂**：基于 30–60s 基线段假设（基线 HbT≈80μM、rSO₂≈65%）把 ΔHbO/ΔHbR 转成血氧饱和度
- **输出通道**：由 `config.OUTPUT_CHANNEL` 选择，可选 `S1_D1` / `S1_D2` / `S1_D1_ssr`，默认 `S1_D1_ssr`（短距回归校正后的长距通道）

## 快速开始

1. 安装依赖

```bash
cd software
pip install -r requirements.txt
```

2. 配置参数

编辑 `software/config.py`：

- `SERIAL_PORT`（仅旧串口脚本使用）
- `BAUD_RATE`
- `HOST_TCP_DEFAULT_PORT`（安卓 TCP 连接端口，默认 `9000`）
- `DETECTOR_CHANNELS` / `WAVELENGTH_CHANNELS`（几何与波长表）
- `OUTPUT_CHANNEL`（输出通道）

3. 启动 TCP 服务

```bash
cd software
# 启动 TCP 解码端，等待安卓连接；采集 + 在线回传 + 离线终算
python fNIRS_processing.py

# 同时在 PC 端镜像绘制发往安卓的曲线
python fNIRS_processing.py --live_plot

# 打印 TCP 收发日志
python fNIRS_processing.py --tcp_debug
```

## 输出文件

每次采集在 `software/result_table/<时间戳>/` 下生成一组文件。**采集通道相关的文件按通道各写一份**（后缀 `_ch1` / `_ch2`），原始数据合写一份并带 `ChannelId` 列：

- `all_groups.csv`
  - 原始采集数据（所有通道合写一份）
  - 列：`Time (s), ChannelId, DetectorId, Channel, Wavelength, Value`
- `interleaved_output_ch{n}.csv`
  - 该通道 2 接收源 × 5 波长配对后的光强宽表
  - 列：`Time (s), S1_D1_850, S1_D1_810, ..., S1_D2_700`
- `processed_output_ch{n}.csv`
  - 该通道广义 MBLL + SSR 输出（列前缀取自 `OUTPUT_CHANNEL`）
  - 列风格：`Time, S1_D1_ssr_hbo, S1_D1_ssr_hbr, S1_D1_ssr_cyt`
- `android_live_output_ch{n}.csv`
  - 该通道在线分析过程中实际回传安卓的曲线副本

> 只出现一个通道时就只生成该通道那一套文件（例如仅通道1 时只有 `*_ch1.csv`）。

## 主要文件

- `software/config.py`：串口/TCP 参数、几何与五波长表、消光系数、输出通道
- `software/protocol.py`：26B 协议组帧 / 拆帧 / 校验
- `software/fNIRS_processing.py`：主入口（解析参数后调用 `run_pipeline`）
- `software/fnirs_pipeline/`：采集 → 预处理 → 配对 → MBLL/SSR 的离线/在线管线
- `software/online_android/`：安卓 TCP 桥接、在线分析后台线程、rSO₂、回传与绘图

详细说明见 [处理链路](software/fNIRS_processing_pipeline.md) 和 [英文说明](software/README.md)。

## 历史 / 单通道脚本

下列脚本来自旧的单通道双波长（660/940）版本，部分仍走本地串口，主链路已不再使用，仅作参考或离线回放：
`adc_live.py`、`adc_animation.py`、`mBLL_animation.py`、`visualizer.py`（+ `index.html`）、`hbo_hbr_live.py`、`data_analysis.py`、`nirs_viewer.py`、`rso2_from_processed.py`。

</details>
