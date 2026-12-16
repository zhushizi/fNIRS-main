# 项目文档

[返回项目入口](../README.md) · [变更记录](../.claude/变更记录/) · [验证图](验证图/) · [参考资料](参考资料/)

## 当前样机与 Online

| 要查的内容 | 文档 |
|---|---|
| 下一步改造、数据依据和验收用例 | [Online 第三轮](online优化计划_第三轮.md)（待实施） |
| 早期基线、AUC 与响应速度设计 | [第一轮](online优化计划.md) · [第二轮](online优化计划_第二轮.md) |
| 远近端同帧协议、切换保护与联合筛选 | [协议定义](../software/srs_cal/protocol.py) · [12 月 10 日记录](../.claude/变更记录/2026-12-10.md) · [12 月 15 日记录](../.claude/变更记录/2026-12-15.md) |
| SRS 与 MBLL 如何分工 | [双解码器架构](双解码器架构.md) · [多通道改造](多通道同时计算改造计划.md) · [SRS 技术路线](SRS路线.md) |
| 安卓本地解码 | [实际接入说明](../software/android/README_安卓接入.md) · [交付计划 v2](安卓解码器交付计划_v2.md) · [早期方案](安卓交付计划.md) |

历史方案中的波长、标定版本和窗口长度可能已变更。核对当前运行参数时，分别查看 [桌面入口](../software/srs_cal/online.py) 和 [安卓内置参数](../software/srs_cal/calibration_const.py)。

## 体模与参考资料

- [P3137034 厂家报告](参考资料/南京华伟医疗-追踪码P3137034.pdf) · [体模标定说明](SRS体模标定_P3137034.md) · [标定参数](../software/srs_cal/标定参数/)
- [分层体模规格](分层体模规格.md) · [厂家走访清单](体模厂家走访清单.md)
- [三波长脑组织氧监测系统论文](参考资料/基于近红外光谱的三波长脑组织氧监测系统的研制.pdf) · [BRS-100 说明书](参考资料/BRS-100无创脑血氧监护仪使用说明书V1.5.pdf) · [BestView](参考资料/BestView-JBP-2026.pdf)
- [近红外通信协议存档](参考资料/近红外通信协议.pdf) · [Final Report](参考资料/Final%20Report.pdf) · [Poster](参考资料/Poster.pdf)

## 安卓 TCP 桥接与既往验证

- [处理流程](../software/fNIRS_processing_pipeline.md) · [TCP 通信协议](../software/online_android/安卓上位机tcp通讯协议.md) · [佩戴质量检查清单](../software/skin_check_改造清单.md)
- [3 cm / 1 cm 硬件验证流程](硬件验证流程.md) · [离线软件验证报告](软件验证报告.md)
- [检验方法](检验方法.md)（[HTML](检验方法.html)） · [对标分析](对标分析.md)（[HTML](对标分析.html)）
