---
id: peripheral-control-20261218-01
area: peripheral-control
title: 真空 IO 故障和恢复保留发布样本
date: 2026-12-18
type: feature
trigger: ELECTRI-302，现场反馈新增模拟量模块与数字量模块地址冲突，操作台无法分辨故障来源
commits: [feature/plc-state-diagnostics]
env: native
risk: T0
writes: {reset: no, enable: no, motion: no, plc: no}
verified: PARTIAL
evidence: [src/rt_control/periph_plc_io/test/test_vacuum_node.py]
related: [ELECTRI-302]
---

`periph_plc_io` 将实际发布的 `/plc/io_state` 以单行 YAML 写入节点日志。真空已配置时，首次异常、有效位或错误变化记录 `fault` 和进程内最后有效样本的 ROS 时间，尚无有效样本为 `none`。恢复记录 `recovered`。相同故障持续期间不因时间戳或原始值变化重复输出快照。进程停止或订阅丢失需结合网页接收日志判读，驱动日志不证明订阅端收到数据。

保持消息布局和有效位判定。`error` 按 DI/DO、AI/AO、left pressure、right pressure 区分来源并保留原因。无效位对应的输出值可能是旧值，不能用来判断泵阀已关闭。现场地址变更独立处理。

本地 Humble 隔离回环和模拟 Modbus 服务通过 18 项真空及 6 项电池测试，包括功能码 1、4 返回异常 3，故障去重、恢复快照、压力越界和联锁回归。未部署或实机验证。
