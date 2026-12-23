---
id: peripheral-control-20261222-01
area: peripheral-control
title: 双泵 AO 周期读取及写后确认
date: 2026-12-22
type: fix
trigger: ELECTRI-307
commits: [bugfix/vacuum-ao-feedback]
env: native
risk: T0
writes: {reset: no, enable: no, motion: no, plc: no}
verified: UNVERIFIED
evidence: []
supersedes: []
related: [peripheral-control-20261219-01]
---

## 背景

旧版仅在手动写入后立即回读，空闲时没有 AO 通信，网页长期显示上次命令的缓存。现场记录中 13 次调速有 9 次回读不符。此前 AO00 空载测试在约 300 ms 后读到对应设定，停止通信时观察到 5 V 回退。

## 改动

`periph_plc_io` 用独立互斥回调组串行管理调速连接。原泵阀、电池 Key 和传感器仍在默认互斥组。相邻寄存器一次 FC03 读取，不相邻时分别读取，未配置通道不访问。

手动服务仅写一次 FC06。收到回显后至少等待 300 ms，用下一个满足条件的周期读取验证，通常在 300–800 ms 内开始校验。等待时拒绝其他调速请求。回读不匹配时报告失败并保留有效实读值。通信异常时结果未知，恢复通信只读。停栈、启动和重连均不补写。模块断线设定保持原样。

## 验证

在隔离回环网络中运行 `colcon test`，以模拟 Modbus 设备验证读取、延迟生效、失败、恢复和其他 IO 并行反馈。结果见 PR。未做端子表测和带载验证。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 配置 AO 后每 500 ms 读取寄存器，独立于网页登录状态。`PlcIoState` 的调速值按量程由寄存器换算，通信失败、超量程、写入待确认或样本满 1 s 时对应有效位为假。
- F2: 校验成功仅表明寄存器匹配。断线保护由模块执行，驱动不主动写入回退值。

## 遗留

现场隔离后核实 AO00/AO01 量程、周期读取对通信超时的作用、停栈和恢复时两路端子电压。AO00 先前的单路试验不足以证明 AO01 配置，也不能证明重连不会改变输出。
