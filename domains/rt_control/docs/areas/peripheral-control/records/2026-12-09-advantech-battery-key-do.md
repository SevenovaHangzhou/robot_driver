---
id: peripheral-control-20261209-01
area: peripheral-control
title: 研华电池包 Key 的 PLC 输出：DO2 右、DO1 左，脉冲切换，驱动不写
date: 2026-12-09
type: decision
trigger: ELECTRI-270；用户 2026-12-09
commits: [feature/advantech-battery-key-map]
env: native
risk: T2
writes: { reset: no, enable: no, motion: no, plc: yes }
verified: PARTIAL
evidence: []
supersedes: []
related: [peripheral-control-20261202-02]
---

## 背景

用户告知研华 PLC 数字模块 192.168.1.12 上两路电池包 Key 的接线（最初告知 DO1 右、DO2 左），后续需要在使能中单独断开
一块电池供电以便换电。2026-12-09 现场单次脉冲试验后更正为 DO2 右、DO1 左。

## 改动

- `hwcfg_machines/units/Alfa_V3-Advantech-01/plc_io_advantech.yaml`：头部注释登记 DO2 右电池包 Key、DO1 左电池包 Key
  为保留地址。无参数与行为变化。

## 验证

- 源码审查：`periph_plc_io` 只对已配置的泵与两阀地址做单线圈读（0x01）与写（0x05），不批量写线圈，启动与退出不写其他
  输出，因此不触碰 DO1/DO2。
- 现场 T2（用户操作，2026-12-09 约 16:15）：对 DO2 单次接通 500 ms 后松开（回读确认），车身右侧电池包关断；用户随后
  拔插右电池包，新插入后自动上电（理想二极管与预充回路，用户告知）。右电池 BMS 在 can1、左电池 BMS 在 can0（用户确认）。
- 未验证：DO1 未脉冲，左电池对应关系由排除法得出。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 研华 PLC DO2 为右电池包 Key（现场脉冲确认），DO1 为左电池包 Key（排除法，未脉冲），编号与 DO4/DO5/DO8 相同；
  每次 500 ms 脉冲切换一次电池开关，新电池插入后自动上电（用户 2026-12-09）。
- F2: 在换电功能评审通过前，任何软件不得写 DO1/DO2。

## 遗留

- 使能中单独断一块电池供电的换电功能：脉冲时长、互锁（另一块 BMS 在线且正常、同一时刻只断一块）、BMS 确认与入口权限待设计（ELECTRI-270）。
