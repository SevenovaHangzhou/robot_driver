---
id: peripheral-control-20261209-01
area: peripheral-control
title: 研华电池包 Key 的 PLC 输出：DO1 右、DO2 左，脉冲型，驱动不写
date: 2026-12-09
type: decision
trigger: ELECTRI-270；用户 2026-12-09
commits: [feature/advantech-battery-key-map]
env: none
risk: T0
writes: { reset: no, enable: no, motion: no, plc: no }
verified: UNVERIFIED
evidence: []
supersedes: []
related: [peripheral-control-20261202-02]
---

## 背景

用户告知研华 PLC 数字模块 192.168.1.12 上两路电池包 Key 的接线，后续需要在使能中单独断开一块电池供电以便换电。

## 改动

- `hwcfg_machines/units/Alfa_V3-Advantech-01/plc_io_advantech.yaml`：头部注释登记 DO1 右电池包 Key、DO2 左电池包 Key
  为保留地址。无参数与行为变化。

## 验证

- 源码审查：`periph_plc_io` 只对已配置的泵与两阀地址做单线圈读（0x01）与写（0x05），不批量写线圈，启动与退出不写其他
  输出，因此不触碰 DO1/DO2。
- 未验证：DO1/DO2 实际接线、脉冲时长、按一次的效果（开关切换或仅关断）。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 研华 PLC DO1 为右电池包 Key、DO2 为左电池包 Key，编号与 DO4/DO5/DO8 相同（do_address 1/2），脉冲型（用户 2026-12-09）。
- F2: 在换电功能评审通过前，任何软件不得写 DO1/DO2。

## 遗留

- 使能中单独断一块电池供电的换电功能：脉冲时长、互锁（另一块 BMS 在线且正常、同一时刻只断一块）、BMS 确认与入口权限待设计（ELECTRI-270）。
