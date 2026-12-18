---
id: hw-config-20261216-01
area: hw-config
title: 转向电机 SMC60S-0040 额定电流与额定扭矩字段互换修正
date: 2026-12-16
type: corrective
trigger: ELECTRI-298；用户 2026-12-16 确认两个字段写反
commits: [bugfix/steering-motor-rating]
env: native
risk: T0
writes: {reset: no, enable: no, motion: no, plc: no}
verified: UNVERIFIED
evidence: []
supersedes: []
related: [ELECTRI-298, "robot_driver#434", hw-config-20261014-01]
---

## 背景

转向器件文件把 400 W、3000 rpm 电机记为额定电流 1.27 A、额定扭矩 11.95 N·m。
400 W ÷ (3000 rpm × 2π/60) ≈ 1.27 N·m；Kinco FD 低压伺服手册（本地 V3-DOC-2026-014）
第 32 页 SMC60S-0040-30XXX 矩频曲线的额定扭矩也是 1.27 N·m。两个字段写反。

[ELECTRI-298](https://linear.app/sevenova/issue/ELECTRI-298) · [GitHub #434](https://github.com/SevenovaHangzhou/robot_driver/issues/434)

## 改动

`src/rt_control/hwcfg_machines/devices/kinco_smc60s_0040_fd124s.yaml`：

- `rated_current_a_as_printed`：1.27 → 11.95
- `rated_torque_nm_as_printed`：11.95 → 1.27
- `authorities.rated_ratings` 记录依据；`pending_facts` 增加铭牌复核额定电流。

无代码改动。两个字段没有代码或组合器消费者，运行配置不变。

## 验证

T0 静态：质量门禁与组合产物比对，命令和结果见 PR。未读取铭牌，未访问实机。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: SMC60S-0040-30QAK-5DSU 额定扭矩 1.27 N·m（手册第 32 页曲线，400 W/3000 rpm 一致）。

## 遗留

额定电流 11.95 A 仅由原记录互换得到，手册曲线不含电流值，待铭牌复核。
