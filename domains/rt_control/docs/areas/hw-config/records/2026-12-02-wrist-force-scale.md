---
id: hw-config-20261202-02
area: hw-config
title: 腕部力传感器 P140000100 换算 100000 → 10000 raw/N（按现场值，权威待定）
date: 2026-12-02
type: decision
trigger: ELECTRI-259；用户 2026-12-02 决定按现场 10000 提交
commits: [bugfix/wrist-force-scale]
env: native
risk: T2
writes: { reset: no, enable: no, motion: no, plc: no }
verified: UNVERIFIED
evidence: []
supersedes: []
related: []
---

## 背景

研华现场左右腕部力传感器使用 10000 raw/N（scale 0.0001）运行，仓库 profile 为 100000。两者谁是厂家权威值尚未确认；
用户 2026-12-02 决定先按现场值入库。

## 改动

`hw_ethercat/config/profiles/bluepoint_p140000100.yaml`：`force_raw_per_newton`、`torque_raw_per_newton_metre`
100000 → 10000（两处）；`calibration_valid` 等未验证标志不变。测试与 force-real/force-mock 金样同步（scale 1e-05 → 1e-04）。

## 验证

- `tools/quality_gate.sh`（WSL）：PASS；`hw_ethercat` `test_bluepoint_profile` 5 项、`integ_composer` `test_head_force` 9 项：PASS。
- 未验证：已知载荷/砝码校核；厂家文档确认。

本记录不授权使能或运动。

## 结论与冻结事实

无新增冻结事实（换算权威待定，本值为用户决定的现场值）。

## 遗留

厂家确认或砝码标定；确认后更新 `pending_facts` 与标定有效性。
