---
id: hw-config-20261204-01
area: hw-config
title: 研华整机正式版：底盘 align_first（释放 1°）、开启 1 kHz 记录器、整机不再启动已拆 IMU
date: 2026-12-04
type: decision
trigger: ELECTRI-261；用户 2026-12-04 决定以 main 作为研华正式版（scripts/electrical_control_start.sh）
commits: [bugfix/advantech-release-config]
env: native
risk: T0
writes: { reset: no, enable: no, motion: no, plc: no }
verified: UNVERIFIED
evidence: []
supersedes: []
related: [control-20261202-01, peripheral-control-20261202-01]
---

## 背景

用 main fd35dad0 在研华生成的正式版制品与现场候选制品对比，除预期的模型与限值外还差三项：main 底盘默认连续模式（#328），
现场与导航启动脚本使用 align_first；main 研华部署未开 Runtime-LOG 记录器；整机仍启动 2026-11-25 已拆的 LPMS IMU。

## 改动

- `ctrl_swerve/config/controller.draft.yaml`：`drive_mode` steer_while_driving → align_first，`align_first_release` 3° → 1°。
- `units/Alfa_V3-Advantech-01/deployment.yaml`：`runtime_log_recorder: {enabled: true, slots: 2000}`；`lpms_nav3` 只在 chassis_only 启动。
- 测试：`test_advantech_full.py` 新用例；`test_chassis.py` 诊断 PDO 用例改为在无记录器布局上对比。

## 验证

- `tools/quality_gate.sh`（WSL）：PASS；`integ_composer` 相关 37 项：PASS。
- 未验证：正式版实机启动（待用户停栈切换）。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 研华正式版底盘为 align_first，5° 进入、1° 释放。
- F2: 研华正式版开启 1 kHz 记录器（2000 slots）。
- F3: advantech_full 不启动 lpms_nav3。

## 遗留

连续模式切换需与导航同步后另行决定。
