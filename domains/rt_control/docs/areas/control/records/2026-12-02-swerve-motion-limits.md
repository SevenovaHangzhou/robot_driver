---
id: control-20261202-01
area: control
title: 研华底盘运动限值：舵角 45 °/s、90 °/s²、jerk 200 °/s³，加速度下调，编码器监视窗 0.2 s
date: 2026-12-02
type: decision
trigger: ELECTRI-256；用户 2026-12-02（jerk 试验、17:50 wheel2 急刹后励磁故障）
commits: [feature/swerve-motion-limits]
env: native
risk: T4
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence:
  - 研华 Runtime-LOG 运行 20261202-054639（jerk 450 运动档）
  - 研华 Runtime-LOG 黑匣子 20261202-175010.879 drive_fault（wheel2 0x4000）
supersedes: []
related: []
---

## 背景

舵角 jerk 100 °/s³ 使 77° 摆角需约 2.9 s；用户现场试验 450 °/s³。17:50 运动档以约 1 m/s² 从 0.49 m/s 急刹，
wheel2 制动电流持续 32 A（峰值 35.5 A）约 0.36 s 后报励磁故障 0x7122，用户要求降低加速度。

## 改动

`ctrl_swerve/config/controller.draft.yaml`：
- `max_steering_jerk` 100 → 200 °/s³（12-02 试过 450，20:12 摆 90°、87 °/s 后 wheel2 报 0x7122，用户改为 200）；
- `max_steering_slew` 90 → 45 °/s，`max_steering_acceleration` 180 → 90 °/s²（`*_limit` 上限 90/180 不变）；
- `max_linear_acceleration` 1.0 → 0.5 m/s²；`max_wheel_acceleration` 2.0 → 1.0（导航 base_wheel_jtc 轮加速度限随之减半）；
- `max_rotation_acceleration` 1.5 → 1.0 rad/s²；
- 新增 `encoder_fault_window: 0.2`（代码默认 0.05 s）。
驱动模式保持 `steer_while_driving`（#328），现场 align_first 不入库。

## 验证

- `tools/quality_gate.sh`（WSL）：PASS；`integ_composer` `test_chassis`/`test_advantech_full` 19 项：PASS。
- 现场 T4（候选制品，非本分支构建，操作员网页驱动）：jerk 450 运动档运行 20261202-054639；
  加速度减半后的急刹电流尚未复测。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 研华底盘舵角 45 °/s、90 °/s²、jerk 200 °/s³，线加速度 0.5 m/s²，轮加速度 1.0 m/s²，原地旋转角加速度 1.0 rad/s²。
- F2: 编码器-电机舵角差需持续 0.2 s 才触发故障。

## 遗留

- 急刹电流复测；导航（NMPC/FollowMPPI）预测参数同步。
- 舵角 45 °/s 下原地摆角保持电流与励磁故障复测。
