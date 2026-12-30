---
id: chassis-control-20261229-02
area: chassis-control
title: 底盘 Rolling 即将停稳时不再误报故障
date: 2026-12-29
type: fix
trigger: ELECTRI-295，研华 2026-12-27 14:31、2026-12-29 21:14 两次停稳前整机失能
commits: [feature/chassis-rolling]
env: native
risk: T0
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence: []
supersedes: []
related: [ELECTRI-295]
---

## 背景

轨迹末端速度接近零时，沿路径停车按剩余距离反求相位。原收敛判据只与区段长度成比例，低于速度多项式的浮点舍入误差，迭代不收敛被当成故障，整机随之失能。

## 改动

`ctrl_swerve/src/path_stop.cpp`：收敛判据在 `1e-12 × 区段长度` 之外，计入由速度多项式系数算出的舍入误差。停车限值和真实故障的处理不变。

## 验证

已验证（T0）：新增回归 `PathStopNearRest.TrackEndInTheFinalMillimetresHoldsInsteadOfFaulting`，覆盖自转和直行、停稳前 10～60 ms 五个时刻、每个时刻 50 个相位偏移，均进入保持。

未验证：实机停车专项测试。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 停车相位反求的收敛判据须包含速度多项式的舍入误差，不能只按剩余距离缩放。
