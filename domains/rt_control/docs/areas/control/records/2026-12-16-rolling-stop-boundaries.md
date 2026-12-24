---
id: control-20261216-01
area: control
title: Rolling 非末批停车过程极值与预约超时
date: 2026-12-16
type: fix
trigger: SEV-72，PR 395 离线评审两个 P0 场景
commits: [feature/rolling-pr-three-step]
env: native
risk: T0
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence: []
supersedes: []
related: [control-20261210-03, control-20261215-01]
---

## 背景

主干 b4e25785 与 PR 57f27e25 用相同内存关节夹具均可复现下述两例。
测试只让第一轴按 6 rad/s² 加速，160 ms 到 0.0768 rad 和 0.96 rad/s，
非末批不续发。合成速度上限 1 rad/s，jerk 250 rad/s³，周期 1 ms，
低水位 2 ms，超时 200 ms。数值用于复现，不是硬件定值。

## 改动

- 非末批每拍按原分组求出下一指令的停车曲线，预测和开始制动共用检查。
  除终点外检查加速度过零时的速度峰值和反向前速度过零时的位置极值。
  若下一点不可行则从上一已输出指令制动。位置守卫沿用 STOP_POSITION_GUARD；
  速度守卫在执行核心记为 kVelocityGuard，公共状态沿用 STOP_INTERNAL。
  不复用位置码，不增加公共枚举，也不恢复整批未来停车证明。
- 最新接受时刻到当前的单调时间差严格大于超时才过期；仍包含预约等待。
  接收快照只更新轨迹和游标；首次推进前保持静止指令，不使用首段尚未执行的加速度。
  已推进过的轨迹即使速度瞬时为零也保留当前加速度。末批仍不受更新超时限制。
- 非末批先检查低水位，再采样。剩余时间不足一个周期时按缓冲耗尽停车。

## 验证

- 新增的两个执行器回归在原版本均失败。提前 10 ms 时原实现在第 159 ms
  开始刹停，第 171 ms 更新失败；修复后第 155 ms 开始刹停，峰值
  0.996 rad/s，第 359 ms 零速保持。提前 300 ms 时原最终偏移
  0.002373880518 rad；修复后第一个运行周期即超时保持，位移为零。
- 逐拍测试 199/200/201/300 ms × 有无起播前续批 × 末批/非末批。
  另覆盖反向、非对称限速、两臂同步和升降独立制动、亚周期位置/速度极值、
  低水位、运动中零速度、非零保持位置重启及 RT 路径零分配。
- 原生 ROS 2 Humble：colcon build、colcon test、colcon test-result --verbose
  覆盖 ctrl_rolling_trajectory 和 integ_bringup，汇总 195 项、0 失败和跳过。
  纯核心 93 项属于重叠统计。arch_check.py compose --against origin/main：31 个选择不变。
- 未执行真实传输、实机、工控机最坏时序、整机及动力学复测。

本记录不授权使能或运动。

## 结论与冻结事实

无新增冻结事实。上述两例在原主干同条件复现，不能归因为抽出执行器造成的回归。

## 遗留

速度守卫专用公共状态码需另行协调。单批 65 点、配置容量 64 时，
主干返回 HORIZON_EXCEEDED，PR 返回 INVALID_BATCH；两者均保留已接受轨迹。
本次仅记录，待双方确认返回码。
