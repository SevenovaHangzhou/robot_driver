---
id: chassis-control-20261218-01
area: chassis-control
title: 用实际制动曲线检查底盘轨迹停车余量
date: 2026-12-18
type: fix
trigger: ELECTRI-295，用户要求先消除停车误拒，保持现有制动能力
env: native
commits: [feature/swerve-timeline]
risk: T0
writes: {reset: no, enable: no, motion: no, plc: no}
verified: UNVERIFIED
evidence: []
supersedes: []
related: [ELECTRI-295, "robot_driver#431", chassis-control-20261217-01]
---

## 背景

[底盘 P1](https://linear.app/sevenova/issue/ELECTRI-295) 的轨迹执行器已使用标量制动，但组包与接收端仍按整个窗口的运动极值预留旧相位停车时长的一半。原地旋转、短转舵窗口及单轮换向时可能误拒。关联 [#431](https://github.com/SevenovaHangzhou/robot_driver/issues/431)。

## 改动

REPLACE 组包和两条轨迹准入路径共用截止相位的 `begin_path_stop`。既有交接、当前状态和预览检查继续生效。仅构造零跟踪时长、初速度为零的几何时允许保留起点导数，发布前仍要验证起点能否停车。段包络检查保留 TRACK、制动初态及转舵 jerk 余量约束。速度规划器内部生成过渡和转舵时仍会校验原相位模型的限制。

沿弯道停车时，快速上界无法确认的子区间按实际到达距离，分别取制动三阶段的有符号速度、加速度和 jerk 范围，复核车体和四轮的导数。截断的转舵段需在可用几何内降至零相位速率和加速度，或在原有静止边界保持。停车参数保持 1.5 m/s²、6.0 m/s³。接口布局、跟踪限值、接缝容差及故障处置不变。两端须同步重编和回退。

## 验证

- 本机 ROS Humble，`tools/run_scoped_tests.sh --base HEAD`，`colcon test-result --test-result-base build/<包名>`，ctrl_swerve 238 项、轮速观测 12 项、integ_bringup 33 项通过。覆盖截止点余量不足时拒绝、短转舵、单轮过零和零时长起步保护。导航单独编译运行 `test_execution_velocity_relay`，8 项通过。
- 离线用 100 Hz 八轴 CSV 重建三次样条，按 50/100/200 ms 分段，每窗口最多 16 段，首段为跟踪区。两端库独立编译后逐窗口和停车回放结果一致。100 ms 组原来 653/830 通过，现为 808/830，22 个窗口含普通跟踪超限。三组各 8250 个停车起点均可生成并按 1 ms 采样至静止。50 ms 组另有 30 个窗口未通过接缝连续性检查。

本记录不授权使能或运动。

## 结论与冻结事实

无新增冻结硬件事实。

## 遗留

回放不含原始导航分包和在线时序。仍需核对真实多项式、数值误差、目标机最坏控制周期、实机制动能力及两端原有 `coordinated_reference.cpp` 快照差异。
