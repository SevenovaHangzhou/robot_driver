---
id: chassis-control-20261218-02
area: chassis-control
title: 轨迹请求内相邻多项式接缝按物理量检查绝对偏差
date: 2026-12-18
type: fix
trigger: ELECTRI-295，用户 2026-12-18 确认段间容差
commits: [feature/swerve-timeline]
env: native
risk: T0
writes: {reset: no, enable: no, motion: no, plc: no}
verified: UNVERIFIED
evidence: []
supersedes: []
related: [ELECTRI-295, "robot_driver#431", chassis-control-20261218-01]
---

## 背景

[底盘 P1](https://linear.app/sevenova/issue/ELECTRI-295) 的 50 ms 分段离线重建中，92.38 s 和 94.63 s 两处舵加速度差值约为 4.34×10⁻¹⁴ 和 1.07×10⁻¹³ rad/s²，原机器精度判据拒绝了 30 个重叠窗口。关联 [#431](https://github.com/SevenovaHangzhou/robot_driver/issues/431)。

## 改动

同一请求的段间比较从 128 倍双精度机器精度乘量级改为逐分量绝对容差。舵角、舵速、带符号轮面速度、车体线速度和角速度采用 1e-4，舵加速度、车体线加速度和角加速度采用 1e-3，均用对应 SI 单位，包含边界。逐轮比较可发现平移与旋转偏差叠加造成的单轮跳变。导航预测库同步更新。不同请求之间的交接、单段分支与段首声明一致性、跟踪和制动限值均保持原判据。

## 验证

`tools/run_scoped_tests.sh --base HEAD` 本机 ROS Humble 通过，底盘 240 项、轮速观测 12 项、启动集成 33 项。导航独立编译运行执行网关测试 8 项通过。两端离线复验同一批 CSV 重建窗口，50 ms 分组恢复 30 个窗口，100 ms 和 200 ms 分组结果不变。三组各 8250 个停车起点均通过采样检查。

本记录不授权使能或运动。

## 结论与冻结事实

无新增硬件事实。

## 遗留

实际导航原始分包与实机跨缝跟踪尚未验证。允许的段间偏差不构成连续时间导数保证。
