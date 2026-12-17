---
id: chassis-control-20261217-01
area: chassis-control
title: 底盘已安装轨迹按等效弧长制动
date: 2026-12-17
type: feature
trigger: ELECTRI-295，用户 2026-12-16 至 17 日确认停车方案及候选参数
commits: [feature/swerve-timeline]
env: native
risk: T0
writes: {reset: no, enable: no, motion: no, plc: no}
verified: UNVERIFIED
evidence: []
supersedes: []
related: [ELECTRI-295, "robot_driver#431"]
---

## 背景

[底盘 P1](https://linear.app/sevenova/issue/ELECTRI-295) 的 [电控工作项](https://github.com/SevenovaHangzhou/robot_driver/issues/431) 要求使用已安装几何完成停车。原参考在加速时，单独降低播放倍率仍可能追随未来的加速目标。原地转舵期间的 STOP 还可能进入后续行驶段。

## 改动

`ctrl_swerve` 的轨迹执行器冻结活动映像并按 steady 时间执行 `begin_path_stop` 和 `sample_path_stop`。标量 S 曲线保留初始加速度，先消除正加速度，再减至零。用车体平移和最远轮心半径加权的旋转速度计算等效弧长，反求原多项式相位，沿用原舵角及有符号轮速分支。原地转舵单独减慢共同相位，停车终点限制在连续转舵段内。

候选 `trajectory.draft.yaml` 的制动减速度从 1.0 调到 1.5 m/s²，制动 jerk 从 2.0 调到 6.0 m/s³。普通 TRACK 和舵轮限值不变。配置快照未单列行走轮 jerk，两端在 STOP 中保守地将其限制到相同的制动 jerk 预算，配置时检查轮端能力覆盖该预算。八档制动候选逐个检查剩余几何及导数约束，无解时拒绝或走既有保护。保留既有请求包络和整段储备准入。

导航需同步使用相同的停车库、按终止相位预测停车位移并扫掠完整储备。两端一起构建、切换及回退。接口消息布局、本次涉及范围外的时间轴协议、常规速度入口、机械臂和现场配置未改。

## 验证

本机 ROS Humble，`tools/run_scoped_tests.sh --base HEAD` 和 `colcon test-result --verbose` 覆盖五包 584 项，零失败、零跳过。首次范围测试未加载本地接口动态库，加载该工作树的 `install/setup.bash` 后复验通过。涵盖加速中 STOP、恒速、纯旋转、曲线接缝、转舵边界、余量预检及迟到交接。导航单独编译 `test_execution_velocity_relay`，8 项通过。未运行整机。

本记录不授权使能或运动。

## 结论与冻结事实

无新增冻结硬件事实。

## 遗留

固定阶数值积分和有限次求逆仍需验证极端曲率及零速邻域的误差，离线测试不能代替连续域证明。交接余量预览沿用当前配置，目标机 1 kHz 最坏周期、实际制动距离和停稳反馈待验。完整发布前须对齐两端原有协调库源码版本。
