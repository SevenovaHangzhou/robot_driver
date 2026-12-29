---
id: control-20261229-01
area: chassis-control
title: 操作台支持底盘 Rolling 轨迹遥控
date: 2026-12-29
type: feature
trigger: ELECTRI-295；研华 V3.1.0-chassis-rolling 现场联调改动同步
commits: [feature/swerve-timeline-main]
env: native
risk: T0
writes: {reset: no, enable: no, motion: no, plc: no}
verified: PARTIAL
evidence: []
supersedes: []
related: [ELECTRI-295, chassis-control-20261218-01]
---

## 背景

底盘 Rolling P1 已由导航发送未来时间轴，但操作台原先只识别 `chassis_velocity`，无法在 Rolling 作用域下提供同一套网页遥控入口。本次把研华 V3.1.0-chassis-rolling 中已完成的操作台适配同步到 robot_driver，使网页根据运行栈能力声明选择速度或轨迹模式。

## 改动

- `integ_operator_web` 同时识别 `chassis_velocity`，或 `chassis_trajectory_command` + `chassis_trajectory_state`；速度模式行为保持不变。
- 新增 `TrajectoryTeleop` 和 `chassis_teleop` 规划库：按当前 Rolling 配置快照和 `ctrl_swerve` 规划/停车库生成短时轨迹，不在网页另设一套速度、舵轮或停车限值。
- Rolling 遥控按 0.2 s 周期续期，每次授权窗口为 0.6 s；松杆、断线、超时或退出时发送 `STOP`，不自动使能、不复位，不停止其他发布者发送的轨迹。
- 若已有其他轨迹发布者，网页拒绝起步；底盘自行停车或拒绝续期后，要求操作员松杆再尝试。
- 新增 C++/Python 轨迹遥控、能力切换、发布器和 ROS 回环测试。

## 验证

已验证：

- `tools/quality_gate.sh`：`208 passed, 11 skipped`；repository gate、`arch_check` 和 EtherCAT 关停策略通过。
- `ruff check`：受影响 Python 文件通过。
- `integ_operator_web` 独立构建（使用已验证 RT-Control 安装前缀提供冻结依赖）：通过。
- 受影响用例：`test_chassis_teleop`、`test_chassis_connection`、`test_chassis_trajectory_teleop`、`test_command_publisher`，4/4 通过。
- 研华现场记录的增量构建、四档制品一致性和开发机仿真结果已写入版本工作空间日志；本记录不将其扩展为实机功能验收。

未验证：

- 未启动控制栈、未使能、未操作总线、未做实机运动。
- 本地全包构建因开发机缺少 `/usr/local/etherlab` 的 `ETHERCAT_LIB` 被 `ethercat_interface` 阻塞；不是该提交的受影响包编译错误。
- 完整 `integ_operator_web` 测试中 4 个既有碰撞测试因本机未安装可选 `mujoco` 失败；不影响本次 4 个受影响用例结果。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 运行栈声明 `chassis_velocity` 时，网页保持原速度遥控；声明 `chassis_trajectory_command` 与 `chassis_trajectory_state` 时，网页切换到 Rolling 轨迹遥控。
- F2: Rolling 网页遥控使用 0.6 s 有效窗口、0.2 s 续期周期；续期中断由底盘按既有停车保护收敛，网页退出不自动失能。
- F3: 网页轨迹限值、转舵约束和停车余量取运行时配置及 `ctrl_swerve` 规划库，不建立第二套底盘限制。

## 遗留

- 需要在目标机按现场授权完成同版网页启动、失能状态下的生命周期检查和低速实机验证。
- 导航、网页和电控必须继续使用同一接口 SHA 与同一档位配置，不能让网页遥控和导航同时成为轨迹发布者。
