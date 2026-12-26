---
id: control-20261226-01
area: control
title: 整机软件保护停 B 方案 T0 运动许可核心
date: 2026-12-26
type: feature
trigger: ELECTRI-314，用户确认软件保护停采用 B 方案（不断电、不失能、受控减速并保持使能）
commits: [feature/software-protective-stop]
env: native
risk: T0
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence: [src/rt_control/ctrl_enable_manager/test/test_protective_stop_core.cpp]
supersedes: []
related: [ELECTRI-314]
---

## 背景

当前已有 EmergencyStop 输入接收和各控制器局部停车能力，但它们不能直接组成 B 方案的整机软件保护停：普通失能会改变使能终态，JTC cancel brake 只由 Action cancel 触发，Rolling/Swerve/头部的停车与保持入口也没有统一的运动许可锁存。先交付不接硬件的 T0 核心，避免在未冻结执行器终态和停稳证据前宣称整机功能已完成。

## 改动

- 新增 `ctrl_enable_manager/protective_stop_core`，拥有保护停状态和运动许可代次，不直接写执行器或控制字。
- 状态为 `Normal → Stopping → Held`；任一运动组失败进入 `Unconfirmed`，内部 `Releasing` 期间仍拒绝运动。
- 首次请求保护停时递增 generation，重复请求幂等；所有登记组报告 `Held` 后才允许解除。
- 解除只递增新 generation 并回到 `Normal`，不自动使能、不恢复历史轨迹或窗口。
- 新增 T0 GTest，覆盖无组拒绝、代次失效、全组保持、失败不可解除、重复回报和并发请求。

## 验证

已验证：

- `colcon build --symlink-install --base-paths src /tmp/native313.CAVFDh/ws/src/vendor --packages-up-to ctrl_enable_manager --cmake-args -DBUILD_TESTING=ON`：11 个包构建通过。
- `source install/setup.bash && colcon test --packages-select ctrl_enable_manager --return-code-on-test-failure`：5 个 CTest 目标、144 个 GTest 用例通过；新增 `test_protective_stop_core` 5 项通过。
- `git diff --check`、clang-format 通过。

未验证：

- 尚未接入 ROS Service/Topic、enable_manager 生产状态机或运动控制器。
- 尚未验证受控减速、实际保持力矩、停稳证据、故障降级、真空/泵阀负载保持、现场时间/距离和任何 T1–T4 行为。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: T0 核心只拥有整机运动许可锁存；具体执行器由各运动组适配器负责受控停车并回报 `Held` 或 `Failed`。
- F2: 保护停第一次受理使当前 generation 失效；重复请求不重新规划、不生成新代次。
- F3: 未收到全部运动组 `Held` 证据时不能进入可解除的 `Held`；失败或未知证据进入 `Unconfirmed` 且不能解除。
- F4: 解除只回到 `Normal` 并生成新 generation，不自动使能、不恢复旧轨迹或旧窗口。

## 遗留

下一步需要冻结域内 ROS Service/状态 Topic、运动组清单、停止请求抢占入口、各组停稳证据和故障降级策略，再接入 `enable_manager`。JTC、Rolling、Swerve、头部和升降的执行器终态不能由本 T0 核心推断。
