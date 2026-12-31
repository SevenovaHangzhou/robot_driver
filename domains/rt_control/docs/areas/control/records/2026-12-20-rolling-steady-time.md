---
id: chassis-control-20261220-01
area: chassis-control
title: 底盘 Rolling 固定 ROS/steady 时间锚点
date: 2026-12-20
type: feature
trigger: ELECTRI-295 / 用户 2026-12-20 需求
commits: [feature/swerve-timeline]
env: native
risk: T0
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence:
  - build/ctrl_swerve/test_results/ctrl_swerve/test_chassis_trajectory_executor.gtest.xml
  - build/ctrl_swerve/test_results/ctrl_swerve/test_chassis_trajectory_admission.gtest.xml
supersedes: []
related: [ELECTRI-295]
---

## 背景

底盘 Rolling 原先在每个控制周期用 ROS 时间重建 TRACK 相位，并比较 ROS 与 steady 的累计偏移。ROS 校时会改变已安装时间轴的执行相位，或触发已有轨迹停车。用户要求以首笔有效轨迹建立一次固定 ROS/steady 映射，之后由本机 steady 时间推进。

## 改动

- `ctrl_swerve` 首笔有效 REPLACE 在非实时准入侧配对保存 ROS 与 steady 锚点，并随候选映像提交。RT 安装成功后固定映射，后续替换复用同一映射。
- `ChassisTrajectoryExecutor::step()` 只接收 steady 时间。TRACK、交接、停车储备预览和时间轴推进统一使用固定锚点换算的计划坐标，STOPPING 继续使用 steady elapsed。
- 删除每拍 ROS/steady 偏移和漂移停车分支，保留同步配置确认、控制周期超限、反馈新鲜度、停车储备、包络监测和倒退 steady 保护。
- 新 REPLACE 同时检查 ROS 提前量和固定映射后的提前量。差异超过 `clock_jump_tolerance_s` 时拒绝当前编辑并保留原计划。STOP 不经过该检查。
- 导航执行网关用 `active_sequence` 对应的时间轴起点加 `phase_s` 重建当前执行点。停车预测、交接姿态采样和安装延迟判断不再用 `snapshot_time` 推算 RT 相位，ROS 时间戳仍用于反馈新鲜度与外部消息。
- 公共契约、接口生成视图和两端变更日志已同步说明新时间语义。消息布局没有变化，本地工作树仍需在公共接口变更固化后更新下游完整 SHA。

## 验证

已验证

- `ctrl_swerve` 的 12 个 CTest 全部通过。
- `test_chassis_trajectory_executor` 21 项通过，覆盖固定 steady 相位、STOP、倒退 steady、停车储备、包络和无分配路径。
- `test_chassis_trajectory_admission` 18 项通过，覆盖首批锚点、连续替换、容量、迟到、STOP、错版本和 ROS/steady 提前量不一致拒绝。
- P1 接口生成视图、契约门禁、错误码门禁、CHANGELOG 门禁和 78 项接口工具测试通过。
- 导航执行网关独立编译通过。导航轨迹网关 9 项现有 C++ 测试通过。

未验证

- `test_controller` 31 项和 `test_controller_manager` 1 项在隔离运行环境中通过。运行环境只加入当前 `ctrl_swerve`/infra、本次 P1 接口安装树和系统 ROS，避免工作树中旧接口库抢占 typesupport。
- 导航全包构建、Gazebo、连续 Rolling 回放、目标机实时周期和实机均未验证。
- 公共契约尚未推送，电控与导航尚未更新到包含本次契约语义说明的新接口 SHA。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 首笔有效 REPLACE 安装时固定 ROS/steady 锚点，后续同 epoch 时间轴替换不得重建该锚点。
- F2: RT TRACK 相位只由 steady 样本和已安装锚点推进，ROS 时间校正不会单独停车已有计划。
- F3: 新 REPLACE 的 ROS 提前量与锚点换算提前量不一致时拒绝当前编辑，原计划继续执行。
- F4: `snapshot_time` 是 ROS 反馈时间戳，不是导航重建 RT 执行相位的输入。导航使用 `active_sequence` 和 `phase_s` 定位当前执行点。

## 遗留

- 需要在接口仓库固化本次契约语义后，将完整 SHA 同步到电控和导航依赖锁，并在同一窗口重编所有消费者。
- 需要补充 ROS 校时、steady 时间注入、多个未来交接和 STOPPING 的导航回放，并完成目标机和现场分级验证。
