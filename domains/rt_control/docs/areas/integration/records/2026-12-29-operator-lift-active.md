---
id: integration-20261229-02
area: integration
title: 操作台恢复升降单次目标，两档使用相同米制限值
date: 2026-12-29
type: feature
trigger: ELECTRI-317，用户确认休闲和运动档的升降速度、加速度、加加速度
commits: [feature/operator-lift-active]
env: native
risk: T0
writes: {reset: no, enable: no, motion: no, plc: no}
verified: PARTIAL
evidence: [src/rt_control/integ_operator_web/test/test_mixed_joint_limits.py, src/rt_control/integ_operator_web/test/test_arm_page.py]
supersedes: [integration-20261228-01]
related: [ELECTRI-315, ELECTRI-317]
---

## 背景

此前两档没有米制限值，升降只读。此次替代原记录 F2 的只读策略，延续 F1 的保持判据。升降与双臂仍使用同一条 15 轴轨迹，不改变控制器、模型、底盘或 Rolling 停车策略。

## 改动

- `integ_operator_web/config/arm.yaml` 为两档分别补齐 0.1666 m/s、0.4 m/s²、0.8 m/s³。关节页恢复毫米滑块和数值框，显示升降限速。休闲和运动档的手臂角速度仍为 10°/s、30°/s。
- 共用路径按角轴组、直线轴的位移比例换算各自限值。只动升降时不套用角加速度。停车沿用同一组约束。
- 离线复现过巡航段平均速度和行程端点浮点尾差越限。规划时略留速度计算余量；运动终点、已到原终点的制动段使用精确目标。未放宽控制器检查、模型边界或插值误差预算。

同日用户确认预览实时可见，取消升降的单独声明（`prismatic_moves`）：未编辑的升降滑块跟随实测位置，发送仍须核对预览凭据。

## 验证

开发机 T0，包目录下 `python3 -m pytest -q test` 489 项、`node --test test/*.mjs` 26 项通过。使用仓库 15 轴模型和内存驱动回放 8,402 条整毫米目标轨迹，另测 120 条单动与混合轨迹及其中 600 次停车；核对纳秒时间戳、升降段均速、插值位置及加速度。Chromium 拦截 WebSocket，在 1440 和 390 px 下验证编辑、确认、取消、控制权变化和保持。未验证实机通信、负载运动或实际制动距离。

按 `tools/scoped_tests.py` 命中轨迹契约的全量范围，在隔离网络下按 CI 分组跑 `colcon test`，JTC 单独串行执行。54 包构建通过，`colcon test-result --verbose` 共 2,910 项，0 错误、0 失败、24 跳过（EtherCAT 相关包及模型包）。`tools/quality_gate.sh` 223 项通过。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 升降目标与新鲜实测偏差 ≤ 0.1 mm（含边界）时，整段保持发送起点，速度与加速度为零。只有保持时不发轨迹。
- F2: 两档升降限值均为 166.6 mm/s、400 mm/s²、800 mm/s³，仍受模型速度和行程限位约束。自定义档位未提供米制限值时只允许保持。
- F3: 主动升降与手臂同样预览、发送，不需单独声明。未编辑的升降滑块跟随实测；发送前若反馈导致保持与移动互换，预览凭据失效并要求重新预览。

## 遗留

现场安装、加载及分级验证单独记录。操作员不能把休闲档视为升降低速档。
