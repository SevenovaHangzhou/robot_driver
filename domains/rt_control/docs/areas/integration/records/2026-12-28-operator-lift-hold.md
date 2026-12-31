---
id: integration-20261228-01
area: integration
title: 操作台机械臂双档与升降轴微偏差保持
date: 2026-12-28
type: fix
trigger: ELECTRI-315，用户确认 0.1 mm 内保持、随包两档暂不开主动升降
commits: [bugfix/operator-lift-gears]
env: native
risk: T0
writes: {reset: no, enable: no, motion: no, plc: no}
verified: PARTIAL
evidence: [src/rt_control/integ_operator_web/test/test_mixed_joint_limits.py, src/rt_control/integ_operator_web/test/test_arm_page.py, src/rt_control/integ_operator_web/test/test_target_confirm.mjs]
supersedes: []
related: [ELECTRI-315, integration-20261224-01]
---

## 背景

15 轴请求包含升降。编辑机械臂后，原目标与新反馈的细小差异会被当作升降运动，因缺少米制限值而拒绝预览。后台提示又把拒绝统一显示为姿态无法核验。该路径已离线复现，未取得本次现场请求的原始审计记录。

## 改动

- 关节页用 `integ_operator_web/config/arm.yaml` 的休闲、运动档，删除其余 13 档。速度、加速度、加加速度分别保留 10/20/80 和 30/60/240（°/s、°/s²、°/s³）。未改变底盘策略、控制器参数或模型限位。
- 先验证请求目标，再以新鲜实测位置归一化保持轴；终点检查使用该次保持位置。复核绑定原始请求、保持轴集合、模型、档位与碰撞结果，不把保持轴的小幅反馈变化当作目标编辑。切模后重新规划，超差不能放行。
- 单次目标页显示两档和只读保持状态，预览失败展示实际原因。

## 验证

`integ_operator_web` 的 `python3 -m pytest -q test/test_mixed_joint_limits.py test/test_arm_console.py test/test_arm_page.py test/test_arm_modes.py` 通过 107 项；`node --test test/*.mjs` 通过 26 项。仓库 15 轴模型配合离线驱动回放两档 18 个组合；±0.1 mm 内整条轨迹不改变升降位置，±0.10001 mm 和 ±1 mm 被拒绝。无实机验证。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 0.1 mm（含边界）只用于操作台直线轴单次目标的保持判定，不是停稳或跟随误差容差。保持时整组轨迹仍包含该轴，位置取发送起点，速度与加速度为零。
- F2: 随包默认休闲，两个档位均无主动升降限速。超出保持容差时拒绝整组，不将角度限值解释为米制限值。

## 遗留

若以后开放主动升降，须另行确认各档米制参数并按现场门禁验证。本次未部署。
