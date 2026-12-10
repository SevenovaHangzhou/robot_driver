---
id: control-20261207-01
area: control
title: 研华 15 轴 FJT 取消时沿已接受路径连续减速，复位后再使能不接回旧目标
date: 2026-12-07
type: fix
trigger: ELECTRI-265；研华 2026-12-07 取消 FollowJointTrajectory 时左 J6、右 J5 同周期报 0x8400
commits: [bugfix/fjt-cancel-15axis]
env: native
risk: T3
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence:
  - 研华候选 ~/Robot_sev/runtime/candidates/fjt-cancel-f7eb9d9-20261207（构建、目标机 JTC 测试、GenericSystem Mock）
  - 控制工作区 .runtime/advantech-fjt-cancel-20261207（cancel.csv、reenable.csv、target-test.log）
supersedes: []
related: [control-20261107-01]
---

## 背景

标准 JTC 取消 goal 时把参考切到“当前反馈保持”。双臂跟随中的位置指令因此跳回较早的反馈值，左 J6、右 J5
同周期报 0x8400（跟随误差）。J6 复位后再使能，又收到同一个旧目标。用户确认研华按 robot_interfaces@f7eb9d9
（双臂 + 升降 15 轴 FJT 契约 2.0.0）处理。

## 改动

- `deps.repos` / `src/interfaces`：robot_interfaces 锁定到 f7eb9d9（robot_interfaces #28，15 轴 FJT、逐轴准入限值）。
- `patches/ros2_controllers/0009-rt-path-brake-on-cancel.patch`：新参数 `bounded_path_cancel`。取消时不切到反馈保持，
  在 RT 中沿已接受的位置样条用公共时钟减速：路径速率按各段、各轴加速度上限求出的减速上限下降到 0，停在路径上；
  逐拍检查位置限位、有限值与状态容差，越界返回 ERROR。仅允许全关节、开环、位置接口、终点静止的有界样条。
  新取消/新目标与流式接管互斥。新增 15 轴取消与流式接管测试。
- `patches/ecat_icube/0015-invalidate-position-at-new-enable.patch`：驱动重新进入使能时作废上次的位置指令，
  首帧取实际位置，避免复位后接回旧目标。
- 研华双臂运动策略 `bounded_path_cancel: true`；控制器参数从模型注入 `joint_position_limits_lower/upper`；
  `arm_tolerances.schema.json` 允许该字段。
- `tools/bootstrap_native_dev.sh`、`docker/rt-control/Dockerfile`：应用并校验两份补丁。

## 验证

- 目标机（研华）JTC 测试 `bounded_cancel_15_position_axes_and_stream_takeover` 通过。
- 研华 T1 GenericSystem Mock：现场 15 轴参数下取消首拍连续、减速受限、停点保持，再使能首帧取实际位置
  （cancel.csv / reenable.csv）。
- 研华 T3：2026-12-07 21:34 起现场候选含本改动，之后各候选沿用，整机运行至今。
- 本分支：两份补丁在 main 锁定的上游版本上依次 `git apply` 通过（与 ELECTRI-266 的 0008 先后均可）；质量门通过。

未验证：现场有动力取消的逐项复核（0x8400 不再出现的统计）；2026-12-10 06:08:02 一次取消后约 0.55 s 出现 69 ms
RT 停顿，原因未定位，未证明与本改动有关或无关。
