---
id: control-20261210-04
area: control
title: Rolling 修正量接口:q_cmd = q_ref + Δq
date: 2026-12-10
type: feature
trigger: ELECTRI-274；用户 2026-12-10 确认 PLAN PR-5,预留给力控 ELECTRI-250
commits: [feature/rolling-pr5-correction]
env: native
risk: T1
writes: {reset: no, enable: no, motion: no, plc: no}
verified: PARTIAL
evidence: []
supersedes: []
related: [control-20261210-03]
---
## 改动
- 新增公开接口 `setJointCorrection(Δq)`,当前默认全 0;Δq 来源留给力控 ELECTRI-250。
- 唯一命令写出点 `writeRtDesired()` 计算 `q_cmd = q_ref + Δq`;停车检查
  (`positionGuardAllows`) 和 `StopTrajectory::begin` 使用 `q_cmd`。
- 停车开始后冻结 Δq,`setJointCorrection` 不再改变已冻结值;激活/新会话清零并解冻。
- Δq=0 时所有既有输出逐位不变。
## 验证
- `ctrl_rolling_trajectory` 90/90:
  - Δq=0 的 88 项既有测试不变;
  - 注入常量 Δq,命令接口等于 q_ref+Δq;
  - 位置守卫在 q_ref+Δq 上判断越限;
  - 停车后再次注入 Δq 被冻结。
- `quality_gate.sh`、`arch_check`、`git diff --check` 通过。
- 未验证:真实力控写入 ELECTRI-250、Mock、实机。
## 结论与冻结事实
- F1: `q_cmd` 只有一个写出点;`desired_positions_` 同步为总命令。
- F2: 停车检查与停车起点都用 q_cmd;停车后 Δq 冻结。
- F3: 修正量接口当前无 ROS 主题,只有 RT 线程内的代码接口;接入力控时再定义传输层。
## 遗留
- ELECTRI-250 力控写入、Mock、实机。
