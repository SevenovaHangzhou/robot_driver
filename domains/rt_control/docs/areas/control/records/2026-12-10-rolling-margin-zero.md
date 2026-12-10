---
id: control-20261210-05
area: control
title: 研华 Rolling 手臂位置余量 0.05 rad 改为 0
date: 2026-12-10
type: decision
trigger: ELECTRI-274；用户 2026-12-10：运控批次 seq=737 因 left_joint2 低于“硬限位 + 0.05 rad”0.00024 rad 被拒；用户确认模型关节限位与机械/驱动器限位之间已留空间，决定去掉余量
commits: [feature/rolling-pr4-local-stop]
env: native
risk: T1
writes: {reset: no, enable: no, motion: no, plc: no}
verified: PARTIAL
evidence: []
supersedes: []
related: [control-20261210-03]
---
## 决策
- `Alfa_V3_advantech_rolling_motion.yaml` 的 `position_margins` 由手臂 14 × 0.05 rad、升降 0
  改为全部 0。取代 `2026-11-05-rolling-slim.md` 中“位置余量 0.05 rad”的约定（仅研华 15 轴策略）。
## 理由
- 0.05 rad 是旧停车逻辑（接收时按整段极值粗估停车距离）的兜底。本地停车版本每拍按逐轴停车减速度与
  加加速度算出刹车点，命令位置不会越过模型限位，不再需要额外余量。
- Rolling 与 JTC 使用同一组模型限位后，JTC 能停到的任何位置都是合法的 Rolling 接管起点，
  不会因停在余量带内而拒批或截停。
- 模型限位与机械限位、驱动器软限位之间的空间由用户确认存在（2026-12-10），实际跟随超调落在该空间内。
## 验证
- `test_advantech_full` 断言改为 `[0.0] * 15`。
- 研华现场已按增量补丁写入 `runtime/generated/advantech_full-{real,mock}` 与候选目录
  （备份 `runtime/backups/rolling-margin0-20261210T033147`），电控栈重启后生效。
- 研华 T3：2026-12-10 现场按本配置运行 Rolling，用户确认测试通过。
## 影响
- 运控规划直接使用模型硬限位，无需再收 0.05 rad。
