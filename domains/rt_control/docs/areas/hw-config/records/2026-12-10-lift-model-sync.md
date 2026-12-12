---
id: hw-config-20261210-lift-sync
area: hw-config
title: 同步升降模型零位下移 20 mm
date: 2026-12-10
type: integration
trigger: ELECTRI-269；用户确认同步模型并使用 Rolling 全轴零余量
commits: [chore/sync-lift-model]
env: native
risk: T0
writes: {reset: no, enable: no, motion: no, plc: no}
verified: PARTIAL
evidence: ["robot_description#38", "robot_driver#396"]
supersedes: []
related: [ELECTRI-269]
---

模型副本同步至 robot_description#38 合并提交 fe395bfbd0abeba7070dd2760f551284428189ab。
updown 原点 z = 1.6429011602730945 m，行程仍为 [-1.033, 0.017] m；模型源锁、机型 manifest 与组合金样同步。
Rolling 沿用主线 15 轴 position_margins 全为 0，未经本次修改。

本次准备独立候选，不切换生产运行栈。新候选的实机生命周期和运动验证待操作员执行。
