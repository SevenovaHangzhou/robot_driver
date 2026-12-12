---
id: control-20261212-head-home
area: control
title: 研华 H2 每次使能时回到机械零位
date: 2026-12-12
type: behavior
trigger: ELECTRI-285，用户确认恢复区与停稳条件
commits: [feature/head-enable-homing]
env: native
risk: T4
verified: PARTIAL
evidence: [研华候选 head-enable-home-w2sw2R，用户现场反馈测试通过]
---
研华操作员使能会使 H2 向 0° 运动，H1 保持。恢复范围是 −35° 至 +20°（含端点），正常命令范围是 −30° 至 +15°。位置误差 ≤0.01 rad 且角速度绝对值 ≤0.03 rad/s 时交接。超时、驱动故障、反馈失效和失能均结束回零。重复使能不会重新触发。

研华候选包测试通过，用户反馈现场测试通过。逐项实机边界、断电标定复核及急停试验数据待补录。
