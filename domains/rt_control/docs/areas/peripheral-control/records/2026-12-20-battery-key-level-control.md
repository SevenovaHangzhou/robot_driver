---
id: peripheral-control-20261220-01
area: peripheral-control
title: 电池 Key 改为保持型电平控制
date: 2026-12-20
type: decision
trigger: 用户确认电池 Key 为电平输入，DO=1 停止放电，DO=0 允许放电，并确认替换脉冲裁决
commits: [feature/battery-key-level-control]
env: none
risk: T0
writes: {reset: no, enable: no, motion: no, plc: no}
verified: UNVERIFIED
evidence: []
related: [ELECTRI-270, ELECTRI-304]
---

现场确认电池 Key 输入采用保持型电平语义。DO=1 表示停止放电，DO=0 表示允许放电。该裁决替换 `peripheral-control-20261209-01` 中的 500 ms 脉冲切换语义，并删除 `pulse_ms` 配置与脉冲时序。

`periph_plc_io` 启动时读取持久锁存文件，并将 DO 同步到目标电平。`power_off` 持久锁存后保持 DO=1，`replaced` 清除锁存并保持 DO=0。同一时间仍禁止两块电池同时处于停止放电锁存状态。数字量通信故障时保持最后一次已确认的输出状态，不主动切换电平。未知锁存历史继续按保守状态处理，等待人工确认。

本记录只冻结软件语义，常开/常闭触点的物理安全方向和断线安全等级仍以现场电气图及调试结果为准。代码实现和离线测试待完成。
