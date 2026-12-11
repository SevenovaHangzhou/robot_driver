---
id: peripheral-control-20261211-bms-slot
area: peripheral-control
title: 换电时按 CAN 总线归属选择 BMS 地址 1/2
date: 2026-12-11
type: feature
trigger: ELECTRI-271；用户要求电池可交换，左右身份不绑定 CAN 地址
commits: [feature/bms-bus-address]
env: native
risk: T0
writes: {reset: no, enable: no, motion: no, plc: no}
verified: PARTIAL
evidence: ["robot_driver#400"]
supersedes: []
related: [peripheral-control-20261209-02]
---

现场只读确认 can1 电池以地址 2 应答，49.1 V、SOC 41.8%，而右电池话题此前固定取地址 1，导致网页显示离线。
用户要求换电时不修改电池地址，左右槽位由总线确定：can0 为左、can1 为右，单总线只有一块电池。

新增 `single_pack_per_bus`，默认 false。研华 can0/can1 设置 true，仍查询原来的地址 1、2。
唯一有新鲜有效 0x90 应答的地址发布到本总线配置的左右话题；`serial_number` 保留所选 CAN 地址，仅作地址标识。
两个地址都在 `frame_timeout_s` 内有应答则不择优，发布 present=false、NaN 和歧义 ERROR；都超时则 STALE。
完整测量仍沿用 status/MOS/fault 新鲜度门禁。换电后的旧地址最多等待 3 秒超时加一次发布周期（1 秒）。
不再发布 canN_secondary 话题；默认双包模式不变。单包选址模式禁止自动放电控制，不发送 MOS 命令。

验证：本机 Humble periph_bms 69 项通过；整机组合 7 项通过。新增测试覆盖地址 2→离线→地址 1、
双地址重叠/超时消歧、不完整状态不能掩盖第二地址、无效/未来帧、单槽位话题和禁止组合自动放电控制。
未验证：新制品实际换电；现场仅抓取旧驱动产生的应答，没有启停节点或更改总线。
