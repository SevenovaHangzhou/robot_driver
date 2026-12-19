---
id: peripheral-control-20261219-01
area: peripheral-control
title: 研华双泵模拟量调速接入 AO00/AO01
date: 2026-12-19
type: feature
trigger: ELECTRI-304，用户确认 AO00 控制左泵、AO01 控制右泵，并由操作台手动实验
git: [feature/vacuum-speed-output]
env: native
risk: T0
writes: {reset: no, enable: no, motion: no, plc: no}
verified: UNVERIFIED
evidence: []
related: [ELECTRI-304]
---

`periph_plc_io` 在配置了 `analog_speed.module` 和两个输出寄存器时提供 `/rt/vacuum/left_pump/set_speed` 与 `/rt/vacuum/right_pump/set_speed`。请求电压按配置的 0–5 V 与 0–10000 原始范围换算，驱动使用 FC06 写入并用 FC03 回读确认。`PlcIoState` 记录左右调速回读有效位、电压和原始值。研华 `advantech_full` 配置将 AO00 映射左泵，将 AO01 映射右泵。

操作台在显式 `--vacuum-ros` 模式下通过 ROS 服务控制调速，采用原有 WebSocket、登录和控制权。调速入口只提供手动输入，不包含自动降速、定时恢复或实验参数策略。用户负责现场实验并决定后续参数。

本地模拟 Modbus 验证了两路转换、回读和越界拒绝。未部署、未连接泵、未进行实机写入或带载验证。
