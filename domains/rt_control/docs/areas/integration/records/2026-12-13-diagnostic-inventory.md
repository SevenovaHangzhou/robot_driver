---
id: integration-20261213-02
area: integration
title: 同机操作台复用诊断服务查询
date: 2026-12-13
type: feature
trigger: ELECTRI-290 / robot_driver #420
commits: [feature/diagnostic-inventory]
env: native
risk: T0
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence: [src/rt_control/integ_diagnostics/test/test_node.py]
supersedes: []
related: []
---

## 背景

用户确认复用现有 `rt_diagnostics` 作为电控域统一的非实时诊断与状态汇聚节点。
控制器和硬件状态的常规查询由它统一发起；操作台无需再轮询相同的列表。

## 改动

域内 `/rt/control_inventory` 只传同机单调请求时间、诊断实例、作用域及精简的状态与身份。
每轮最多两个请求，一秒内未收齐不发；下一轮移除旧请求。不改变实时线程和公开接口。
整机就绪结论仍按各输入独立更新，不等待完整快照。操作方保留切换后的直接回读与静止确认。
先发布驱动及其接口包，再固定操作台兼容版本；回退时先回退操作台。

## 验证

本地构建 rt_control_interfaces，运行 `python3 -m pytest -q src/rt_control/integ_diagnostics/test`，
43 项通过。覆盖真实 ROS 服务对接、单边失联、过期回复和请求时间；未做实机验收。

本记录不授权使能或运动。
