---
id: peripheral-control-20261202-01
area: peripheral-control
title: BMS SocketCAN 过滤掩码去掉 CAN_ERR_FLAG，研华整机启动左电池 BMS
date: 2026-12-02
type: fix
trigger: ELECTRI-258；研华现场 2026-11-24 起运行同一改动
commits: [bugfix/bms-error-frame]
env: native
risk: T2
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence: []
supersedes: []
related: []
---

## 背景

Linux `af_can` 在过滤掩码含 `CAN_ERR_FLAG` 时把该过滤器登记为错误帧过滤器，BMS 应答数据帧因此收不到。
研华现场 2026-11-24 起去掉该位，左电池 BMS（can0）持续发布。

## 改动

- `periph_bms` `make_response_filter`：掩码 `CAN_EFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG`
  → `CAN_EFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG`；测试同步。
- `hwcfg_machines` 研华单元新增 `bms_can0.yaml`（can0 250 kbit/s，金凤凰 v1.1，主 1/从 2/主机 64，
  自动放电控制关闭），`deployment.yaml` 的 `optional_peripherals` 在 `advantech_full` 启动 `bms_node`。
- `unit_deployment.schema.json`：`optional_peripherals.package` 允许 `periph_bms`。

## 验证

- `tools/quality_gate.sh`（WSL）：PASS；`integ_composer` `test_advantech_full.py`/`test_chassis.py` 20 项：PASS。
- `periph_bms` C++ 测试由 PR CI（full-ci）构建运行。
- 现场 T2：研华 2026-11-24 起 BMS 话题持续发布（候选制品运行，非本分支构建）。
- 未验证：右电池（can1）。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: periph_bms 响应过滤器掩码不含 `CAN_ERR_FLAG`；错误帧不经该过滤器接收。
- F2: 研华 `advantech_full` 实机启动 `bms_can0`（can0），mock 不启动。

## 遗留

右电池 can1 未接入；BMS 卡槽接触问题待查。
