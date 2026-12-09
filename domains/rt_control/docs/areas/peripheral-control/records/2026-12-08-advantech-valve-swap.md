---
id: peripheral-control-20261208-01
area: peripheral-control
title: 研华 PLC 左右真空阀 DO 地址更正：左阀 DO5、右阀 DO4
date: 2026-12-08
type: corrective
trigger: ELECTRI-267；用户 2026-12-08 现场发现左阀与右阀反了
commits: [bugfix/advantech-valve-swap]
env: native
risk: T0
writes: { reset: no, enable: no, motion: no, plc: no }
verified: UNVERIFIED
evidence: []
supersedes: []
related: [peripheral-control-20261202-02]
---

## 背景

peripheral-control-20261202-02#F2 记录研华 DO4 为左阀、DO5 为右阀。用户 2026-12-08 在研华现场操作时发现
左阀与右阀动作反了。

## 改动

- `hwcfg_machines/units/Alfa_V3-Advantech-01/plc_io_advantech.yaml`：左阀 DO4 → DO5，右阀 DO5 → DO4；
  泵 DO8、压力 AI0（左）/AI1（右）不变。
- `integ_composer/test/test_advantech_full.py`：期望映射改为 `(8, 5, 4)`。

研华现场已在候选 fjt-cancel-f7eb9d9-20261207 与 lifecycle-cache-f7eb9d9-20261208 中做同样对调（仅重编
`hwcfg_machines`），17:43 启动的整机栈使用新映射。

## 验证

- `integ_composer` 组合测试（见 PR）。
- 研华离线生成 `advantech_full --real`：与改前制品相比只有 `peripherals/plc_io_modbus.yaml` 的两个阀地址不同。
- 未验证：对调后网页开左阀时左侧动作（待操作员确认）。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 研华 PLC 阀映射更正为 DO5 左阀、DO4 右阀，更正 peripheral-control-20261202-02#F2 中的阀部分；
  泵 DO8 与 AI0 左、AI1 右压力不变。

## 遗留

- 操作员确认对调后左右阀动作方向；压力通道左右是否同样需要核对未提出。
