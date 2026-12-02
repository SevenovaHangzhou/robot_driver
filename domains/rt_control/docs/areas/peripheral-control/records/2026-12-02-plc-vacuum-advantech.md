---
id: peripheral-control-20261202-02
area: peripheral-control
title: 研华 PLC 真空 IO：压力采集独立配置、右阀可关、手动停泵，整机启动 plc_io_modbus
date: 2026-12-02
type: fix
trigger: ELECTRI-257；研华现场 2026-11-27 起运行，12-02 用户临时校零
commits: [bugfix/plc-vacuum-field]
env: native
risk: T2
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence: []
supersedes: []
related: [peripheral-control-20261110-01]
---

## 背景

研华整机先接左侧吸具、压力传感器未全部确认时，main 的 `vacuum_system.configured` 把泵阀输出与两路压力
采集绑在一起，无法单独使用泵阀；右侧未接时也无法关闭右阀服务。现场候选改动已运行多日。

## 改动

- `periph_plc_io`：新增 `pressure_system.configured`（默认沿用 `vacuum_system.configured`），压力寄存器
  校验只在其为 true 时执行；未配置压力时停泵以 `RT_POSSIBLE_LOAD_HELD`「pressure feedback is not configured」拒绝；
  新增 `vacuum_system.right_valve_control_enabled`（默认 true），false 时不创建右阀服务；
  `reason == "manual"` 的停泵跳过「阀已释放」等待，仍校验线圈写入回读。
- `hwcfg_machines` 研华单元新增 `plc_io_advantech.yaml`：数字模块 192.168.1.12（DO8 泵、DO4/DO5 左/右阀），
  模拟模块 192.168.1.13（AI0 左、AI1 右）；压力换算：左 0 kPa 1903.2 / −101 kPa 5958.84，右 1876.8 / 5932.44（12-02 19:41 校零）。
- `deployment.yaml`：`advantech_full` 实机启动 `plc_io_modbus`；schema 允许 `periph_plc_io`。

## 验证

- `tools/quality_gate.sh`（WSL）：PASS；`integ_composer` 组合测试 20 项：PASS。
- `periph_plc_io` 节点测试（压力配置/右阀开关三种组合）：由 PR CI（full-ci）构建运行。
- 现场 T2（候选制品）：2026-12-02 整机启动后泵、双阀服务与左右压力话题均在；大气压下原始值 17:00 左 1558.8、右 1538.3，
  19:41 左 1903.2、右 1876.8（噪声 ±65～69 计数），传感器显示均为 0.1 kPa。
- 未验证：右侧量程（假设同左）；吸附状态下左右读数与传感器显示对比。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 压力采集与泵阀输出分别由 `pressure_system.configured` 与 `vacuum_system.configured` 控制。
- F2: 研华 PLC 映射：DO8 泵、DO4 左阀、DO5 右阀；AI0 左压力、AI1 右压力。
- F3: 研华压力换算为临时值：斜率来自左侧 12/01 两点（0.0、−52.0 kPa 显示），零点为 12/02 大气压实测；右侧斜率未实测。

## 遗留

- 模拟量零点漂移：跨天约 0.17 V（1.00 → 1.12 → 0.95 V），12-02 两个半小时内又漂 0.21 V（0.95 → 1.16 V），左右同向；
  疑为公共地/参考电位问题，计划换 4–20 mA 传感器后重新标定。
- 右侧两点标定；吸附中间点验证。
