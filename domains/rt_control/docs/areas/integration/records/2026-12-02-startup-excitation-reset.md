---
id: integration-20261202-01
area: integration
title: 行走轮励磁故障 0x7122 启动放行，栈启动后自动复位一次
date: 2026-12-02
type: decision
trigger: ELECTRI-254；用户 2026-12-02 选择「启动放行并自动复位」，推翻 2026-10-31 Kinco 报警不可复位规则中的 0x7122/行走轮部分
commits: [feature/wheel-excitation-auto-reset]
env: native
risk: T2
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence:
  - 研华 2026-12-02 20:12:59 wheel2 0x7122 后停栈，操作员 drives27_safe_disable.py --apply（CW 0 后 0x80），回读 ring 4 SW 0x1270、0x603F 0、0x2601 0
supersedes: []
related: [control-20261202-01]
---

## 背景

研华 wheel2/wheel3 反复报 0x2601 bit14（0x603F 0x7122，增量编码器电机的「电机励磁错误」），根因未定。
带故障的驱动启动预检拒绝启动，每次需断电。用户决定行走轮的 0x7122 启动放行并自动复位。

## 改动

- `hw_ethercat`：Kinco 轴新增 `startup_reset_codes`（schema），渲染为预检 `allowed_errors` 与 `auto_reset_errors`；
  预检对已声明码给出非阻塞发现并标 `auto_reset`。
- `integ_composer` 自检条目携带 `auto_reset`。
- `integ_bringup`：自检存在 `auto_reset` 条目时，控制器激活后启动 `scope_startup_reset`，调用一次公开
  `/rt/reset_fault`；仅在 enable_manager 未就绪（controller_inactive / operation_in_progress / device_offline）时
  每秒重试，最长 60 s；不使能、不影响 scope 生命周期，结果写日志 `STARTUP_FAULT_RESET`。
- `hwcfg_machines`：研华四个行走轮 `startup_reset_codes: ['0x7122']`；Kinco 故障表注释记录该例外。
- 运行中出现的 0x7122 仍按 `RT_DEVICE_FAULT` 处理：紧急停机，需人工复位。

## 验证

- `tools/quality_gate.sh`（WSL）：PASS。
- `hw_ethercat` `test_kinco_preflight` 10 项、`integ_bringup` `test_startup_reset` 3 项与启动选择/生命周期 18 项、
  `integ_composer` `test_chassis`/`test_self_check`/`test_advantech_full`/`test_head_force` 31 项：PASS。
- 现场 T2：CW 0x80 可清除 0x7122（见 evidence，操作员执行）。
- 未验证：本分支构建的启动自动复位实机流程。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 研华行走轮带 0x7122 可通过启动预检；控制器激活后自动调用一次 `/rt/reset_fault`。
- F2: Kinco FD 行走轮的 0x7122 可被 CiA402 故障复位（0x80）清除（2026-12-02 ring 4 实测一次）。
- F3: 运行中的 0x7122 不自动复位。

## 遗留

- 该复位同时清除其他已声明启动码（如 ZeroErr 0xA000），与人工复位行为一致。
- 0x7122 根因（编码器/动力线、摆角速度、轮载）仍待查。
