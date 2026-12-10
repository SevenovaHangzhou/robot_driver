---
id: peripheral-control-20261210-02
area: peripheral-control
title: 研华电池 Key 断电服务：单块关断、锁存到人工确认更换
date: 2026-12-10
type: feature
trigger: ELECTRI-273（承接 ELECTRI-270）；用户 2026-12-09
commits: [feature/battery-key-power-off]
env: native
risk: T2
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence:
  - 研华候选 rolling15-queue65536-20261209 起部署：4 个服务在线，/plc_io_modbus/battery/power_off_state 两侧 false
supersedes: []
related: [peripheral-control-20261209-01]
---

## 事实（用户 2026-12-09）

DO2 右电池 Key、DO1 左（排除法）；500 ms 脉冲每次切换一次电池开关；新电池插入后经理想二极管与预充自动上电，
软件只负责关断。用户决定不做 BMS 校验。

## 行为

`periph_plc_io` 新增参数 `battery_keys.{enabled,left.do_address,right.do_address,pulse_ms,latch_file}`（默认关闭）
与服务：

- `~/battery/<side>/power_off`：脉冲关断该侧。拒绝条件：本侧已锁存（已断开待更换）；另一侧已锁存（不能两块都断）。
  锁存先写入 `latch_file` 再脉冲，进程崩溃也不会丢失；脉冲后释放线圈并读回，最多重试 5 次。
- `~/battery/<side>/replaced`：人工确认已换上新电池，解除锁存；不发脉冲。锁存从不自动解除。
- `~/battery/power_off_state`（transient_local）：两侧锁存状态。
- 启动时若线圈卡在 ON，先释放并读回确认。

研华单元：左 DO1、右 DO2、500 ms，锁存文件 `~/Robot_sev/runtime/state/battery_key_latch.json`。

## 验证

- 已做：节点测试（新进程、已锁存左侧、启动时右线圈卡住三种场景）；组合测试断言参数；研华部署后服务在线、状态发布。
- 未做：经服务或网页实际断电一块并换电（操作员执行）；DO1 左侧映射未经脉冲确认。
