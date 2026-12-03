---
id: hw-config-20261202-01
area: hw-config
title: 研华整机现场配置入库：升降零点 −74112、使能保持 0.2 s、右臂 J3–J6 力矩传感器 CSP，Kinco Flash 参数记录
date: 2026-12-02
type: commissioning
trigger: ELECTRI-255；用户 2026-11-30 升降上限参考；2026-12-02 Kinco Flash 保存
commits: [bugfix/advantech-field-config]
env: native
risk: T2
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence:
  - 研华 ~/Robot_sev/runtime/evidence/lift-upper-reference-20261130.json
  - 研华 ~/Robot_sev/runtime/evidence/wheel-control-flash-bjb0zqan.jsonl
  - 研华 ~/Robot_sev/runtime/evidence/wheel-pdo-flash-7m4n_p4g.jsonl
  - 研华 ~/Robot_sev/runtime/evidence/wheel-pdo-flash-zzgzs5ly.jsonl
supersedes: []
related: [hw-config-20261122-05]
---

## 背景

研华整机现场长期运行的配置与 main 不一致；Kinco 底盘驱动参数已在 2026-12-02 由操作员写入 Flash，需要留档。

## 改动

- `units/Alfa_V3-Advantech-01/updown_zero.yaml`：`zero_counts` 8887150 → −74112（用户 2026-11-30 将升降置于机械上止点下
  2 cm，对应软件上限 +0.017 m，0x6064 稳定 148706..148708、众数 148707），限位不变。
- `policies/Alfa_V3_advantech_enable_policy.yaml`：`ready_hold_time` 0.05 → 0.2 s（转向编码器 ready 保持时间）。
- `advantech_dual_arm.yaml`：右臂 J3–J6 `csp_profile: zeroerr_cia402_csp_torque_sensor`（与其余关节一致）。
- 测试：`test_lift_csp.py` 零点与参考点同步。

无代码改动之外的设备写入记录（操作员执行，本分支不写设备）：

- 行走轮（环 2/4/6/8）Kvp 140、Kvi 0、Kvi/32 16、`0x60F9:08` 积分限制 262144 → 8192，`0x2FF0:01` 保存，断电后回读一致
  （2026-12-02 05:00 前后）。
- 底盘八轴诊断 TPDO（0x1A00+0x1A01，ELECTRI-248 布局）16:39 / 16:49 `0x2FF0:01` 保存；18:34 驱动断电重启后启动预检
  （PDO 布局检查）通过且未再写 PDO，推断映射已持久化，待用户确认该次确为断电。转向轮 Kvp 28、积分限制 262144 未改。

## 验证

- `tools/quality_gate.sh`（WSL）：PASS；`integ_composer` `test_lift_csp`/`test_advantech_full`/`test_chassis` 21 项：PASS。
- 现场 T2：上述配置在研华候选制品中运行（非本分支构建）。
- 未验证：升降下端与全行程；断电后电机编码器参考保持。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 研华升降 `zero_counts` = −74112（关节 0 为顶端；0x6064 148707 ↔ +0.017 m）。
- F2: 研华使能 `ready_hold_time` = 0.2 s。
- F3: 研华行走轮 Flash：Kvp 140、Kvi 0、Kvi/32 16、积分限制 8192。
- F4: 研华底盘八轴诊断 PDO 已执行 Flash 保存；断电保持为推断，待确认。

## 遗留

升降下端与全行程验证；Kinco PDO 断电保持的明确确认。
