---
id: peripheral-control-20261209-02
area: peripheral-control
title: 研华整机外设：恢复 IMU、加右电池 BMS 与超声波，BMS 话题按总线分开，真空重新校零
date: 2026-12-09
type: commissioning
trigger: ELECTRI-271；用户 2026-12-09
commits: [feature/advantech-peripherals]
env: native
risk: T2
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence:
  - 研华候选 rolling15-queue65536-20261209（仅重编 hwcfg_machines/integ_composer 后离线组合 37 文件 PASS）
supersedes: []
related: [peripheral-control-20261202-02, ELECTRI-261]
---

## 背景

用户在研华整机重新装回 IMU，接入右电池 BMS 与经 RS485 转网口的超声波，并把真空传感器换回电压型。现场已在候选
`rolling15-queue65536-20261209` 先行修改，本记录把同样的配置带回仓库。

## 改动

- `deployment.yaml`：`lpms_nav3` 恢复 `advantech_full`（撤销 ELECTRI-261 的移除）；新增 `bms_can1`（periph_bms）与
  `ultrasonic`（periph_led_ultrasonic），均只在 `advantech_full` 实机启动。
- `integ_composer` 部署 schema：`optional_peripherals.package` 允许 `periph_led_ultrasonic`。
- `bms_can0.yaml`：主 BMS 发 `/rt/battery/left/*`，不存在的地址 2 发 `/rt/battery/can0_secondary/*`。
- 新增 `bms_can1.yaml`：can1 250 kbit/s，金凤凰 v1.1，主机 64、BMS 1/2；主 BMS 发 `/rt/battery/right/*`，地址 2 发
  `/rt/battery/can1_secondary/*`；不做放电控制。
- 新增 `ultrasonic_advantech.yaml`：网关 192.168.1.14:504，E08 RTU 1/6；驱动通道 N = 传感器 IDN（RTU 1 的 1–4 路、
  RTU 6 的 1–4 路），frame_ids 依次为 channel_2…channel_8、channel_1（用户告知安装：ID1→channel_2 … ID8→channel_1）。
- `plc_io_advantech.yaml`：真空零点 左 1903.2 → 1512.9、右 1876.8 → 1547.6；满量程按原斜率 4055.64 计数/−101 kPa
  改为 5568.54 / 5603.24。

## 验证

研华 T2（只读）：
- IMU：can3 被动监听 10 s，0x181/281/381/481 各 1000 帧，100.0 Hz，间隔 9.64–10.38 ms（std ≤ 0.13 ms），无 >15 ms 空档；
  0x701 心跳 1 Hz、状态 0x05；can3 ERROR-ACTIVE、无错误增长。
- BMS：两节点均使用默认话题时 `/rt/battery/left/state` 有 2 个发布者，交替出现 can1 实测数据（47.7 V、−3.7 A、14.9%）与
  can0 的 NaN，`/rt/battery/right/state` 恒为 NaN；用户确认 can0 左、can1 右。can0 当前无 BMS 通信（ERROR-PASSIVE，
  "No buffer space available"），原因未查。
- 真空：16:28 通大气（表头 0.1 kPa）`/plc/io_state` 15 s，左原始 1512.9（std 21），右 1547.6（std 26）；旧零点下换算
  +9.7 / +8.2 kPa。
- 离线组合 `advantech_full --real` 通过；`test_advantech_full.py` 9 项（含电池话题互不重复、IMU/超声波映射、真空零点）通过。

未验证：切换后 `/rt/imu/data` 速率；右电池数据在 right 话题；8 路超声波距离与 frame 对应；校零后通大气读数；左电池 BMS
（can0）通信。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 研华 LPMS-NAV3 已重新装回，can3 节点 1 四组 TPDO 稳定 100 Hz（2026-12-09），整机启动 `lpms_nav3`。
- F2: 研华左电池 BMS 在 can0、右电池 BMS 在 can1，均为 BMS 地址 1；契约话题按总线分为 left/right。
- F3: 研华超声波驱动通道 N 为传感器 IDN，安装位置 ID1–ID7 → ultrasonic_channel_2–8_link，ID8 → ultrasonic_channel_1_link。

## 遗留

- 电压型真空传感器零点仍在 ~1500 与 ~1900 之间漂移（约 0.4 V），有效下限 1300 余量仅约 210–250 计数；建议换 4–20 mA
  （右侧电流环 12-09 曾无输入，待查）并做两点标定。
- 左电池 can0 无通信；契约 R-OUT-04L/R 文字仍写 BMS 地址 1/2，研华两块均为地址 1、分属两条总线，待契约方更新描述。
