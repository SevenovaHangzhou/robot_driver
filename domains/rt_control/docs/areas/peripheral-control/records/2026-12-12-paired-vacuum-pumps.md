---
id: peripheral-control-20261212-01
area: peripheral-control
title: 研华双真空泵共用开关泵服务
date: 2026-12-12
type: behavior
trigger: ELECTRI-286 用户确认面板 DO10 和 DO11 分别对应地址 8 和 9
commits: [feature/paired-vacuum-pumps]
env: native
risk: T0
writes: {reset: no, enable: no, motion: no, plc: no}
verified: PARTIAL
---

研华原泵和新增泵由 `plc_io_advantech.yaml` 的 `vacuum_pump_relay` 定义。地址为 Modbus 零基地址。`second_do_address` 仅允许紧邻第一路线圈，并与两个阀和电池 Key 地址互斥。未配置第二路的台套保留单线圈模式。

Autonomy 和操作网页均调用 `/rt/vacuum/pump/set_enabled`。普通关泵仍需确认阀释放和压力条件。先用 FC01 读取两个位，未达到目标时用一条 FC15 仅写这两个位并核对回显和读回。两路不一致时泵状态无效；写入未确认时返回失败，不自动重试或反向操作。确认的是 PLC 线圈状态，吸附仍需看压力。

负责人确认：左泵地址 9，右泵地址 8。配置显式指明左侧后才提供域内 `/plc_io_modbus/pump/{left,right}/start`（Trigger）；只对所选线圈写 ON，核对两位，另一位必须不变。已开启时不重写。只有本进程确认的单泵运行允许两位不同，重启后来源不明的单路状态仍报无效。总泵状态在任一泵开启时为开，操作台仍能请求总关；普通关泵不绕过持箱保护。研华沿用现场压力采集关闭配置，普通停泵因压力未知会被拒绝，保留原人工停泵流程。

域内 `/plc_io_modbus/pump/state`（UInt8）位 0 左、位 1 右，255 无效。只表达线圈回读，不证明吸附。配套 [操作台 #33](https://github.com/SevenovaHangzhou/robot_operator_web/issues/33)。

本地 ROS 隔离域与模拟 Modbus TCP 验证：双泵总控、单侧启动、保持另一侧、重复启动、第二路未跟随时拒绝与状态无效。现场 PLC 的 FC15 支持、两泵同时启动的供电能力与接触器动作待核实。[任务](https://linear.app/sevenova/issue/ELECTRI-286) · [GitHub #415](https://github.com/SevenovaHangzhou/robot_driver/issues/415)。
