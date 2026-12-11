---
id: chassis-control-20261211-01
area: control
title: 舵轮控制器激活减负：订阅在配置阶段建立，转向参数在非实时回调中预建
date: 2026-12-11
type: behavior
trigger: ELECTRI-276；研华 12-10/12-11 多次使能最后一拍 3–4 ms，升降与腕部力传感器 0x001A 同步错误
commits: [bugfix/swerve-activation-cost]
env: native
risk: T1
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence:
  - 研华 uprobe 计时 2026-12-11 21:58：使能切换 1.60 ms，其中 SwerveController::on_activate 1.29 ms
  - 研华 CPU6 ftrace 2026-12-11 15:24：控制线程在超时那一拍连续运行 2.13 ms，无抢占与中断
supersedes: []
related: [control-20261202-01, chassis-control-20261125-01]
---
## 事实
- F1：ROS 2 Humble 的 `on_activate`/`on_deactivate` 在 1 kHz 实时线程中执行；原实现每次激活新建 `/rt/base/cmd_vel`、`/rt/base/terminal_rotation_request`（及可选 IMU）订阅、读取转向参数并可能重建 ControlCore，停用时销毁订阅。
## 改动
- F2：订阅在 `on_configure` 建立、`on_cleanup` 销毁；激活和停用不再创建或销毁 DDS 实体。
- F3：激活时记录系统时钟；回调按 DDS 接收时间（`rmw_message_info.received_timestamp`）丢弃激活之前收到的命令、旋转请求和 IMU，替代原“新订阅 + 代数”的旧消息隔离。
- F4：转向限速、加速度、加加速度、对齐门控参数在参数回调（非实时）中校验并预建 ControlCore；`on_activate` 只交换指针，被替换的旧对象在下一次预建或清理时释放。参数仍在下一次激活时生效。
- F5：`align_first` 模式下 release 大于 threshold 的组合，改为在设置参数时直接拒绝；原来要到激活时才失败。
## 验证
- `ctrl_swerve` 包测试 128 项通过，新增 4 项：订阅生命周期、停用期间命令不生效、对齐参数当场拒绝、运行中改参下次激活生效。原“上一轮激活排队的命令不能动车”用例保持通过。
- 未验证：研华 uprobe 复测激活耗时、实车使能。
## 风险
- 依赖 RMW 提供接收时间戳（Fast DDS、Cyclone 均提供）；系统时钟在激活后大幅回拨会使新命令暂被丢弃，表现为底盘不动，属安全侧。
