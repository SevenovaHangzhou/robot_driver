# RT-Control private interfaces

This package is owned and consumed only by RT-Control. Other domains use the public
`robot_interfaces` packages instead.

## 控制器和硬件明细

`ControlInventory` 是 `/rt/control_inventory` 同机只读快照。`integ_diagnostics` 每秒发起一轮查询，
两次响应都在该轮内返回才发布。时间取发起请求的单调时钟；消费者不得用接收时间续期。
不携带关节接口数组，不授权运动，服务不可用时不重发旧快照。

## 急停输入观测

`EmergencyStopState` 为 RT-Control 域内输入广播，话题 `/plc/emergency_stop/state`；
语义、消费者失联/锁存要求见 [periph_emergency_stop](../../rt_control/periph_emergency_stop/README.md)。
不是公共跨域契约，也不是物理停止确认。

## 真空泵调速

`SetVacuumSpeed` 是 RT-Control 域内手动调速服务。`periph_plc_io` 在配置了 `analog_speed` 输出寄存器时提供左、右泵服务，输入单位为伏特，当前研华台套范围为 0–5 V。驱动将请求换算为模拟量原始值并用 Modbus 回读确认。该服务不包含自动降速、恢复或泵阀策略。
