# ctrl_soft_stop

软急停的控制器一侧：接收 `enable_manager` 发布的锁存，回报本控制器是否已停住。双臂 Rolling、
底盘控制器和（通过 `soft_stop` 参数启用的）轨迹控制器共用。软急停不是安全功能，不替代物理急停。

## 流程

1. `/rt/soft_stop`（`std_srvs/Trigger`）锁存，重复调用不产生新的停车。
2. `enable_manager` 在 `/rt/soft_stop/command` 发布锁存和代次。各控制器在收到后的下一个实时周期开始，
   按自己已有的制动限值停车；两侧相差通常为几毫秒，停完的时刻不同。
3. 停车后驱动保持使能，双臂保持位置，车轮速度指令为 0。锁存期间拒绝一切新轨迹。
4. 控制器在 `/rt/soft_stop/report` 回报已停住；`enable_manager` 再用各运动组现有的停稳阈值核对实测
   位移。全部满足后 `/rt/soft_stop/state` 为 `HELD`。
5. `/rt/soft_stop/release` 只在 `HELD` 时成功。解除不使能、不恢复旧轨迹。

超过 `soft_stop_confirm_timeout_ms` 未确认，或确认后又丢失，状态为 `UNCONFIRMED`：保持锁存并报警，
不自动断使能。证据恢复后可重新变为 `HELD`；否则用 `/rt/disable` 下使能（有故障先复位），停稳后即可解除。
锁存期间拒绝使能和切换控制模式，允许下使能和故障复位。物理急停、驱动故障等原有路径不受影响。
锁存不跨进程保存：重启控制栈后为未锁存、未使能。

## 旧指令作废

| 控制器 | 解除后如何拒绝旧指令 |
|---|---|
| 双臂 Rolling | `epoch` 加一，旧批次返回 `WRONG_EPOCH`；锁存期间返回 `NOT_ACCEPTING` |
| 底盘轨迹 | 锁存和解除各使 `epoch` 前进；锁存期间拒绝 `REPLACE`，`command_ready` 为假 |
| 底盘速度模式 | `cmd_vel` 没有代次：解除后须先停发 0.5 s 或发送零速度，才重新接受非零速度 |
| 轨迹控制器（JTC） | 锁存时中止当前目标；锁存期间拒绝新目标和话题轨迹 |

## 未覆盖

没有配置 `motion_joints` 的运动组（悬挂）、头部、夹爪和真空不在软急停范围内。
`/rt/soft_stop/state` 的 `groups` 列出实际覆盖的运动组。
