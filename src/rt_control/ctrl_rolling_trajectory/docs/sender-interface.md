# Rolling 发送端接口（固定15轴候选）

适用 `robot_motion_interfaces/msg/RollingJointTargetBatch`，话题
`/rt/arms/rolling/target_batch`，状态话题 `/rt/arms/rolling/state`。
公共契约以同一提交的 `robot_interfaces/contract/endpoints.yaml` 中 M-09、R-OUT-07 为准。

## 数据

每个点固定15个 `positions` 和15个 `velocities`，顺序为
`right_joint1..7`、`left_joint1..7`、`updown`。
双臂为 rad、rad/s；升降为 m、m/s。静止轴也必须显式包含，14轴输入不兼容。

| 字段 | 发送规则 |
| --- | --- |
| `epoch` | 当前控制器激活后的状态消息值，不能用时间戳替代 |
| `sequence` | 同一epoch严格递增；观察结果后决定下一序号 |
| `replace_from` | ROS绝对时间；不早于可替换边界和当前时间加提前量 |
| `points[].time_from_start` | 相对replace_from，首点0，后续严格递增 |
| `points[].positions/velocities` | 各15项；首点与已接受曲线在替换时刻的q/v连续 |
| `final` | 有限动作最后一批为true，末点所有轴速度必须为0 |

当前公共接口单批最多 256 点，每批至少 2 点。研华配置的 `buffer_capacity=64`
约束保留前缀与新批次的点数之和，时域为 600 ms。单批超过配置容量返回
`INVALID_BATCH`，拼接后超容量返回 `HORIZON_EXCEEDED`。控制器直接采样已提交的三次曲线。
持续动作可反复补窗，累计点数和总时长不受单批容量限制。

## 流程

1. 经现有模式管理切换到 `ROLLING_READY`，读取最新epoch并确认HOLDING。
2. 查询控制器的 `query_state` 取得保持指令，作为首次轨迹的首点。
3. 用公共QoS助手 `rolling_command()` 发送，接收状态使用 `rolling_state()`。
4. 等待同epoch、同sequence的 `last_result == ACCEPTED`；publish成功不等于已接受。
5. 后续补窗从未来replace_from替换，首点采样已接受曲线，不重新取测量位置。
6. 有限动作等待HOLDING且 `STOP_COMPLETED`。非final流断供按已有超时/余量条件停车。

命令为best-effort、depth1、100 ms lifespan；状态为reliable、depth5、200 ms lifespan。
同一时间只有一个发送者。epoch变化、拒绝或非预期停车须中止本轮发送并重新观察状态。
独立停车由当前指令q/v/a生成，按策略限制减速度与jerk；双臂同步停车，升降独立。
非final播放每拍检查下一点的停车终点位置，越界则从当前点停车并报STOP_POSITION_GUARD。
准入不再对未来每一点执行旧的停车可行性拒绝；没有新增公共stop服务。

## 升级与回滚

当前使用主干已锁定的固定 15 轴消息。修改控制器缓存容量不会改变协议上限。
若另行升级消息类型，Motion、客户端、操作台与 RT-Control 必须针对同一接口 SHA
重建并成套切换，回滚时一并恢复接口、二进制和配置。
