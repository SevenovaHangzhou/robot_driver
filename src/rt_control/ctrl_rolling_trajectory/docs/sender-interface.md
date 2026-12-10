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

本步骤使用无界消息序列，至少2点；单批和待处理消息总点数按接收预算限制。
当前研华策略待处理输入65536点、就绪队列8192动作块、时域600 ms。
65536计轨迹点，8192计动作块；均不是持续补窗动作的累计长度上限。
准备、预填充及最新提交边界检查完成后才返回ACCEPTED；队列满的未提交输入会被拒绝。
发送端必须使用双方共同部署的容量和时域配置。持续补窗不限制整段动作的累计时长。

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

公共消息从14项改为15项、points从bounded-256改为无界序列，均为不兼容变更。Motion、客户端和RT-Control必须使用同一接口SHA
全量重编，并在停止发送的维护窗口一起切换；回滚也一起恢复旧SHA和相应机型配置。
本候选仅完成本地验证，未发布或部署。限值来自机型模型与策略，不代表新增实测结果。
