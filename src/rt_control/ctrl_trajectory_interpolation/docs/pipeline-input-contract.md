# 队列框架适配与运控轨迹输入建议

2026-11-22。本文区分已实现的 C++ 接口适配与待冻结的跨域 Topic 建议。
本求值包没有 ROS 节点。纯接收准备已归入 `ctrl_trajectory_pipeline`。
下述新增 `/rt/arms/trajectory/*` Topic 仍是草案，尚未绑定或修改公共 schema/pin。

已提供四个可生成/编译的 `.msg` 初稿，见 [v0.1 消息草案](/home/zlz/.codex/visualizations/2026/11/21/01a1fe67-126d-73a0-9132-2c186c309f8f/trajectory-interface-draft-v0.1/README.md)。
消息源码单独保存供上游评审；尚未纳入公共契约仓库。初稿补齐状态/错误枚举，以及当前任务和最近请求的独立身份字段。

## 1. 已实现的接口映射

执行链仍为：输入适配 → 轨迹接收环 → 每轮最多 N 点的计算模块 → 待播放环 → 周期播放。
TimeOpt 等价求值是计算模块的一种算法，未改成实时线程直接求值。

独立离线框架的 `interpolation_adapter.hpp` 对接本库：

| 队列框架接口 | 本库接口 | 调用位置 |
|---|---|---|
| `QuinticLibraryFactory::prepare()` | `PreparedTrajectory::quintic()` | 非实时准备线程 |
| `TimeOptLibraryFactory::prepare()` | `PreparedTrajectory::timeopt()` | 非实时准备线程 |
| `LibraryPrepared::advance()` | `sample(seconds, StateView)` | 受 N/B 预算限制的计算模块 |
| `retained_bytes()` | 包装器大小 + `storage_bytes()` | 非实时准入/内存记账 |
| 任务退役 | PreparedTrajectory 析构 | 非实时回收线程 |

框架的两个输入工厂可同时注册；各入口先非实时准备，串行提交句柄。播放模块只处理时间戳、版本、q/v/a。
sample 的任何非 Ok 状态映射为算法失败；该次输出整体丢弃，不能将部分有效字段当作完整命令。

`joint_mapping.hpp` 根据配置的关节组重排点的 q/v/a 和 Q(s) 的每行系数，拒绝缺失、未知、重复或部分关节。
x(s) 为所有关节共享的标量时间律，不做关节维度重排。适配器不推断单位，也不自动丢弃升降轴。

框架使用整数 ns。函数 duration() 四舍五入为 ns 用于任务身份，偏差最多 0.5 ns；末点求值始终使用库的精确
duration()，避免舍入后触发 OutsideDomain。若结束时间不在控制周期网格上，在后一个 tick 输出精确终点，
不重新拉伸整条轨迹，不将末点速度/加速度强制置零。

共享框架已归入 `ctrl_trajectory_pipeline`，提供实际时间多项式窗口。
以下旧目录保留固定网格实验测试与转发头，其原型限制不代表实际时间窗口接口：

```text
/home/zlz/.codex/visualizations/2026/11/21/01a1fe67-126d-73a0-9132-2c186c309f8f/trajectory-pipeline-framework/
```

构建命令中的路径参数指向本包源码目录，不复制本库实现：

```bash
cmake -S <框架目录> -B /tmp/trajectory-pipeline-integrated-build \
  -DCMAKE_BUILD_TYPE=Release \
  -DTRAJECTORY_INTERPOLATION_SOURCE_DIR=<robot_driver>/src/rt_control/ctrl_trajectory_interpolation
cmake --build /tmp/trajectory-pipeline-integrated-build -j2
ctest --test-dir /tmp/trajectory-pipeline-integrated-build --output-on-failure
```

也支持先安装本库，再通过 `find_package(ctrl_trajectory_interpolation)` 链接。本次新增的 storage_bytes()
按实际 vector capacity 记账；准备过程临时存储、接收/反序列化、分配器开销和并行准备任务仍需单独预算。
8192 是框架原始点存储的初始分配粒度，不是 ROS 消息上限；ResourceLimits 仍由部署配置显式给定。

## 2. 已有接口与新接口的边界

现有命名来自 `integ_composer/config/interface_naming.yaml` 及控制器配置：

| 已有接口 | 消息/机制 | 当前作用 |
|---|---|---|
| `/rt/arms/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | 当前 JTC 的离散轨迹 Topic |
| `/rt/arms/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 当前 JTC 的目标、反馈、取消与结果 |
| `/rt/arms/rolling/target_batch` | `robot_motion_interfaces/msg/RollingJointTargetBatch` | 现有 Rolling 的 q/v 未来窗口替换 |

原默认 scope 保留 JTC。
JointTrajectory 不能表达 TimeOpt 的 Q(s)/x(s) 原函数；
Rolling 批次也不能直接承载该函数。不能将函数塞进 effort、frame_id 或任意 Float64MultiArray，
也不能把本包 C++ 类型或离线 fixture.txt 当作已冻结的公共消息。

## 3. 推荐 Topic 集合（建议，尚未注册/上线）

| 建议 Topic | 方向 | 建议类型名 | 作用 |
|---|---|---|---|
| `/rt/arms/trajectory/points` | motion → RT-Control | `robot_motion_interfaces/msg/JointPointTrajectoryCommand` | 一笔完整 q/v/a 点轨迹，控制侧配置算法 |
| `/rt/arms/trajectory/timeopt` | motion → RT-Control | `robot_motion_interfaces/msg/TimeOptTrajectoryCommand` | 一笔完整三次 Q(s)、x(s) 原函数 |
| `/rt/arms/trajectory/cancel` | motion → RT-Control | `robot_motion_interfaces/msg/CancelArmTrajectory` | 取消指定已接受的任务 |
| `/rt/arms/trajectory/state` | RT-Control → motion | `robot_rt_control_interfaces/msg/ArmTrajectoryExecutionState` | 接收结果、执行阶段、终态和错误 |

这里给出字段设计供独立 robot_interfaces 仓库评审；没有在本仓库创建 .msg/.idl 或登记 endpoint。
Topic 采用不同类型，是因为点轨迹与函数输入结构不同；两者共用一个执行控制权和反馈机制，不能同时控制同组关节。

建议第一版只做完整轨迹、静止接管：一个运控客户端、全入口合计一个未决/活动任务。运行中另一条完整轨迹
返回 BUSY，不能将普通 FIFO 入队解释为无缝替换。后续需要边走边改时，另行定义 replace_from 与两阶段交接；
不要将 Rolling 的替换窗口或本框架的内部取消直接解释成该接口已支持在线拼接。

### 公共身份和时间规则

- `epoch`：UUID，RT-Control 在新的执行器激活会话中生成，并通过 state 发布；运控原样回传。
  用于隔离重启/重新激活之前的迟到命令，与已有 Rolling 的 uint32 epoch 属于不同接口，不互换。
- `sequence`：uint64，运控在同一 epoch 下跨 points/timeopt 两个入口统一递增，标识一次提交。
- `start_time`：非零 ROS 时间。运控与 RT-Control 使用约定的同一时基；在准备完成后仍须留足配置的启动提前量。
  不能以收到消息的时刻替换它，也不能准备超时后静默改时间。points 使用内层 trajectory.header.stamp 承载。
- 任意时钟异常、资源预算、准备期限、启动提前量、接受确认期限、取消完成期限均由公共契约和配置明确给出，
  本文不设现场默认数值。超时后运控核对同一 epoch/sequence 的状态，不能假定“未收到确认 = 未执行”。
- 同一 epoch/sequence、同一内容的重试只重报已有处理状态，不重复执行；同序号不同内容为 ID_CONFLICT。
  接收端只需缓存有界的未决/最近结果；更老序号返回 STALE_SEQUENCE，不能在缓存淘汰后重新当成新任务。
- 先进入 PREPARING；只有输入、资源、连续曲线准入、起点衔接、启动期限及预充条件均通过才报告 ACCEPTED。
  拒绝一笔时不改变既有活动任务。状态必须分别携带 active_sequence 和 last_request_sequence，
  避免拒绝新请求时把正在播放的任务身份覆盖掉。

### points 输入字段

| 字段 | 类型/布局 | 约束 |
|---|---|---|
| epoch | UUID | 匹配 state 当前会话 |
| sequence | uint64 | 跨两种轨迹入口统一递增 |
| trajectory | `trajectory_msgs/JointTrajectory` | header.stamp 为 start_time；关节轨迹 frame_id 为空 |
| trajectory.joint_names | string 数组 | 完整执行组、无重复；适配器按名字映射 |
| trajectory.points | JointTrajectoryPoint 数组 | time_from_start 从 0 开始严格递增；每点完整 q/v/a；不使用 effort |

本库五次算法要求位置/速度/加速度完整且为 float64；单位在双臂契约中分别为 rad、rad/s、rad/s²。
当前库的 100 Hz profile 是最大点间隔 0.01 s，短末段允许；这是点间隔，不是 Topic 发送频率。
若运控仍只有每 100 ms 一个点，必须另选 0.1 s profile 并重新验证曲线误差和动态准入，不能冒充符合 100 Hz profile。
算法由控制侧入口配置绑定；不允许运控通过任意字符串触发未知插件。

### timeopt 输入字段

| 字段 | 类型/布局 | 映射到本库 |
|---|---|---|
| epoch / sequence | 同上 | 任务外层身份，不进入数学求值器 |
| start_time | builtin_interfaces/Time | 执行时间原点 |
| joint_names | string 数组 | 映射 Q(s) 系数列；长度等于轴数 |
| path_knots | float64 数组 | path.knots，完整节点向量 |
| path_coefficients | float64 扁平数组 | path.coefficients，系数优先、关节其次 |
| squared_speed_knots | float64 数组 | squared_speed.knots |
| squared_speed_coefficients | float64 数组 | squared_speed.coefficients，标量 |
| progress_grid | float64 数组 | progress_grid，从 0 到 1 严格递增 |
| time_tolerance_seconds | float64 | 数值积分/反解容差，由协议限制可接受范围 |

该类型明确为三次 B 样条，不另外传可变 degree。设关节数为 J、路径系数数为 C，则
`path_coefficients[k*J+j]` 为第 k 个控制系数的第 j 个关节；path_knots 长度 C+4。
速度样条系数数量 K，对应 squared_speed_knots 长度 K+4。`s` 无量纲，定义域覆盖 [0,1]，
Q(s) 的量纲为 rad，`x(s)=(ds/dt)^2` 为 s⁻²。

当前实现要求 x(s) 在闭区间严格大于零，且内部重复节点不能降低 C2 连续性。若原规划使用 x=0 端点，
不能直接调用当前 timeopt 工厂；必须由算法实现明确支持该时间律，不能通过夹紧速度或改系数绕过。
末端是否静止由原函数导数决定；x>0 不代表关节必须运动，Q'(s)=0 时关节速度仍可为零。

控制侧从完整函数重建 continuous 模式时间表，duration 来自该表并在 ACCEPTED 状态返回；不另发可能
矛盾的 time_grid 或强制 duration。运控必须使用同一个时间定义核对返回的 duration。
一笔轨迹发送一次函数参数；只有超时重试才重发相同身份的同一笔，与 1 kHz 求值频率无关。

### state 和 cancel

state 至少包含：epoch、active_sequence、last_request_sequence、last_result、execution_state、
准备后的 duration、实际选用的 algorithm 标识、错误码和有界错误描述。阶段建议使用
HOLDING / PREPARING / ACCEPTED / RUNNING / STOPPING / COMPLETED / CANCELED / FAULT。
PREPARING 与 ACCEPTED 都不表示已运动；COMPLETED 必须在播放末点及既有到位容差检查完成后发布。

建议错误分类：INVALID_INPUT、WRONG_EPOCH、STALE_SEQUENCE、ID_CONFLICT、BUSY、RESOURCE_EXHAUSTED、
START_DEADLINE_MISSED、LIMIT_EXCEEDED、START_MISMATCH、NUMERICAL_FAILURE、PLAYBACK_UNDERRUN、CLOCK_ERROR。
数值库校验成功不能代替 LIMIT_EXCEEDED 检查，输入首末点之外的段内极值和停车可行性仍需执行器验证。

cancel 携带 epoch 与目标 sequence，取消整个关节组；重复取消幂等。接受取消只表示进入取消/停车流程，
确认停稳后才报告 CANCELED，无法正常停车时报告 FAULT。取消通道独立于轨迹队列，不能等队尾轮到才处理。
这部分是生产接入要求；离线内核的版本失效只负责过滤旧点，没有实现上述受限停车或公共状态机。

### QoS 和使用顺序

建议完整轨迹命令与取消：RELIABLE、VOLATILE、KEEP_LAST(1)。该深度只适用于第一版全入口一个未决提交的规则；
发布在非实时线程，应用层等待 epoch/sequence 对应确认。未来允许排队多个命令时必须重新约定深度与背压。
不对运动命令使用 transient-local，以免晚启动的订阅者收到历史轨迹。

state 建议 RELIABLE、TRANSIENT_LOCAL、KEEP_LAST(1)，阶段变化立即发布并按配置周期刷新当前快照。
新客户端先核对 epoch 与状态新鲜度；历史 ACCEPTED 不能当作新命令确认。
不套用 Rolling 高频窗口的 100 ms lifespan：整笔长轨迹的有效期由 start_time 和应用层期限决定。

运控流程：读取新鲜 HOLDING 状态与 epoch → 构造完整输入 → 以新 sequence 提交 → 等待 ACCEPTED/REJECTED →
核对 duration 与算法 → 观察 RUNNING → 等待 COMPLETED；需要取消时发 cancel 并等待 CANCELED/FAULT。
客户端未在预期时间收到状态时不得并发发另一种接口去“兜底”，应先核实原任务状态。

## 4. 实现边界和下一步

已实现并离线验证的是 C++ 库工厂、时间单位/终点转换、关节映射、队列计算和内存统计。
尚未绑定上述公共 Topic，也未实现公共消息、完整运动准入、控制权接管和停车状态机。

正式接入应在独立 robot_interfaces 仓库登记类型、endpoint、QoS、生产者/消费者及全部错误语义，再更新
deps.repos 与 source-lock 的同一完整 SHA，最后实现生产控制器适配与 T0/T1 验证。现有 JTC 和 Rolling
公共入口继续由原控制器负责；不能把两个控制器同时绑定到同一组关节命令接口。
