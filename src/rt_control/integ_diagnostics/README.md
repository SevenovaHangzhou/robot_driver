# integ_diagnostics

`rt_diagnostics` 是电控域统一的非实时诊断与状态汇聚节点。它负责汇总设备和控制器的反馈，
不接管设备的故障检测、实时处理或使能准入。

## 状态采集与分发

节点订阅 `/diagnostics` 中的使能管理器状态、`/rt/sensors/state` 和内部关节反馈。
每秒向 `/controller_manager/list_controllers` 和 `/controller_manager/list_hardware_components`
各发起至多一次请求。两种输出复用这组回复，不另设轮询节点或第二组定时查询。

| 输出 | 消费者 | 更新规则 |
| --- | --- | --- |
| `/rt/readiness` | 运控、自主域等 | 发布整机就绪结论、阻塞项和错误。各输入可独立更新，变化即发，每秒刷新。 |
| `/rt/control_inventory` | 同机操作网页等域内消费者 | 仅当同一轮两项查询都及时返回时发布控制器和硬件明细。缺项不拼接上轮数据。 |

同机消费者按快照中的请求单调时间判断新鲜度，核对作用域和诊断实例。常规展示复用快照；
模式切换后的直接回读、静止确认及依赖参数时效的检查仍由操作方执行。快照不是动作授权。

## 自检与故障说明

- 输入：制品中的 `diagnostics.yaml`（设备清单与厂家故障码表，组合器生成）、启动前自检报告
  `$RT_CONTROL_STATE_DIR/self_check/<作用域>.json`（阶段 A，运行栈启动文件写入）、内部状态广播
  `/rt_internal_state_broadcaster/dynamic_joint_states`。
- 阶段 B：硬件激活后收到第一份完整状态时检查一次（从站 OP、主站链路与从站数、驱动 0x603F 故障码
  与 CiA402 故障位），结果追加写回自检报告。
- 运行中：不周期重复自检；`/rt/run_self_check` 可按需触发。
- R-OUT-09 `/rt/readiness`（`DomainReadiness`，`Q_LATCHED`）中，
  `errors[]` 每项 `code` 为 DREE、`source` 为设备位置、`detail` 为厂家原始码与说明。
- 不下发任何命令，不参与使能准入（准入只由 `enable_manager` 决定），不替代急停/STO/安全链。
- DREE 数值取自锁定的 `robot_interfaces` `ErrorCode`；缺少所需常量时节点拒绝启动。

由 `integ_bringup` 的作用域运行栈在制品含 `diagnostics.yaml` 时启动。
