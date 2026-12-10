---
id: platform-20261208-01
area: platform
title: vendor ros2_control 2.54.2，RT 循环改用缓存的生命周期 ID，不再取 rclcpp_lifecycle 全局锁
date: 2026-12-08
type: fix
trigger: ELECTRI-266；研华 2026-12-08 导航启动期间 RT 丢周期与升降同步错误 0x001A
commits: [bugfix/rt-lifecycle-state-cache]
env: native
risk: T3
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PASS
evidence:
  - 研华 ~/Robot_sev/runtime/navmon/rtblock-20261208-153450（ftrace + perf 用户栈）
  - 研华 ~/Robot_sev/runtime/navmon/rtblock-20261208-152744（timer_migration=0 对照）
  - 研华候选 ~/Robot_sev/runtime/candidates/lifecycle-cache-f7eb9d9-20261208（build.log、T1-lifecycle-mock.log）
  - 研华 ~/Robot_sev/runtime/navmon/rtblock-20261209-223612（导航启动复测，等锁 0 次）
supersedes: []
related: [ELECTRI-266]
---

## 背景

研华导航启动时 RT 主循环丢 1～4 个周期，15:12:25 升降轴等 4 个从站报 0x001A。关闭
`kernel.timer_migration` 后定时器晚醒消失，剩余丢周期为 RT 线程等用户态锁，perf 用户栈为
`ControllerManager::update()` → `LifecycleNode::get_current_state()` → `State::~State()` →
`rclcpp_lifecycle::MutexMap::remove()`（`pthread_rwlock_wrlock`，1.607 ms）。Humble
rclcpp_lifecycle 16.0.21 中 `State` 的构造、析构和 `id()` 都取进程级 `MutexMap` 锁；同进程普通线程
持锁被抢占时 RT 线程等待。上游 ros-controls/ros2_control#2884（jazzy #2890）已改为缓存生命周期 ID，
Humble 无移植。

## 改动

- `deps.repos`：新增 `src/vendor/ros2_control`，固定 2.54.2（`e822ad53…`，研华已装版本）。
- `patches/ros2_control/0001-cached-lifecycle-id.patch`：
  - `ControllerInterfaceBase` 新增 `get_lifecycle_id()`；六个生命周期回调和 `configure()` 存入
    原子缓存，缓存为过渡态时首次查询从节点刷新一次。
  - `ControllerManager` 的 `is_controller_{unconfigured,inactive,active}` 与
    `ChainableControllerInterface::set_chained_mode` 改用缓存。
  - `System`/`Actuator`/`Sensor` 包装类在每次转换后缓存 ID，`read()`/`write()` 与资源管理器
    模式切换改用缓存。硬件插件基类（`SystemInterface` 等）布局不变。
  - 测试：`test_lifecycle_id_cache`（正常、激活失败、配置失败、出错两种恢复）；
    `test_component_interfaces` 每次转换后断言缓存与状态一致（51 处）。
- `patches/ros2_controllers/0008-cached-lifecycle-id.patch`：JTC `update()`、查询服务和 action
  目标回调改用 `get_lifecycle_id()`。
- `tools/bootstrap_native_dev.sh`、`docker/rt-control/Dockerfile`：应用并冻结校验两份补丁。
- CI：主测试跳过 vendor 的 ros2_control 包，另跑 `controller_interface`、`hardware_interface`。

`ControllerInterfaceBase` 增加成员（ABI 变化）：所有控制器必须与 vendor 的 ros2_control 同一工作空间
重编。研华 full scope 加载的 13 个控制器与 3 个硬件插件均从源码构建（2026-12-08 核对）。

## 验证

已验证（T0，本地 Humble，2.54.2 + 补丁）：
- `controller_interface` 8/8 通过（含新 4 项）；`hardware_interface` 全部通过（含 51 处一致性断言）。
- `controller_manager` 除 `test_spawner_unspawner`、`test_hardware_spawner` 外全部通过；这两项在未打补丁
  的 2.54.2 上以相同断言失败（本机 Python spawner 未加载控制器），与本改动无关。

已验证（T1，研华，2026-12-08）：
- 以现场候选 fjt-cancel-f7eb9d9-20261207 为基线加入两份补丁，52 个包全量重编通过（8 min 18 s）；16 个依赖 controller_interface/hardware_interface 的库与 `ros2_control_node` 均解析到候选自带库，无 `/opt/ros` 混用；JTC 只引用 `get_lifecycle_id`。
- 隔离域 167、GenericSystem：候选 `ros2_control_node` 加载 JTC（15 轴现场参数）与 JSB；JSB 激活时 `/joint_states` 1001 条/s，停用后 0，再激活恢复 1001 条/s；`arms_jtc` 停用/再激活正常。

已验证（T3，研华，2026-12-09 起现场运行）：
- 现场候选 `rolling15-queue65536-20261209` 及之后的候选均含本补丁（`libcontroller_interface.so` 导出
  `get_lifecycle_id`），整机 27 站实机启动、使能与导航联调正常。
- 2026-12-09 22:36–22:40 导航启动期间 `rt_block_trace.py --user-stacks`（操作员 sudo 执行）：RT 线程 240133 次
  睡眠全部为周期定时睡眠，最长 0.982 ms；**等锁 0 次**；单次连续运行最长 0.205 ms。
  证据：研华 `~/Robot_sev/runtime/navmon/rtblock-20261209-223612`。

未验证：同日 22:33（首次导航冷启动）与 2026-12-10 06:08 仍各出现一次 14 ms、69 ms 的 RT 停顿，均未被追踪
覆盖，原因未定位；不在本记录结论内，另行跟踪。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: Humble rclcpp_lifecycle 16.0.21 的 `State` 构造/析构/`id()` 取进程级锁，RT 路径不得调用
  `get_state()`、`get_current_state()` 或 `State::id()`；控制器与硬件状态在 RT 中只读缓存 ID。
- F2: vendor 的 ros2_control 改变 `ControllerInterfaceBase` 布局，控制器插件不得从 `/opt/ros` 混装。

## 遗留

- 其他来源的 RT 长停顿（14 ms、69 ms 级）另行定位。
- CI 的 ros2_control 测试夹具仍按固定提交另行构建；是否改用 vendor 的 `hardware_interface_testing` 待定。
