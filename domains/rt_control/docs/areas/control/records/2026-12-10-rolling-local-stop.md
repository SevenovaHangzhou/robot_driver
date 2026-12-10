---
id: control-20261210-03
area: control
title: Rolling 本地停车:jerk-limited 曲线、每拍位置守卫与低水位
date: 2026-12-10
type: behavior
trigger: ELECTRI-274；用户 2026-12-10 确认以 Git 主线为底座,现场预采样队列不进主线
commits: [feature/rolling-pr4-local-stop]
env: native
risk: T1
writes: {reset: no, enable: no, motion: no, plc: no}
verified: PARTIAL
evidence: []
supersedes: []
related: [control-20261210-01, control-20261210-02]
---
## 改动
- `JointPoint` 增加 `accelerations`;`sampleTrajectoryImage*` 在段内和节点输出三次 Hermite 的二阶导。
- `StopTrajectory` 改用 `stop_profile` 的 `groupStop`/`sample`:双臂 14 轴共用停车时间,升降独立;
  从当前已执行点的位置/速度/加速度开始,终点必须落在限位减余量内。
- `update()` 每拍:采样下一拍 `c`;非 final 且 `buffered_until < c.time + low_water_guard` 时
  `STOP_BUFFER_END`;否则对 `c` 做 `groupStop`,任一轴停车点越出限位余量时从当前点
  `STOP_POSITION_GUARD`;否则执行 `c`。final 仍走原路径,末点 `STOP_COMPLETED`。
- 删除接收时的 `checkStoppingViability`、`hasSufficientStoppingHorizon` 和 4 个 guard 参数;
  `INSUFFICIENT_HORIZON`/`NOT_STOPPABLE` 不再是接收拒绝原因;`NOT_STOPPABLE` 常量保留。
## 验证
- `ctrl_rolling_trajectory` 88/88:新增位置守卫用例、低水位 `STOP_BUFFER_END`、零速度保持、
  双臂同步/升降独立、终点越界拒绝;新增真实 Home->camera 101 批回放(全程无停车、最终
  `STOP_COMPLETED`、camera 位姿)与半途停发 `STOP_BUFFER_END`;`test_stop_profile` 2000 组
  黄金向量仍通过。
- 参考回放 `rolling_local_stop_plan/replay_home_camera.py`
  `/mnt/c/Users/k_ozi/Desktop/rolling_home_camera_20261210 --lift-decel 0.8`:
  `stops: none | min stop-point slack: 0.017 (axis 14)`。
- `quality_gate.sh`、`arch_check`、`git diff --check` 通过。
- 研华工控机隔离 mock(候选 `rolling-local-stop-20261210`,domain 231,GenericSystem + JTC Home,真实 101 批):101 批全部接受、无停车、`STOP_COMPLETED`;半途 17 批 `STOP_BUFFER_END`;插件 sha256 `aa1e133e...` 且 `/proc` 映射确认。生产栈未启动,未使能/运动。
- 研华 T3:2026-12-10 现场候选 `rolling-local-stop-pr4-20261210`(本改动 + 余量 0)实机运行 Rolling,用户确认测试通过。
- 未验证:IPC mock 的 `/joint_states`/query 终点未记录(GenericSystem 状态不跟随命令),终点命令由 C++ 实批回放断言。
## 结论与冻结事实
- F1: 160 ms 发送窗口不再要求覆盖完整停车时间;低水位保护为 2 ms,C++ 101 批实批回放和参考回放均无停车,最终 `STOP_COMPLETED`。
- F2: 越限时本地 jerk-limited 停车,原因 `STOP_POSITION_GUARD`;缓冲耗尽为 `STOP_BUFFER_END`。
- F3: 停车曲线最小时间、黄金向量与 C++ 误差 ≤1e-9;`groupStop` 的分组语义为 14 arms 共用、lift 独立。
## 遗留
- 部署与实机由人执行。
