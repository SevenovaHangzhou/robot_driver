---
id: integration-20261229-01
area: integration
title: 操作台单次关节目标只预览轨迹，不再检查终点碰撞
date: 2026-12-29
type: decision
trigger: ELECTRI-316 / robot_driver#468，用户要求移除网页目标碰撞检查及专用测试和构建依赖
commits: [feature/remove-web-target-collision]
env: native
risk: T0
writes: {reset: no, enable: no, motion: no, plc: no}
verified: PARTIAL
evidence: ["robot_driver#468", "integ_operator_web CTest", "node --test", "tools/quality_gate.sh"]
supersedes: []
related: [integration-20261224-01]
---

## 背景

操作台迁回时保留了可选的终点几何检查。现场未启用该功能时，常规包测试、CI 和镜像构建仍依赖 MuJoCo。此次只变更操作台单次关节目标，不改变控制器或机器人模型。

## 改动

- 删除几何计算、后台检查、告警、专属测试和安装依赖。旧启动项须移除 `--target-collision-config` 及其路径，不会静默忽略旧配置。CI 单独为相机模型测试提供 SciPy，保留轨迹测试所需的 NumPy。
- `/ws/arm` 的 `preview` 仅计算轨迹和目标摘要。网页确认后，`execute` 回传 `target_review_id`，服务端核对控制模型、受控轴、目标和档位；未带预览标识的旧客户端需更新。标识不是授权，不能替代控制权、反馈或限位检查。
- 保留三维目标预览、人工确认和停止处理，不更改 ROS 端点、轴限值或实时路径。

## 验证

- ROS 2 Humble、无 MuJoCo：`colcon build --packages-above-and-dependencies integ_operator_web` 六包通过，`colcon test --packages-above integ_operator_web` 31/31 组通过，独立 pytest 复跑 442 项通过。首次用户环境的 anyio 与系统 pytest 不兼容，导致未注册用例；用 `PYTHONNOUSERSITE=1` 重新配置后核实了全部测试报告。
- `node --test test/*.mjs` 23 项通过。使用本地拦截的 WebSocket 在 Chromium 1440、390 px 两种宽度验证：编辑不发请求，取消、失去就绪和断线不发送，明确确认后才发一次匹配预览的请求。
- `tools/quality_gate.sh` 通过（补齐冻结依赖路径后 223 项）。相机位姿测试 2 项通过。`tools/rt_control_compose.sh config` 首次缺启动核参数，按已记录的目标机参数补齐后展开通过；未启动容器。
- 未做生产封装、部署、整机 Mock 或实机验证。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 操作台不判定目标或路径无碰撞。操作者须在确认执行前核对现场运动范围。
- F2: 单次关节目标预览与执行不需要仿真引擎；目标、档位或控制模型变化后须重新预览。

## 遗留

部署时网页与后端须配套更新，旧页面需刷新。独立的升降保持调整不属于本次改动。
