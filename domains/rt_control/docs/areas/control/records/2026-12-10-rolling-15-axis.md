---
id: control-20261210-01
area: control
title: Rolling 接入 15 轴（含 updown）与每轴位置余量
date: 2026-12-10
type: behavior
trigger: ELECTRI-274；用户 2026-12-10 确认以 Git 主线为底座，现场预采样队列不进主线
commits: [feature/rolling-pr1-15-axis]
env: native
risk: T1
writes: {reset: no, enable: no, motion: no, plc: no}
verified: PARTIAL
evidence: []
supersedes: []
related: [control-20261105-01, control-20261109-01]
---

## 背景

研华整机 2026-12-09 运行的 Rolling 已是固定 15 轴（`right_joint1..7`、`left_joint1..7`、
`updown`），公共接口也已切到 `float64[15]`。主线仍是 14 轴，无法下发同时移动升降的
Home→camera 轨迹。按用户 2026-12-10 的裁决，以 Git 主线为底座，只移植 15 轴和升降限位/余量，
不移植现场的预采样队列、四版本槽和异步生产线程。

## 改动

- `ctrl_rolling_trajectory` 的 `kAxisCount` 改为 15；`RollingJointPoint` 的 15 轴数组由
  `robot_interfaces` 契约提供（robot_interfaces #34，`deps.repos` 锁定其分支头 520483dd，合并后改锁合并提交）。
- 新增 `Alfa_V3_advantech_rolling_motion.yaml`：15 个 joints、15 个 `position_margins`
  （14×0.05 rad，`updown` 0.0），`updown` takeover 0.002 m、splice 位置 0.04 m、速度 0.004 m/s。
  `updown` 限位 `[-1.033, 0.017] m`、速度 0.1666 m/s 来自 Robot Model，不在控制器写死。
- `manifest.yaml` 的 `advantech_arm_rolling` 指向新策略；`controllers/advantech.yaml` 的
  `advantech_arms_rolling` 去掉 `match: actuator_groups`，让 15 个 joints 全部进入控制器。
- `arm_tolerances.schema.json` 支持 `position_margins`；`position_margin` 标量仍可被组合器校验，
  但 15 轴控制器 configure 拒绝标量。`buffer_capacity` 保持 64，未引入 `queued_source_*`。
- 测试夹具加 `updown`，新增升降轴独立限位用例。

旧 14 轴 bench Rolling 配置无法配置这个固定 15 轴控制器；其 JTC 路径不变。这是现场
2026-12-09 实现已经存在的边界，本次不新增 14 轴兼容层。

## 验证

- `ctrl_rolling_trajectory`：79/79 通过（含新增升降轴限位用例）。
- `test_advantech_full.py`：7/7 通过；`arms_rolling.joints` 为 15，`position_margins` 末项 0.0，
  `takeover/splice` 末项 0.002/0.04/0.004，`buffer_capacity` 64。
- `tools/quality_gate.sh` 通过（本机以 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` 规避 anyio 插件与
  系统 pytest 不兼容）。
- 未跑完整的 `integ_composer` colcon 套件：本机没有安装 `hw_*`/vendor 的 ament share，
  直接 pytest 的 9 项失败均为找不到已安装包，不是本次策略变化；仓库 Docker/原生完整工作区
  仍需复跑。
- 未进行 T1 Mock 栈、T2–T4 实机验证；未部署。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 主线 Rolling 固定 15 轴，姿态包含 `updown`；14 轴数组不再被控制器接受。
- F2: `updown` 使用模型限位且位置余量为 0；其余 14 轴沿用 0.05 rad 余量。
- F3: 现场预采样队列不进入主线；`buffer_capacity` 仍为 64，`max_horizon` 600 ms。

## 遗留

- 完整 `integ_composer` colcon 套件需在带 vendor 依赖的工作区复跑。
- PR-4 的本地停车行为（jerk-limited 曲线、每拍位置守卫）尚未接入；本 PR 只做 15 轴与配置。
