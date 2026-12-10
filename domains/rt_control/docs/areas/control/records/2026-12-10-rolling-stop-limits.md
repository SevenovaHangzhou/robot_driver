---
id: control-20261210-02
area: control
title: Rolling 停车参数：减速度、加加速度、分组与低水位保护
date: 2026-12-10
type: feature
trigger: ELECTRI-274；用户 2026-12-10 确认以 Git 主线为底座，现场预采样队列不进主线
commits: [feature/rolling-pr3-stop-params]
env: native
risk: T1
writes: {reset: no, enable: no, motion: no, plc: no}
verified: PARTIAL
evidence: []
supersedes: []
related: [control-20261210-01]
---

## 背景

本地停车需要每轴停车减速度、停车加加速度、组归属和低水位保护时间。PLAN §3 给定：
臂 J1–J3 6.511125307490046 rad/s²、J4 8.698895524864938 rad/s²、J5–J7
15.62680545773123 rad/s²（等于现有规划加速度上限），升降 0.8 m/s²（用户 2026-12-10）；
停车加加速度臂 250 rad/s³、升降 20 m/s³（Motion 运行值 2026-12-10）。

## 改动

- 控制器新增四个显式参数：`stop_deceleration`、`stop_jerk`、`stop_groups`、
  `low_water_guard_ms`；缺失、长度不为 15、非正、`stop_deceleration` 小于规划加速度上限、
  组名不是 `arms`/`lift` 时 configure 失败。
- Advantech 15 轴策略写入 14 个臂轴 + `updown`：臂组 `arms`，升降组 `lift`；
  `stop_jerk` 250/20；`low_water_guard_ms: 2`。
- schema 增加四个参数；现场预采样队列参数未引入，`buffer_capacity` 保持 64。
- 本 PR 只做配置事实；`StopTrajectory` 仍使用原 envelope 的制动值，行为未接线。PR-4 才使用
  `groupStop`/`sample` 和 `low_water_guard`。

## 验证

- `ctrl_rolling_trajectory`：91/91 通过，含缺失/长度/零值/低于加速度上限/非法组名/零低水位
  的 configure 失败用例。
- `test_advantech_full.py`：7/7 通过；`stop_deceleration` 末项 0.8、`stop_jerk` 末项 20、
  `stop_groups` 为 14×arms + lift、`low_water_guard_ms` 为 2。
- `quality_gate.sh`/`arch_check`：PASS（完整 `integ_composer` colcon 套件受本机缺 `hw_*`/vendor
  安装限制，未作为本 PR 证据）。
- 未接线、未 Mock、未实机。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 停车减速度与加加速度按 PLAN §3 的逐轴值进入配置；升降独立。
- F2: 低水位保护为 2 ms；`stop_groups` 只允许 `arms`/`lift`。
- F3: 本 PR 不改变现有停车行为；行为切换在 PR-4。

## 遗留

- PR-4 接线并删除接收时停车可行性推算。
- 完整 composer colcon 套件需在带 vendor 依赖的工作区复跑。
