---
id: integration-20261224-01
area: integration
title: 精简 RT-Control 操作台迁回 robot_driver
date: 2026-12-24
type: migration
trigger: ELECTRI-311/312；用户确认先合并 ROS-only 真空后端，再迁回精简操作台
commits: [c30e5267, ad16188c]
env: native
risk: T0
writes: {reset: no, enable: no, motion: no, plc: no}
verified: PARTIAL
evidence: ["PR #49", "PR #53", "arch_check", "integ_operator_web CTest"]
supersedes: [integration-20261116-02]
related: [integration-20261116-01, peripheral-control-20261219-01]
---

## 背景

操作台在 2026-11-16 迁到独立仓库 `robot_operator_web`。随后用户决定删除笛卡尔调试、位姿保存、序列执行和实验包接收，只保留状态、诊断、底盘、头部、单次关节目标、控制权、停止和 IO 操作。用户 2026-12-24 确认将精简版本迁回 `robot_driver`，以便操作台与 RT-Control 同一提交联动演进。

## 迁回范围

- 新增 `src/rt_control/integ_operator_web`，包位于 integration 层，保留 Yomk 作为该 Web 进程内部运行时；Yomk 不进入控制器、外设或实时循环的依赖方向。
- Web 与 RT-Control 使用同一仓库的 `deps.repos`、`src/interfaces/source-lock.yaml` 和 `src/description/source-lock.yaml`。操作台使用域内 `rt_control_interfaces/srv/RtEnable`。
- 删除后的精简操作台不恢复笛卡尔 Action、Mink、Rolling 发送扩展、位姿库、序列执行或 18141 接收器。
- 真空写操作仅允许显式 `--vacuum-ros`，不再读取 `~/.local/bin/vacuum` 或 `--vacuum-script`；旧主机文件不因本迁移删除。
- 操作台继续作为独立 Web 进程构建和运行，不进入 RT 控制循环；模型显示由部署参数指向已安装的 `robot_description`，控制模型由运行中的 controller_manager 提供。

## 构建与验证

- YomkServerPy 2.6.5 由根 `runtime.repos` 固定 SHA，并由 `tools/build_yomk.py` 构建到显式前缀；CI 和 RT-Control Docker 构建在操作台包之前准备该前缀。
- `tools/arch_check.py` 通过；操作台 ROS 包构建、CTest、Python 和 Node 离线测试通过；迁移未执行现场部署或实机验证。
- 原独立仓库 PR #49 的精简提交在最新 Web main 上解决了 #47/#52 序列功能冲突，保持序列和位姿能力删除；PR 更新后的行为以 Web PR 和本仓库提交为准。

## 结论

F1：操作台源码、构建入口和发布依赖重新归入 `robot_driver`；源码不再在 `robot_operator_web` 独立维护。原 `integration-20261116-02` 保留为历史拆仓证据，不再作为当前架构事实。
F2：Yomk 删除不属于本迁移范围，后续单独结构 PR 处理。
F3：本记录不授权合并以外的现场操作、部署、控制栈重启或设备写入。
