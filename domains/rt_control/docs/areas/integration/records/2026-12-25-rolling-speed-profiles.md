---
id: integration-20261225-01
area: integration
title: 底盘 Rolling P1 按档生成并校验启动制品
date: 2026-12-25
type: feature
trigger: ELECTRI-295 / robot_driver #431 / 用户要求比较四档工作节奏
commits: [feature/swerve-timeline-main]
env: native
risk: T0
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence:
  - src/rt_control/integ_composer/test/test_chassis.py
  - src/rt_control/integ_composer/test/test_artifact_and_sources.py
  - src/rt_control/integ_bringup/test/test_scope_lifecycle.py
supersedes: []
related: [chassis-control-20261220-01]
---

## 背景

按一次配置、停机换档的方式比较整车节拍；不在运行中修改限值，不复制四份整机配置源。

## 改动

`ctrl_swerve/config/trajectory.draft.yaml` 的候选角速度从 1.0 调到 1.5 rad/s，等效 jerk 从 1.0 调到 4.0 m/s³，作为第 4 档和未选档的基础策略。`trajectory.speeds.yaml` 给出三组较低上限。首版慢档角加速度按速度比例平方取 0.25 rad/s² 时，规划器在 0.75 rad/s 纯旋转上无法满足原停车时长预算；改按速度比例取 0.5 rad/s²。未改变停车算法。

组合器只允许调整机型声明的十个参数。按档号写入 `artifact.yaml` 的选择信息，启动时核对，不重新计算。开发环境原本以符号链接安装控制器配置，组合器拒绝读取包外目标；改为复制所需 YAML，保留路径边界。使用方法见 [组合器说明](../../../../../../src/rt_control/integ_composer/README.md)。

## 验证

- 本地 Humble Release，`colcon test` 覆盖控制器、轮观测、使能、机型、组合与启动六包，777 项通过。16 组机型/作用域校验通过。
- 使用安装后的 `compose_artifact --speed-profile all` 分别生成真实硬件配置与 Mock 配置。比对未选档基线，除档位和输出目录外仅白名单数值变化。启动入口的 4 组匹配和 16 组漏填/错档在总线锁之前离线核对。
- 用 C++ 规划、准入和执行器按 1 ms 从静止回放每档直行上限、纯旋转上限和两项各 40% 的组合请求，12/12 到期制动后保持。不是实机停车能力证明。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 显式选档的制品与其档号绑定。未选档的原入口不使用分档表，普通速度模式不接受选档。
- F2: 不通过选档改变时钟确认、停车阈值、独立制动限值、标定或硬件绑定。

## 遗留

导航及测试工具须锁定同一 P1 接口并重编。操作台和脚本使用主线域内使能类型。部署、现场启动适配、带载跟随与停车验收未执行。
