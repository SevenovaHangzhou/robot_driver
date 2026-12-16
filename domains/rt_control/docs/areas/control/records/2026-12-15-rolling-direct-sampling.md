---
id: control-20261215-01
area: control
title: Rolling 执行器直接采样，恢复有限源容量及主干接口
date: 2026-12-15
type: corrective
trigger: SEV-72，robot_driver PR 395 评审及高密度 final 轨迹回放
commits: [feature/rolling-pr-three-step]
env: native
risk: T0
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence: []
supersedes: [arm-control-20261210-03]
related: [control-20261212-01]
---

## 背景

旧候选 517895fd 的研华配置每轮最多生产 8 个窗口，而 400 ms 内的 4096 个
原始区间平均需要 10.24 个窗口/ms。桌面夹具中同一 4097 点 final 轨迹
5 次均先接受后 STOP_INTERNAL。原测试提高过生产预算，不能说明研华策略可用。

## 改动

- 保留无 ROS 的 RollingExecution，直接按执行时刻采样原三次曲线。
  删除接收环、同步和异步生产、就绪环、队列版本槽及两个实验包。
- 使用与主干一致的 c21d4075 公共接口，固定 15 轴，每批最多 256 点。
  研华 buffer_capacity 从候选的 0 恢复为 64，容量包含保留前缀与新批。
  源容量必须明确且至少为 2。无界接口不作为本次驱动依赖。
- 拒绝错误 epoch、旧序号、超容量及无效候选时保留已接受的轨迹。
  直接路径仍检查最新替换边界；沿用主线的 jerk、分组停车与位置守卫。

## 验证

ROS 2 Humble 原生独立构建。分别使用锁定接口和独立的扩容接口
fb44c678 构建 ctrl_rolling_trajectory；两次 ctest --output-on-failure
均为 10/10 个目标通过。包含丢流、停车、重启、接管、拒绝后继续、
生命周期、控制器互斥、稠密轨迹和实时路径内存分配回归。

另用内存关节接口回放 15 轴、提前 120 ms、持续 400 ms 的单批三次轨迹，
按 1 ms 墙钟节拍调用 update，固定传入 1 ms 周期。每组 5 次独立进程，
同时要求 ACCEPTED、HOLDING、STOP_COMPLETED、到点且 update 无错误：

| 消息 / 源容量 | 单批点数 | 完成 |
|---|---|---|
| 主干 / 64 | 21、64 | 10/10 |
| 扩容实验 / 4097 | 21、3001、4097 | 15/15 |

使用安装目录的 schema 运行 integ_composer 测试 307 项通过。
tools/arch_check.py compose --against origin/main：31 个组合未变。
夹具不包含 DDS 传输或实际伺服；本轮未做网页、仿真动力学或实机复测。

本记录不授权使能或运动。

## 结论与冻结事实

无新增冻结事实。

## 遗留

协议扩容仍需独立确认生产输入、内存预算、接口版本与成套迁移。
实验输入规模不是默认部署容量或工控机最坏时序承诺。
