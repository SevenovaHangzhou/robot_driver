---
id: arm-control-20261210-01
area: arm-control
title: PR集成基线上的Rolling停车时长保守舍入
date: 2026-12-10
type: fix
trigger: SEV-72 / GitHub robot_driver#250 / 用户授权三步本地提交
commits: [feature/rolling-pr-three-step]
env: native
risk: T0
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence: []
supersedes: []
related: [SEV-72, "robot_driver#250", "robot_driver#387", "robot_driver#388"]
---

## 背景

以 #388 (`4d71a5e1`) 与 #387 (`1fa6be5e`) 的本地集成提交为基线。
Rolling 的独立停车使用 `v / a` 求时长，再用 `v / T` 校验减速度；
浮点反算可能超过限值一个 ULP，使原本合规的停车被拒绝。本步骤保持14轴和256点接口。

## 改动

准入、实时停车与停车时域估计共用保守时长计算：必要时用 `nextafter` 向外取整，
同步时长再向外取一个可表示值；零速仍立即保持。纳秒表示向上取整。
保持原有位置/速度/加速度/停车限位检查，不增加比较容差或改变减速度配置。
增加正反向小数减速度、混合轴随机样本、限位拒绝与超时至HOLDING的回归测试。

## 验证

本机 ROS 2 Humble，已依次检查并应用两个PR的完整上游补丁链（25个补丁），
从源码重建包含生命周期缓存ABI的 ros2_control，未复用旧控制器二进制。
`run_build.py rolling-1` 构建成功，Rolling 8个CTest目标全部通过，
包含 `TimeoutAtFractionalVelocityReachesHoldingWithoutUpdateErrors` 控制器回归。
构建脚本与原始日志保存在本任务工作区的 `pr-three-step-20261210/`。
本轮未执行仿真、现场运动或工控机部署，结果不代表生产验收。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 停车的数值修复延长时长，不放宽减速度和限位约束。
- F2: #388 的JTC取消制动与Rolling的独立停车实现各自保留。

## 遗留

后续提交迁移固定15轴接口，再迁移执行器与有界队列。生产者与消费者统一接口SHA后方可部署。
