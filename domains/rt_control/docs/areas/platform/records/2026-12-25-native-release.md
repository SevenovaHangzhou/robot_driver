---
id: platform-20261225-01
area: platform
title: 生产退役 Docker，原生制品与证据取代镜像门禁
date: 2026-12-25
type: decision
trigger: ELECTRI-313，用户确认 D-004 退役整个生产 Docker 方案，保留 CI 容器
commits: [feature/arch-native-release]
env: native
risk: T0
writes: { reset: no, enable: no, motion: no, plc: no }
verified: UNVERIFIED
evidence: []
supersedes: ["governance-20260915-01#F2", "platform-20261014-01#F2"]
related: [D-004, BQ-148, TC-ST-04, TC-ST-05, TC-RO-04]
---

## 背景

D-004 只取代生产容器专属的封装与证据要求。原发布资产可在 `fcedcfc2` 追溯；历史记录、源码与发布分离、CI 基础镜像保持。

## 改动

移除生产镜像、Compose、包装器和宿主 Docker 安装/验收前提。保留 CI 和原生部署使用的上游与补丁。
按[原生门禁](../../../../testing/native-release.md)从选定 SHA 构建独立安装，清单绑定模型、接口、台套、IgH、运行依赖与组合制品；
复核无硬件、Mock 启停、权限与回滚证据。依赖实际版本取代镜像标签，仍要求 jsonschema 3.2.x，不锁 apt 修订号。

## 验证

T0：`tools/quality_gate.sh`（补齐冻结依赖后 231 项工具测试通过），`tools/release_test_runner.py validate`（33 个用例），
`tools/arch_check.py compose --against origin/main`（31 种组合一致）。独立测试夹具验证清单漂移和缺证拒绝，
真实信号包装器配合隔离的命令替身验证退出顺序及失败标记，不是 ROS 全图或实机验收。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 生产只用原生候选；CI 容器不作为交付物，不要求生产主机安装 Docker。
- F2: 原生安装、依赖和配套验证证据必须绑定同一候选，缺项、漂移或有序退出未确认不得放行。
- F3: 生产使用安装后的 `rt_control_start`，保持 CPU、权限、有序停机、T0–T4 与人工授权边界。

## 遗留

未封装实际生产候选、未执行全图 Mock 或现场 T2–T4、未部署或切换现场版本；旧环境不得因此自动卸载或重启。
