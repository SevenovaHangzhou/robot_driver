---
id: chassis-control-20261218-03
area: chassis-control
title: 舵轮滚动时间轴按已安装版本替换后缀
date: 2026-12-18
type: feature
trigger: ELECTRI-295，用户要求精简接口后实现单一轨迹映像
commits: [feature/swerve-timeline]
env: native
risk: T0
writes: {reset: no, enable: no, motion: no, plc: no}
verified: UNVERIFIED
evidence: []
supersedes: []
related: [ELECTRI-295, "robot_driver#431", chassis-control-20261218-02]
---

## 背景

[滚动更新](https://linear.app/sevenova/issue/ELECTRI-295) 要求导航可以在上一条轨迹启动前持续修改未来。电控与导航通过原端点同步采用 [#431](https://github.com/SevenovaHangzhou/robot_driver/issues/431) 的安装确认方案。

## 改动

接口锁更新至 `023bc3a1545ddb5da7c11e04b09a13d88701160a`。`base_revision` 指向已安装时间轴。RT 收到完整候选后复核版本、时刻、当前和预览停车条件，复制到独占映像并发布 `timeline_revision`。该值对应安装成功的命令序号。`active_sequence` 随时钟推进，`staged_sequence` 报告下一交接。一次允许一笔未确认的编辑，拒绝或取消后继续沿用已安装版本。

`Timeline` 按实际保留的多项式段计容量。内部使用 32 段固定空间，可容纳两个完整的 16 段请求，实际未来交接数量取决于前缀占用。合并仅保留当前执行者及之后仍有效的前缀，按交接时刻截断旧段可见范围，保留其原始归一化时长。替换已存在的起点时按其左侧校验接缝。超过容量或提前量超过 750 ms 的编辑整笔拒绝。STOP 优先，冻结已安装几何进行本地制动，取消未来交接并推进 epoch。制动限值不变。

## 验证

ROS Humble 本机隔离工作区运行 `colcon build --symlink-install --packages-up-to <本域全部包>`，54 包构建通过。`colcon test --packages-above ctrl_swerve` 后按包 `colcon test-result`，底盘 247 项、轮速观测 12 项、启动集成 33 项通过。首次单测的故障注入因合并重算包络未命中，首笔安装改为直接使用已准入请求后复验通过。全量 27 包测试中，PLC、急停切换 CycloneDDS 回环后复验通过。`infra_modbus` 的绑定回环重连仍超时，旧二进制可复现，`robot_description` 缺少 yourdfpy 跳过一项。

导航组包与电控准入通过内存传递消息字段，每 50 ms 一笔，模拟延迟 5/35 ms。280/450 ms 固定提前各 20 笔安装并执行，交替提前时每轮 20 笔安装，9 笔被后续编辑覆盖，11 笔执行。独立网关 C++ 测试 9 项和隔离 ROS 回环 1 项通过。50/100/200 ms 三组 CSV 重建的窗口结果和停车回放与基线一致。未测试实机。

本记录不授权使能或运动。

## 结论与冻结事实

没有新增冻结硬件事实。原端点消息布局不兼容，必须同时更新接口、电控、导航和仿真工具。回滚须整体恢复接口 `6cef8778`、电控 `1c7e1caa`、导航 `aac15fa` 和对应配置。

## 遗留

核对真实规划、确认往返时间和最坏段占用，实测目标机实时周期及制动，补齐导航全包和整机验证。发布前解决全量回环测试环境问题，完成双方评审和同窗切换验证。
