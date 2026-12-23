---
id: peripheral-control-20261222-01
area: peripheral-control
title: 电池 Key 改为仅由断开和已更换按钮切换
date: 2026-12-22
type: fix
trigger: 用户要求电池 Key 只在点击断开和已更换时切换，取消启动及轮询自动纠正
commits: [bugfix/battery-key-click-only]
env: native
risk: T0
writes: {reset: no, enable: no, motion: no, plc: no}
verified: UNVERIFIED
evidence: []
supersedes: [peripheral-control-20261220-01]
related: [ELECTRI-270]
---

## 背景

当前电池 Key 逻辑在 PLC 轮询中周期性读取并纠正 DO 电平。用户要求电平只由操作台的断开和已更换按钮改变。

## 改动

`periph_plc_io` 删除轮询路径中的 `sync_battery_keys()` 调用。启动和普通 PLC 输入轮询不再写电池 Key 输出。

保留以下服务行为：

- `power_off` 持久化停止放电锁存，写对应 DO=1 并回读确认。
- `replaced` 清除停止放电锁存，写对应 DO=0 并回读确认。
- 两块电池不能同时处于停止放电锁存状态。
- 写入或回读失败时保留原有保守锁存状态。

配置注释同步说明轮询不会重写电池 Key。

## 验证

已执行：

- `colcon build --packages-up-to periph_plc_io --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Debug`
- `git diff --check`

构建通过。直接运行 `test_battery_key_node.py` 时，当前本机 ROS 2 服务回环环境第一次 `Trigger` 调用在 10 秒内未返回，因此节点集成测试未完成。

本记录不授权使能或运动。

## 结论与冻结事实

- F1：电池 Key 普通轮询不再写入或纠正 DO 电平。
- F2：电池 Key 只有 `power_off` 和 `replaced` 服务会发起 DO 写入。
- F3：本次修改未执行现场 PLC 写入或实机验证。

## 遗留

需要在隔离的 ROS 2 测试环境中重新运行 `test_battery_key_node.py`，再进行现场只读确认和经过单独授权的 PLC 功能验证。
