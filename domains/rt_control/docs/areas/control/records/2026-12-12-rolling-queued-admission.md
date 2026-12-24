---
id: control-20261212-01
area: control
title: Rolling 队列接收序号与准入序号分离
date: 2026-12-12
type: fix
trigger: SEV-72 / robot_driver#250，PR#395 固定提交 5181269e 的两项 P2 评审
commits: [feature/rolling-pr-three-step]
env: native
risk: T0
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence: []
supersedes: []
related: []
---

## 背景

后到的单点或超容量请求在入口被拒绝时，会推进 worker 使用的准入序号，
使先到、仍在 FIFO 中的合法请求被误判为 STALE_SEQUENCE。
此外，接收队列满时，旧 epoch 请求会先清空当前输入并取消预填候选，之后才返回 WRONG_EPOCH。
本次仅修复这两条接收路径，任务关联 [SEV-72](https://linear.app/sevenova/issue/SEV-72/v3-rolling-接口-适配)、[GitHub #250](https://github.com/SevenovaHangzhou/robot_driver/issues/250)。

## 改动

- 非实时入口拥有独立的接收序号；worker 的准入序号仅由 FIFO 消费和已有溢出标记推进。
  大小错误仍立即拒绝且不能复用原序号，但不会使之前排队的合法输入过期。
- epoch 和接收序号在容量判断前校验；旧 epoch、重复或倒序请求不占容量，
  不覆盖溢出标记，也不清输入或取消预填候选。
- 生命周期同步同时复位两个序号。保留当前 epoch 新请求真正溢出时的既有处理策略。
- 不改变 ROS 消息、依赖锁、配置预算、RT 执行及停车算法。

## 验证

ROS 2 Humble 原生隔离工作区，ROS_DOMAIN_ID=230，无现场控制操作。

- 原提交 5181269e：新增前四类用例在 sync/async 下共 8 项均复现失败。
- 修复后：上述 8 项定向回归通过；另加 sync/async 重新激活复位用例，共新增 10 项。
- colcon 正常重建安装 12 包通过；Rolling、插值、流水线、客户端共 22 个 CTest 目标通过。
  Rolling 内部 GTest 共 176 项，0 失败、0 跳过，包含生命周期和 RT 无分配回归。
- 范围测试选中 ctrl_rolling_trajectory、integ_bringup 两包；补建后者，4 个 CTest 目标、
  内部 29 项用例通过。`tools/run_scoped_tests.sh --base 5181269e` 通过：
  COLCON_DEFAULTS_FILE 指定已构建的隔离前缀和同两包的发现范围，未跳过用例。
  默认全仓发现会要求未安装的整栈运行依赖，本轮没有据此宣称整栈已验证。
- `tools/quality_gate.sh` 通过（186 passed / 11 skipped）；clang-format 14 与 diff 检查通过。
- 日志位于本任务隔离目录 pr-three-step-20261210：`review-p2-baseline-regression.log`、
  `review-p2-rolling-3-*.log`、`review-p2-bringup-ctest.log`、
  `review-p2-scoped-isolated-tests.log`、`quality-review-p2.log`。

本记录不授权使能或运动。

## 结论与冻结事实

无新增硬件冻结事实。

## 遗留

本轮未做实机、跨域生产者联调及工控机实时性能验证；PR 保持 Draft。
