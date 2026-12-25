# RT-Control 发布前测试体系

本目录是 RT-Control 发布前测试用例的事实源：`README.md` 定义分层、分类、用例
schema 和发布门禁映射；`cases/` 按分类存放用例，运行器见下文。

`V0.10` 用例与 baseline 含旧履带/旧主机的历史命令和参数，不能直接当作当前 V3 操作步骤。
退役指南的 `traces` 指向 Git 历史，仅用于追溯原判据。执行前必须按当前源码、台套事实与
根 [AGENTS.md](../../../AGENTS.md) 的授权要求核对适用性；本文分级定义不构成硬件授权。

体系设计背景与裁决见
[governance-20260813-02](../docs/areas-archive/governance/records/2026-08-13-test-case-catalog-v1.md)；
Linear 任务：ELECTRI-74。

## V3 发布前先复核

生产改用[原生候选门禁](native-release.md)（D-004）。`native --record` 只登记清单；`native --evidence-dir` 重算身份并检查证据，不能替代实际 T0–T4 验收。

`python3 tools/release_test_runner.py inventory` 只输出目录元数据和 `traces`，含退役条目，不连接设备、不生成执行卡、不判定验收。`plan --gate v010` 是历史筛选，不是 V3 清单。`covers` 命中只提示复核，不能触发现场操作。

1. 先确认候选版本、机型、台套和作用域。对照 [配置归属](../docs/areas/hw-config/README.md)、[领域记录](../docs/areas/README.md) 与目标台套部署数据，不从旧用例抄参数。
2. 逐项核对下表。记录适用性、现行判据来源及候选版本证据；范围不明或无可比证据时写 `UNVERIFIED`，由责任人裁决。`planned`、`blocked` 是缺口，`retired` 仅追溯。
3. 按风险等级与授权执行适用验证。离线包测试不代替全图 Mock、目标机时序或现场验收。实机结果按 [AGENTS.md](../../../AGENTS.md) 回填[现场时间线](../PROGRESS.md)。

| 历史条目（省略 `TC-`） | V3 复核重点 |
| --- | --- |
| ST-01、02、04、05 | 对照当前[质量门禁与包测试](../../../tools/README.md)、依赖锁和发布身份。ST-02 的历史包数不是现行覆盖标准；ST-03 已退役。 |
| RO-01～04、06、07 | 对照当前接口、启动作用域和原生候选验证全图；RO-03、04 仍为计划项，RO-07 的履带心跳不能证明舵轮链路；RO-05 已退役。 |
| LC-01～06 | 核对主机、控制器组合、分组与生命周期。旧 14 轴批次不能套到其他作用域；LC-06 仍为计划项。 |
| FM-01～04 | 按候选运动组、底盘类型和外设配置复核；旧履带用例 FM-02 不能替代舵轮验证。FM-04 为计划项。 |
| RT-01～04、LS-01～02 | 核对目标主机、隔离核、负载、观测窗口及台套。旧主机基线不可直接比较，静置与带载结论不可互代。 |
| AR-01～05 | AR-03 为阻塞项，其余为计划项。对应故障的程序级测试不等于现场恢复证据。 |

`status: automated` 表示存在自动化流程，不等于配置了 runner 的 `auto`，更不代表执行通过或获授权。ST-02 由构建流程验证；ST-01、RT-04 有 `auto` 字段，其中 RT-04 含历史 CPU 选择，须先核实目标机，不能直接批量执行。

## 风险分层：授权边界决定层级

本表也是根 `AGENTS.md` §6 验证分级和开发记录 `risk` 字段的唯一定义（用户 2026-11-07 统一为 T0–T4）。

分层沿用根 [AGENTS.md](../../../AGENTS.md) 第 5–6 节的硬件授权和验证要求，不新设授权：

| 层级 | 内容 | 允许的写动作 | 执行方式 |
| --- | --- | --- | --- |
| T0 | 静态：门禁、构建、包测试、语义比对、发布身份 | 无（不启动 ROS 进程） | CI 全自动 |
| T1 | Mock 运行：`use_mock_hardware:=true` 全图与契约探测 | 无（不碰任何总线） | CI 全自动 |
| T2 | 实机只读：总线观测、cyclictest、诊断快照 | 无（不 reset/enable/运动/写 PLC） | 目标机自动脚本 |
| T3 | 生命周期：启动、reset、enable、disable、停机、断电恢复 | 写控制字，不产生运动 | 现场人工授权执行 |
| T4 | 功能运动：FJT、底盘、真空/PLC 输出、长稳带载 | 真实运动与 PLC 写 | 现场人工授权执行 |

按根 [AGENTS.md](../../../AGENTS.md) 第 5 节查看已有状态和日志属于普通只读诊断，无需另行授权。
仅凭这类观察不能判定 T2 通过。任务范围内的维护权限不改变用例分级、前提和允许的写动作；例如 T2 不允许写 SDO。

**发布门禁的自动部分只到 T2**。T3/T4 由现场人员按用例的 `entry` 亲自完成确认，
再由操作台或按 [AGENTS.md](../../../AGENTS.md) 第 5 节指定的 Agent 单独执行获授权动作，结果与证据回填报告。
指定 Agent 不扩大 runner 的自动执行范围；任何自动化不得替人完成确认输入。

## 测试分类与用例文件

| 分类 | 文件 | 主要层级 |
| --- | --- | --- |
| 静态 | [cases/static.yaml](cases/static.yaml) | T0 |
| 只读运行 | [cases/readonly-runtime.yaml](cases/readonly-runtime.yaml) | T1/T2 |
| 生命周期 | [cases/lifecycle.yaml](cases/lifecycle.yaml) | T2/T3 |
| 功能运动 | [cases/motion.yaml](cases/motion.yaml) | T4 |
| 实时性能 | [cases/realtime-perf.yaml](cases/realtime-perf.yaml) | T2 |
| 长稳 | [cases/endurance.yaml](cases/endurance.yaml) | T2/T4 |
| 异常恢复 | [cases/recovery.yaml](cases/recovery.yaml) | T2/T3 |

用例 ID：`TC-<分类码>-<两位序号>`，分类码 ST/RO/LC/FM/RT/LS/AR 与上表一一对应。
ID 一经使用不复用；用例作废保留条目并置 `status: retired`。

## 用例字段（schema）

每个用例必含以下字段；`TBD` 表示事实未裁决，禁止填"合理默认值"：

```yaml
- id: TC-XX-00            # 用例 ID
  title: 一句话标题
  purpose: 目的与证明目标
  area: 七功能区之一        # 与 docs/areas/ 一致，增量执行按此分组
  risk: T0..T4
  writes: { reset: no, enable: no, motion: no, plc: no }   # 四个授权位
  env: native   # 当前生产仅原生；历史记录保留原环境
  covers: [路径 glob]       # 改动触发范围（scope resolver 依据）
  traces: [记录坐标/BQ/契约文档]  # 追溯：<记录id>#F<n>、BQ-xxx、权威文档路径
  preconditions: 前置条件与设备状态
  entry: 精确命令或自动化入口（多行）
  pass: [量化判据列表]      # 全部满足为 PASS
  evidence: 必须采集的证据及路径约定
  cleanup: 回滚/清理方法
  status: automated | manual | planned | blocked | retired
  v010_gate: run | reference | no   # V0.10 门禁：执行 / 引用历史证据 / 不要求
```

判据里引用权威文档（如 vendored `robot_interfaces/contract/views/rt_control.md`）时，以文档
为准，用例不复制其内容——避免第二事实源。

可选字段 `auto: <单条 shell 命令>`：声明该用例可被 runner 自动执行（退出码 0 即
PASS，输出归档为证据）。**runner 只会自动执行 risk ∈ {T0,T1,T2} 且 writes 四位
全 no 的用例**；对不满足条件的用例声明 `auto` 会被 runner 拒绝执行——这是测试
体系自身的安全边界。

## Runner

入口：`tools/release_test_runner.py`（子命令 `validate` / `inventory` / `plan` / `identity` /
`run` / `delta`）。典型用法：

```bash
# 校验用例目录 schema
python3 tools/release_test_runner.py validate

# V0.10 门禁选集 + 生成 T3/T4 人工执行卡
python3 tools/release_test_runner.py plan --gate v010 --cards cards.md

# 源码身份预检；制品身份须另走 native 命令
python3 tools/release_test_runner.py identity

# 仅合并历史结果并产出报告，不执行 auto；缺少证据为 UNVERIFIED
python3 tools/release_test_runner.py run --gate v010 \
  --results-dir results/ --out report.json --summary summary.md

# 候选指标 vs baseline
python3 tools/release_test_runner.py delta \
  --baseline domains/rt_control/testing/baselines/v0.yaml --candidate metrics.yaml
```

人工结果回填约定：`results/<用例ID>.yaml`，字段 `status`（PASS/FAIL/UNVERIFIED）、
`evidence`（路径列表）、`operator`、`date`、`notes`；`v010_gate: reference` 的用例
必须附 `reference.record`（历史记录坐标）与 `reference.commit`。runner 绝不代替
现场人员输入任何硬件授权确认短语。

## 报告三态与 V0.10 最小门禁

报告状态只有 PASS / FAIL / **UNVERIFIED**；没有证据的结论一律 UNVERIFIED，
不得从源码检查推导运行结论。V0.10 最小门禁 = 所有 `v010_gate: run` 用例在冻结
候选 commit 上执行通过 + 所有 `v010_gate: reference` 用例给出被引用历史记录的
坐标及其 commit 与候选的差异说明（差异超出冻结范围则记 UNVERIFIED）。

历史报告头记录源码、公共契约、vendor 和 IgH 身份；有身份异常或无门禁用例不能 PASS。
原生候选另外归档 TC-ST-04 清单、哈希、依赖与复核结果，历史报告不能代替原生门禁。

## Baseline

[历史基线 v0](baselines/v0.yaml) 对应当时记录的主机和 180 秒性能窗口，不是所有 V3 台套的默认基线。
该基线未登记完整的 cyclictest 结果（BQ-105）；已退役 alfa-two 主机的记录不得补作其他主机的证据。
新主机须按相同口径独立验证并新增基线版本，保留原始记录。仅对可比的测量结果计算 delta。
delta 判定阈值已由 BQ-134 裁决，固化于 [thresholds.yaml](thresholds.yaml)。

## 用例功能区归属

用例area使用protocol、hw-config、integration、control、peripheral-control、infra、platform。按covers资产主责分配；跨包诊断/组合归integration，全域构建/时序/长稳门禁归platform。历史用例保留ID、covers、风险层级、授权位及命令，不借本次重划改变验收。
