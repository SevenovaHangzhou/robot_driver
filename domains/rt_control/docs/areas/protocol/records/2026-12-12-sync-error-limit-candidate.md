---
id: protocol-20261212-01
area: protocol
title: 同步错误上限启动配置候选与部署前置条件
date: 2026-12-12
type: fix
trigger: ELECTRI-282 / robot_driver#407，用户要求降低短暂同步中断导致的误停
commits: [bugfix/sync-error-limit]
env: native
risk: T0
writes: { reset: no, enable: no, motion: no, plc: no }
verified: UNVERIFIED
evidence: []
supersedes: []
related: []
---

## 背景

任务：[ELECTRI-282](https://linear.app/sevenova/issue/ELECTRI-282)、[GitHub #407](https://github.com/SevenovaHangzhou/robot_driver/issues/407)。
目标为统一约 6 ms 的同步容错。讨论中将计数值 18 作为候选，但尚未取得各安装固件的
计数增减、触发边界和时间映射证据；不得将 `0x10F1:02=18` 声明为已验证的 6 ms 容忍。

## 改动

- 五份 ZeroErr profile 从“不写同步错误上限”变为启动写 `0x10F1:02`、uint16、18。
  V3-DOC-2026-016 ESI 支持类型与可写性；历史读回不代表当前实机值。
- 通益 XMC profile 同样加入该候选写入。PP 渲染保留它并追加原有 0x6083/0x6084；
  CSP 路径保留 profile 的同步设置。V3-DOC-2026-023 ESI 支持 uint16/rw。
- `TongyiPpSlave` 允许可选的唯一 0x10F1:02 uint16 正值，同时仍要求两个 PP 加减速对象，
  拒绝重复、错误类型/子索引/范围，不改变 PDO 与运行时运动逻辑。
- 力传感器渲染器仅允许可选的一个 0x10F1:02 uint16 启动对象，保留原 PDO 和固定零输出限制。
  P140000100 整机候选新增计数 18，原始台架不写。2026-12-12 14:10 PREOP 只读：
  位置 1、18、26 原值 4；11–17、19–25 原值 10，均声明 uint16 rw。2 无字典条目且上传失败。
  补齐蓝点后整机、腕力、头部与升降定向组合测试 36 passed。
- Kinco profile 不改；其本地 ESI 中未找到该对象。此次不改过程数据看门狗。

## 验证

本地隔离 native 工作区，基线 6b7ff4b4；未部署、未写现场 SDO。

- 26 包构建通过；IgH 用户态库来自既有临时开发前缀，未改变宿主配置。
- 组合器基线 287 passed；修改后 303 passed（新增 16 项力传感器白名单用例）。
  升降 CSP 补充断言另跑 2 passed；ZeroErr 定向组合 45 passed；通益组合 6 passed。
- 通益插件 9 项 C++ 测试通过，包含新白名单和错误类型、重复、范围及必要 PP 对象缺失拒绝。
- `tools/quality_gate.sh` 通过：186 passed / 11 skipped，架构门禁通过。
- `tools/arch_check.py compose --against origin/main --json` 报 215 项 COMPOSE-2：
  210 个 ZeroErr、3 个通益和 2 个整机蓝点配置 产物首处差异为新增 SDO；这是有意行为差异，
  不是“组合产物零差异”通过。未出现其他类别的门禁错误。
- 完整 hw_ethercat 套件未全绿：CspTorqueOffset 的 3 项测试失败，
  从未修改的 HEAD 导出相同包、单独构建复跑后同样失败；不在本次扩大修复范围。
- 未验证：计数至时间换算、实际写入、重启持久性和 T3/T4。

本记录不授权使能或运动。

## 结论与冻结事实

无新增硬件冻结事实。当前是未部署的软件候选，不能用于宣称已实现 6 ms 容错。

## 遗留

取得厂家对同步计数机制的确认，明确最终原始计数值后更新本记录与 profile。全套插件测试的既有失败需另行处理。
