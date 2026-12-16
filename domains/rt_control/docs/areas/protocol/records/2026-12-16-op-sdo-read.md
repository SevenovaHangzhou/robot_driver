---
id: protocol-20261216-01
area: protocol
title: 正常 OP 允许外部工具按需读取 SDO
date: 2026-12-16
type: feature
trigger: ELECTRI-300
commits: [feature/op-sdo-read]
env: native
risk: T1
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence: []
supersedes: ["ecat-axes-20260912-01#F2"]
related: [ecat-axes-20260912-01]
---

## 背景

原先为避免 X503 运行期邮箱异常，主站全局拒绝非 PREOP 的 CoE 请求，也挡住了驱动使能期间的诊断。仅替代旧记录 F2 的全局拒绝规则，保留原现场证据。

## 改动

IgH `0003-op-sdo-read.patch` 在传输入口和上传报文准备时核对从站状态、外部请求身份与方向，覆盖首包、分段及其重试。驱动使能位不参与判断。外部指从站状态机当前处理的外部请求，不按进程名鉴权，也不限制调用频率。工具没有缓存字典时需根据设备资料指定 `--type`。宿主与镜像同步补丁身份；仅换用户态工具不能改变旧内核模块的策略。

## 验证

冻结 IgH `2f7f884f1c7d377c02a7d627eb06512126a0e50e` 顺序检查并应用四个补丁，`make -s -j4 CC=gcc-11 all modules` 在 5.15.0-160-generic 头文件下通过。`python3 -m pytest -q tools/tests/test_coe_sdo_policy.py` 分别从补丁和 `IGH_COE_SOURCE_ROOT` 指定的已打补丁源码提取 C 函数，模拟数据报，两次各 9 组通过。未加载模块，未验证目标实时内核及设备。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 所有从站含 X503 在无错误标志的 OP 仅允许外部 SDO upload；正常 PREOP 行为不变，SDO download、内部请求和自动字典仍限正常 PREOP。
- F2: 外部诊断不更新 X503 初始化快照，不新增轮询；运行期力数据仍走 PDO。

## 遗留

X503 曾返回错误子索引、协议错误并出现邮箱卡满。放行不保证从站支持读取。现场另行授权后需核对返回值、邮箱恢复、工作计数器和控制周期抖动；未验证前不得据此认定使能期间读取稳定。
