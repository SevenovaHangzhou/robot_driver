---
id: platform-20261211-01
area: platform
title: IgH 初始时钟偏移写入阈值 1 ms 改为 100 µs（实验补丁转正式 0004）
date: 2026-12-11
type: decision
trigger: ELECTRI-278；研华 EtherCAT 激活到全 OP 耗时 7.6–36.5 s，IgH 调试日志显示亚毫秒初始偏差未被修正、DC 同步等待最长 5 s 超时
commits: [feature/igh-dc-offset-trigger]
env: native
risk: T3
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence:
  - 研华 ~/Robot_sev/runtime/ecat-startup-debug/kernel-20261211T223718.log（IgH debug 1，一次启动逐从站阶段）
  - 研华 ~/Robot_sev/runtime/igh-dc100（候选源码、构建日志、igh_swap.sh、igh_startup_stats.py、原模块备份）
supersedes: [realtime-host-20260909-01]
related: [ELECTRI-97]
---
## 事实
- F1：IgH `EC_SYSTEM_TIME_TOLERANCE_NS` 为 1 ms 时，研华 27 从站初始偏差 0.15–0.44 ms 均不写入偏移，由从站时钟环慢慢收敛；切 OP 前每个 DC 从站最多等 5 s 达到 10 µs。12-11 22:37 一次启动中升降、1 号转向、两个行走轮各等 1.7–5 s，1 号行走轮 5 s 超时仍差 273 µs。
- F2：最近 21 次启动（原模块）激活到全 OP 7.6–36.5 s，中位 12.1 s，10 次超过 15 s，7 次内核报 “did not sync”。
- F3：候选模块（冻结提交 2f7f884f + 0001/0002/0003 + 100 µs 补丁，ec_master Build ID e885280b4db2c962c5de05305f3e4dbb356d4997）连续 5 次失能启动 7.6/10.0/7.6/10.3/10.1 s，0 次 “did not sync”；运行中各从站 0x092C 偏差全部 < 0.8 µs（中位约 0.2 µs）。各轮启动间隔不同，与基线条件不完全一致。
## 决定
- F4：用户 2026-12-11 决定转为正式：`patches/igh/experimental/0003-dc-offset-trigger-100us.patch` 改为默认补丁 `patches/igh/0004-dc-offset-trigger-100us.patch`，宿主安装、verify-host 与两个 Docker 构建按 0001–0004 顺序应用并记录补丁集；实验目录删除。取代 realtime-host-20260909-01 中“未证实可重复提速、不进入默认安装”的结论。
- F5：10 µs DC 接受条件、5 s 等待上限、PDO、SYNC0 与周期不变。
## 验证
- 偏移函数实际 C 源回归 `test_igh_offset_trigger.py`、`test_igh_offset_pairing.py` 对补丁后 fsm_master.c 通过；本地质量门通过。
- 研华已装候选模块，`/usr/local/share/rt-control/dependency-versions.env` 的补丁集同步为 0001–0004。
- 未验证：使能运行中从站掉线重连时按 100 µs 写入偏移的路径；后续启动统计持续观察。
