---
id: platform-20261208-02
area: platform
title: 研华宿主固定 kernel.timer_migration=0，RT 定时器留在隔离核 CPU6
date: 2026-12-08
type: fix
trigger: ELECTRI-268；用户 2026-12-08 要求固定
commits: [bugfix/advantech-timer-migration]
env: native
risk: T2
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence:
  - 研华 ~/Robot_sev/runtime/navmon/rtblock-20261208-151949（timer_migration=1，导航启动）
  - 研华 ~/Robot_sev/runtime/navmon/rtblock-20261208-152744（timer_migration=0，导航启动）
supersedes: []
related: [ELECTRI-266]
---

## 背景

研华 `isolcpus=domain,managed_irq,6,7`、`nohz_full=6,7`、`kernel.timer_migration=1`。导航启动期间 RT 主循环
丢周期，15:12:25 一次连丢 4 周期后升降轴等从站报 0x001A。ftrace 显示 RT 线程的 `clock_nanosleep` 定时器
99.9% 在 CPU0 到期后跨核唤醒 CPU6。

## 改动

- 新增 `hostsetup/advantech-rt-sysctl.conf`：`kernel.timer_migration = 0`，安装为
  `/etc/sysctl.d/60-rt-control-timer-migration.conf`。
- `hostsetup/README.md`：安装与检查命令。
- 未改 `hostsetup/verify-host.sh`：该脚本针对另一台主机（RT 核 CPU14）硬编码，研华不适用。

## 验证

研华 T2 只读 ftrace（`rt_block_trace.py`，各 180 s，期间启动导航）：

| 项目 | timer_migration=1 | timer_migration=0 |
| --- | --- | --- |
| 唤醒 RT 的 CPU | CPU0 179,967 / 180,204 | CPU6 180,101 / 180,321 |
| 导航启动期间最长睡眠 | 1.318 ms | 0.980 ms |
| 唤醒到上 CPU 延迟 | 最大 14 µs | — |

0 时仍有 1 周期 overrun，原因为生命周期全局锁（ELECTRI-266），与本项无关。

未验证：按本文件安装到 `/etc/sysctl.d/` 后重启保持为 0（用户 2026-12-08 已手动设 0；此前一次重启后恢复为 1）。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 研华 `nohz_full` 隔离核上的 RT 定时器需 `kernel.timer_migration=0` 才在本核到期；为 1 时由 CPU0 负载决定 RT 唤醒延迟。

## 遗留

- 安装后重启复查；`cpu6-min-frequency.service` 等研华宿主配置尚未纳入仓库。
