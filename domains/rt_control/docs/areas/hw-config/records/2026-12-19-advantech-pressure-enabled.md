---
id: hw-config-20261219-01
area: hw-config
title: 研华整机默认开启真空压力采集
date: 2026-12-19
type: fix
trigger: ELECTRI-303
commits: [bugfix/advantech-pressure-enabled]
env: native
risk: T0
writes: { reset: no, enable: no, motion: no, plc: no }
verified: UNVERIFIED
evidence: []
supersedes: []
related: [peripheral-control-20261210-01, peripheral-control-20261212-01]
---

## 背景

研华整机在 2026-12-18 切换到 `006ef666` 时，安装目录沿用了现场已开启的压力采集。台套源码仍保留模拟量模块停用期间的设置，重新构建会关闭压力反馈，普通停泵也会因无法确认释放而被拒绝。

## 决定

`Alfa_V3-Advantech-01` 的 `plc_io_advantech.yaml` 默认设置 `pressure_system.configured=true`。保留[左右 4–20 mA 标定](../../peripheral-control/records/2026-12-10-advantech-vacuum-4-20ma.md)、[双泵映射](../../peripheral-control/records/2026-12-12-paired-vacuum-pumps.md)和原有停泵保护。后续部署无需再单独覆盖此开关。

## 验证

整机组合测试检查生成的 PLC 参数。实机模式生成的 `peripherals/plc_io_modbus.yaml` 与 12 月 18 日部署留存的配置逐字节一致。未在本次变更中验证现场读数、通信或泵阀动作。
