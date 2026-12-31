---
id: integration-20261229-04
area: integration
title: 操作台状态页异常读数、头部查询和控制权修复
date: 2026-12-29
type: fix
trigger: ELECTRI-319
commits: [bugfix/operator-head-status]
env: native
risk: T0
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence: []
supersedes: []
related: [ELECTRI-200, ELECTRI-319]
---

## 背景

传感器出现非有限值时，浏览器无法解析整帧状态数据。头部模型查询丢失响应后关节一直为空；同一登录持有双臂控制权时，头部和底盘页不能使能或复位。头部区的使能按钮与整机使能重复，已使能时仍可点。

## 改动

`integ_operator_web`：

- 状态页区分超声波无目标、无效和过期读数，不再输出非有限值。
- 头部的两个模型查询共用一个 3 s 超时的请求，超时重试，忽略迟到响应；页面区分模型未就绪和反馈超时。
- 同一登录持有空闲的双臂控制权时，头部和底盘页可使能、复位，双臂控制权保留。
- 头部区去掉单独的使能、失能和复位按钮，显示整机使能状态。

## 验证

已验证（T0）：`colcon test --packages-select integ_operator_web` 481 项、`node --test test/*.mjs` 26 项通过。

未验证：浏览器外观、现场丢包时的头部恢复、多人同时登录时的控制权。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: 状态页的单个异常读数不影响其余数据。
- F2: 头部区只显示整机使能状态，不提供单独的使能入口。
