---
id: hw-config-20261223-01
area: hw-config
title: 后背相机 rear_camera 固定于 base_link
date: 2026-12-23
type: feature
trigger: ELECTRI-309；用户提供后背相机相对基座的平移与 xyzw 四元数
commits: [feature/sync-rear-camera]
env: native
risk: T0
writes: { reset: no, enable: no, motion: no, plc: no }
verified: UNVERIFIED
evidence: []
supersedes: []
related: [ELECTRI-309, 'robot_driver#457', 'robot_description#44']
---

## 背景

后背相机与基座刚性连接。用户给的是 `base_link` 下的外参，不是 `base_footprint`、升降架或后雷达下的外参。

## 改动

从 [robot_description #44](https://github.com/SevenovaHangzhou/robot_description/pull/44) 同步完整模型快照，提交及树身份见 `src/description/source-lock.yaml`。新增 `rear_camera_fixed`，由已有的 `robot_state_publisher` 发布 `/tf_static`。不添加光学帧、相机几何、惯性或第二个 TF 发布者。活动关节仍为 26 个。

本次快照同时带入上游 #43 的两个腕部传感器网格及 `link7 → ft_sensor_link → tool_link/tool0` 固定链；#44 对齐外观和碰撞投影以及默认生成器，保留 #42 后雷达位姿。既有工具和传感器相对基座的位姿不变，但依赖直接父帧的消费者需核对新层级。六份包含整车模型的手臂和头部组合基准仅替换模型部分，保留原 `ros2_control` 内容。

## 验证

T0：三份 `check_urdf`、`pytest -q src/description/robot_description/test`（31 项）及 `xacro` 通过。对照上次锁定快照与本次模型，34 组姿态下 49 个原有坐标系的正运动学矩阵最大元素差小于 1e-12。在隔离回环中分别用研华整机实机配置和 Mock 配置的离线组合 XML 运行 `robot_state_publisher`，各收到唯一一条相机静态边，平移及归一化四元数与输入一致。未启动控制器或连接设备。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: `base_link → rear_camera` 为固定边，xyz（m）为 `[-0.201360, -0.060000, 0.702888]`，四元数 xyzw 为 `[-0.139173101, 0, 0.990268069, 0]`，等价固定轴 RPY 约为 `[0°, 16°, 180°]`。

## 遗留

发布时模型、组合配置和依赖直接父帧的消费者须配套更新；检查现场无其他发布者占用同名子帧。未验证实物外参、视觉链路和新增腕部网格的物理碰撞覆盖。
