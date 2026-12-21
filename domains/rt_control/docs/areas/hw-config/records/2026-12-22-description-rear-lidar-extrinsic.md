---
id: hw-config-20261222-01
area: hw-config
title: 同步后雷达外参并锁定 robot_description 103c5c0
date: 2026-12-22
type: fix
trigger: 用户要求修改 description 雷达外参，并在合并后同步 robot_driver main
authority: robot_description PR #42
authority_commit: 103c5c094aa114497894bab5bc715d470fe5e11c
commits: [sync/description-lidar-rear-103c5c0]
env: native
risk: T0
writes: { reset: no, enable: no, motion: no, plc: no }
verified: PARTIAL
evidence: []
supersedes: []
related: []
---

## 背景

robot_description PR #42 已合并，用户要求将确认的后部雷达固定外参同步到 `robot_driver/main` 的 Robot Model 构建副本。

## 改动

- `src/description/robot_description` 从旧快照 `fe395bfbd0abeba7070dd2760f551284428189ab` 同步到 `robot_description` main 合并提交 `103c5c094aa114497894bab5bc715d470fe5e11c`，树哈希为 `3078e564ad2ce0bbf4e2f7a256aef9ad27df63d3`。
- `lidar_rear_fixed` 的 `base_link` 局部外参由旧值更新为 `xyz=(-0.139435011628, 0.003287392831, 1.523735638638)` m、`rpy=(-3.138044451580366, -0.011508718540943, 3.122742992948500)` rad。
- `src/description/source-lock.yaml` 与上游提交和树哈希一致。

## 验证

已验证的 T0 命令如下：

- 三个 URDF 执行 `check_urdf` 通过。
- `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q test/test_current_model.py -k 'not chest_camera_pose_from_j1_intersection'` 通过，20 passed、1 skipped、1 deselected。
- JSON 解析与 `git diff --check` 通过。

未验证的项目如下：

- 未执行完整 `robot_driver` 质量门禁和全仓构建。
- 一个模型测试因本机 SciPy/NumPy 二进制不兼容而未执行。
- 未部署、重启、连接设备、使能或运动。

本记录不授权使能或运动。

## 结论与冻结事实

- F1: `robot_driver` Robot Model 快照锁定 `robot_description` main@`103c5c094aa114497894bab5bc715d470fe5e11c`，树哈希为 `3078e564ad2ce0bbf4e2f7a256aef9ad27df63d3`。
- F2: 后部雷达固定边为 `base_link → lidar_rear`，局部外参为 `xyz=(-0.139435011628, 0.003287392831, 1.523735638638)` m、`rpy=(-3.138044451580366, -0.011508718540943, 3.122742992948500)` rad。

## 遗留

完整仓库质量门禁、构建和下游运行时加载验证仍待 PR CI 或开发环境完成。该同步不会自动部署到机器人。
