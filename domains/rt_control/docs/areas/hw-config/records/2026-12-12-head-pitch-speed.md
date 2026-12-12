# Alfa_V3 头部俯仰命令限速

2026-12-12，用户指定 H2 俯仰轴的位置速度模式命令限速为 0.3 rad/s。机型配置由 `hwcfg_machines/machines/Alfa_V3/head_gimbal.yaml` 提供。研华整机的真实硬件与 Mock 组合测试均读到 H1 为 0.2 rad/s、H2 为 0.3 rad/s。验证范围为离线配置生成。

[ELECTRI-283](https://linear.app/sevenova/issue/ELECTRI-283) · [GitHub #408](https://github.com/SevenovaHangzhou/robot_driver/issues/408)
