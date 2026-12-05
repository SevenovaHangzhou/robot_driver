# 研华头部软件限位

[ELECTRI-263](https://linear.app/sevenova/issue/ELECTRI-263) 采用 H1 偏航 −45°～+45°、H2 俯仰 −30°～+15°。正式模型和驱动命令接口从模型包的限位文件取得边界。组合快照包含 ELECTRI-262 已合入的左目与雷达外参。

现场发布按 `advantech_full-real` 核对两轴 position 命令接口，并在 ROS 域 77 回读 `mid360_Link → Leye_link`。硬件实例加载模型时取得命令边界，应以当前实例的启动记录和运行模型验证是否生效。
