# 胸部相机安装位置修正

[ELECTRI-264](https://linear.app/sevenova/issue/ELECTRI-264) 同步 [上游模型 #37](https://github.com/SevenovaHangzhou/robot_description/pull/37)。以双臂 J1 基准修正相机位置，父帧为 `arm_carriage`。`updown=0` 时相对 `base_link` 的相机原点为 (494.291, 60.000, 1134.066) mm，相机局部 +X 朝前下俯 70°。

研华 `advantech_full-real` 按关节名增量更新固定变换，回读域 77 的 `arm_carriage → chest_camera_left`，安装平移为 (392.074, −60.004, 528.835) mm。六份组合模型快照随上游树一起更新。
