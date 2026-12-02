# Motion 3.5.3 专用 cuRobo 碰撞模型

适配十杯吸盘、tool0 长度 208.7 mm 的模型。基准是 robot_description 提交 211f3a877395bc855e81621f558be4880b2c856a 的 urdf/robot_alfav3_mobile.urdf，原文件 SHA-256 为 **51c9946cb3affa1cbba036a716d2fcb37f2b2677e5bac38d3dbaba4f20251713**。文件出现在仓库中不代表该分支的默认 URDF 已升级；旧 234.2 mm tool0 模型请继续用原配置。

- collision_spheres.yaml：20 个连杆、242 个有效球，球心在各自 link 坐标系内，单位为米。左右 J7 各 14 球；从原 15 球拟合中删除左第 1 球和右第 14 球。头部和胸部相机各 4 球，升降架 19 球。
- collision_links.yaml：配套的活动连杆、球缓冲和自碰撞排除。J5 与同侧 J7 之间继续检查。车体三个固定盒和持箱建模另行加载。

使用时先核对上述 URDF 版本。在 cuRobo 的 kinematics 映射中合入 collision_links.yaml 的四个键，并将 collision_spheres 设为 collision_spheres.yaml 中的同名映射。只导入球而继续使用旧的连杆列表，会漏掉相机。不改变本仓库默认配置或 URDF 的 collision 网格。

离线验证：Home、Stow、Camera 与 42 个历史成功任务的起点通过；从中选取 5 个实际请求，全部完成抓取、放箱和回 Home 的规划。删球也会减少对应腕根的外部碰撞覆盖；以上是规划回放结果，不是实机覆盖率测试。
