# ALFA Robot Description

当前默认模型：**visual352-inertia353-20261130**。

默认入口是 `urdf/robot_alfav3_mobile.urdf`。底盘、升降架和双臂 14 段的 visual 已换为 robot_v3.5.2 的原始网格、安装位姿和颜色。升降架视觉件通过新源的固定变换挂在 arm_carriage；原 URDF 碰撞网格及其安装不随外观更新。左右工具的外观和 URDF 碰撞均采用 robot_v3.5.2 的双路十杯 STL；各刚体采用 3.5.3 已给出的质量、质心和惯量；工具安装法兰不变。

## 入口

| 路径 | 用途 |
| --- | --- |
| `urdf/robot_alfav3_mobile.urdf` | 默认整机URDF，含visual/collision/inertial |
| `urdf/variants/robot_visual.urdf` | 同一运动链，仅外观 |
| `urdf/variants/robot_collision.urdf` | 同一运动链，仅碰撞网格 |
| `config/curobo/robot.yaml` | 15轴规划配置、其他11轴锁定 |
| `config/curobo/collision_spheres.yaml` | 239球；双臂/升降架原球，头部候选球 |
| `config/curobo/fixed_body_boxes.yaml` | V6 固定车身与立柱碰撞盒 001、002、003、004，坐标系为 base_link |

网格包含 `mesh/` 和 `preview/chassis_head_20261124/meshes/` 下的资产，均使用本包URI，ROS安装包含这些路径。preview目录保留用户确认的来源，不代表默认入口仍是旧模型。

## 当前合同

- footprint→base_link为`[0.07478297093,0,0.370] m`，旋转0。
- 行走关节的局部 Z 轴穿过轮毂。零舵角时四个车轮的正转轴均沿 `base_footprint` 的 +Y，正轮速对应 +X 行走。
- 后雷达 `lidar_rear` 固定于 `base_link`，安装外参为 `xyz=(-0.139435011628, 0.003287392831, 1.523735638638)m`、`rpy=(-3.138044451580366, -0.011508718540943, 3.122742992948500)rad`。
- 轮子未转动时保持确认版的安装位置和外形。行走轮转动时遵循 GitHub 7653ef2 的轮毂轴定义。
- 头部、升降架及双臂 J1–J7 的运动链保留确认版。左右 tool0 均固定于各自 link7 的局部 Z = 0.2087 m（从 234.2 mm 向内调 25.5 mm），两侧朝向不变。
- 整车模型包含 50 个 link、26 个活动关节。腕部力传感器位于 link7 与工具之间，tool0 相对 link7 的位姿不变。无 up_and_down/point_arm_carriage 辅助 TF。
- 后背相机 `rear_camera` 由固定关节 `rear_camera_fixed` 直接挂在 `base_link` 下，平移 `[-0.201360, -0.060000, 0.702888] m`，四元数 xyzw `[-0.139173101, 0, 0.990268069, 0]`。它不随升降、头部或悬挂运动。仅提供参考帧，不附加光学旋转、网格或惯性；由 `robot_state_publisher` 发布 `/tf_static`，不要重复发布。
- updown零位比原确认高位低20 mm（ELECTRI-269：现场在+0.017 m电气上限位时滑台距上方机械限位约20 mm）：`updown`原点z为1.6429011602730945 m，arm_carriage及其上双臂、头部、胸前相机随之整体下移；Home/stow关节值不变；description硬件行程[-1.033,+0.017]，Motion必须另外限制工作范围[-1,0]。
- 左胸相机 `chest_camera_left` 的测量原点为左右 J1 轴线交点，坐标轴平行于 `base_link`。相对位移为 [126.073813473, 59.999764642, −163.683808459] mm，四元数 xyzw 为 [0, 0.573576436, 0, 0.819152044]。固定关节父帧为 `arm_carriage`。
- 原右眼帧保留，但新源没有单独右眼模型/外参更新，需后续标定确认。

## 质量与惯量

3.5.3 共提供 28 组惯性数据，覆盖双臂 14 段、升降架、悬挂、底盘、云台、IMU 和超声波。每侧十杯吸盘已计入同侧 link7（3.341931 kg），tool_link 保留几何，不再重复计重。原 updown_link 的参数转到 arm_carriage；悬挂也按现用连杆坐标换算。六项惯量均关于质心。

源包缺少八个转舵/行走轮及五个传感器的独立数据。本版保留八个轮组构件和头部 MID360 的原值（12.072919 kg）；另四个传感器仍未定义。源包已记录 270.598201 kg，本版已记录 282.671120 kg；均不是实车称重。base_link 的 82.916660 kg 在源包中仍注明是仿真沿用值。逐项见 `validation/inertial_353/link_comparison.json`。

## 碰撞与动力学边界

新吸盘暂未重拟合 cuRobo 末端碰撞球；本次交付的十杯碰撞几何指 URDF 的 collision 网格。当前Fast链路使用球+盒，不能只读URDF就得到完整规划碰撞模型。四个固定盒需要消费方显式接入sphere-box与box-box SAT。URDF碰撞网格仍可供其他消费者使用。

头部7球是新网格的候选拟合，胸口相机尚无球表达；部分新源缺失惯性暂沿用旧值。用户外观确认与本包坐标测试不代表完整碰撞、动力学、全流程规划或实机验收。算法仓库冻结资产和运行中工控机不会随description main自动更新。

## Viser 整车对比
在有 Git 历史的源码检出中运行 `tools/compare_axles_cups.py`，默认并排显示两台完整整车，使用同一 Home 姿态；可切换零位、外观/碰撞网格，或按相同腕部基准查看新旧 TCP；选择“四轮”可调整行走轮转角与舵角。整车视图默认显示每车全部 URDF 坐标系（含无网格参考帧），侧栏可切换名称、父子连线和车身透明度，选择单帧可查看父帧及相对平移。旧版基准为 Gitea d531c50。整车显示网格在本地缓存中轻量化（首次需 fast-simplification），URDF 使用原始 STL。

## 重建与验证

新默认生成器是`tools/promote_chassis_head.py`；`compose_approved_carriage.py`现转入新默认生成器，防止恢复旧头部/四盒。旧历史生成器仍禁止覆盖当前版本。

```bash
cd /mnt/mydisk/ALFA/worktrees/description-axles-cups && \
/mnt/mydisk/ALFA/.venvs/curobo-v2-py310/bin/python tools/promote_chassis_head.py && \
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 /mnt/mydisk/ALFA/.venvs/curobo-v2-py310/bin/python -m pytest test -q
```

验证记录见`validation/chassis_head_default_20261125/`；历史文档、旧验收不是本版的验收证明。
