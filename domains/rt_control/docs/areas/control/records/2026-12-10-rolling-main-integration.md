# Rolling 三步重构与最新 main 停车实现集成

任务 SEV-72 / robot_driver #250；驱动 PR #395，公共接口 PR #35。
状态 PARTIAL（T0，软件集成已验证，本轮实机与全量原生/Docker构建未验）。

## 基线与处理

本地三步版本 6e750875 / 6eea08fa / f63b0bc8 原基于 #387/#388 的早期版本。
提交PR时，driver main 已推进至 e89b3b5d，新增 #390–#393；接口main 为 c21d407（#34）。
本次以merge保留原版本历史，不重写既有提交，不覆盖用户原有脏工作树。

- 固定15轴沿用主线：右臂7、左臂7、updown，双臂rad/rad/s，升降m/m/s。
- 原恒减速度停车时长舍入修复及整批未来停车证明已由主线的新方案替代，不再拼回旧算法。
- StopProfile、StopTrajectory 及其两个头文件与 e89b3b5d 逐字节相同；执行所有权迁入 RollingExecution。
- 停车保留当前q/v/a，按策略约束减速度和jerk；双臂同步、升降独立。
- 非final每拍检查下一指令点的停车终点位置，超过有效行程则从当前点停车，报 STOP_POSITION_GUARD。
- 沿用主线低水位2ms（下一拍后剩余时间严格小于阈值才停车）；就绪队列保留独立4ms生产余量。
- 保留主线取消“未来任一点可停车”整批拒绝的准入语义，以及实际位置余量全15轴为0的研华配置。
- 输入points为无界序列，独立接收预算65536点、就绪队列8192动作块、源时域600ms；不设2000点协议上限。
- 队列多项式已有加速度输出，本次补齐向 JointPoint.accelerations 的传递，避免新停车算法从错误的零加速度起步。
- 两份接口锁同步为 fb44c678593dd0c9fa6df4613a50b05095c01c6a，保留 #34 全部停车契约及新增状态码。

## 本轮验证

ROS 2 Humble，原生隔离工作区；无硬件使能或运动操作。

- `/usr/bin/python3 run_build.py interfaces-3`：全部8个公共包构建、客户端2个CTest目标 PASS。
- `/usr/bin/python3 run_build.py interface-gates merge-commit`：生成视图、契约、错误码、changelog、工具测试76项、diff检查 PASS。
- `/usr/bin/python3 run_build.py rolling-3`：12包构建 PASS；Rolling11、插值1、流水线8、客户端2，共22个CTest目标 PASS。
- Rolling GTest共166项，0失败、0跳过。包含主线Home→相机位完整回放、半流停车与停车曲线golden测试。
- 新增/调整：限位前实际RT停车；低水位相等继续、小于停车；jerk首段的独立运动学预期；队列与直接三次曲线的q/v/a一致性；超时停车保持连续并归零。
- 4097点CDR/DDS、direct/sync/async、RT无分配、替换及版本退休等原有回归继续通过。
- `/usr/bin/python3 run_build.py quality merged-main`（bash tools/quality_gate.sh）：PASS，工具测试186通过、11跳过。
- `/usr/bin/python3 run_build.py composer merged-main`：287 PASS、2 FAIL。
  失败为 test_data_files_pass_existing_validator 与 test_fault_tables_reject_duplicates_and_wrong_references，通用配置树验证抛出 KeyError('kind')。
  从未修改的 e89b3b5d 导出干净源码运行这两个测试，原样复现两项失败；不改无关配置来掩盖基线问题。
- `tools/arch_check.py compose --against origin/main --json`：仅研华Mock/实机两份controllers.yaml出现预期差异（Rolling buffer_capacity和队列参数），其余选择产物相同。
- ros2_control/ros2_controllers/ecat_icube 补丁相对最新main无差异。旧PR基线JTC的13项初始化NaN断言失败沿用原记录，本轮未重跑该独立套件。

run_build.py、构建目录与日志位于开发机的 pr-three-step-20261210 隔离验证目录，不属于产品安装文件。

## 剩余工作

保持驱动Draft，等待公共接口与Motion/RT-Control评审；统一接口SHA重编、全量CI与生产者联调后再做工控机周期/吞吐/峰值内存及实机验证。
消息从有界序列变为无界序列改变类型哈希，发送端、客户端与控制端必须成对升级/回滚。
本轮未合并PR、发布tag或部署。
