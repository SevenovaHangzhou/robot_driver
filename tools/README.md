# 验证命令

按改动类型查。所有命令只读源码或构建目录，不访问硬件。规则见根 [`AGENTS.md`](../AGENTS.md) 第 6–7 节；
改动类型与唯一位置见 [`ARCHITECTURE.md`](../ARCHITECTURE.md) §2，架构规则由 `tools/arch_check.py` 执行。

## 每次提交

```bash
tools/run_scoped_tests.sh   # 日常内环：按改动范围裁剪 repository/quality gate 与 colcon test --packages-above
tools/quality_gate.sh       # 提交/PR 前必跑；pre-commit 与 CI governance 用同一份
tools/arch_check.py         # 架构规则（quality_gate 也会跑）；秒级，任何改动后都可单独跑
```

增量内环不能替代 `quality_gate.sh`，也不代替实机验证。
发布门禁用 `python3 tools/release_test_runner.py`，见 `domains/rt_control/testing/README.md`。

## Scope

`python3 tools/scoped_tests.py` 只预览；`tools/run_scoped_tests.sh` 执行。默认比较 `origin/main...HEAD`，本地还计入暂存、未暂存和未跟踪文件。`--base <ref>` 指定基线，`--add-package <包名>` 可重复追加，`--full` 强制全量。Git 解析失败直接报错。PR 以基线提交和源分支提交的差异为准，不把 CI 缓存计作修改。

- 文档仅做基础检查；普通工具或发布目录改动跑质量门禁。PR 始终执行质量和 PR 契约门禁。
- 普通包改动先构建该包、下游及其所需依赖，再测试该包和下游。仅为构建引入的上游依赖不跑整套测试。确认工作区有冻结并应用补丁的依赖，按需用 `RT_CONTROL_NATIVE_WS` 指向其工作区（读取 `src/vendor`）。
- 构建入口、工作流、公共接口锁、上游补丁、关键控制与轨迹契约、机型策略及未知范围升级全量。完整 CI 从仓库包清单发现所有本域包，包含独立的重力前馈、急停外设；沿用上游套件的隔离和排除规则，单独串行跑 `joint_trajectory_controller`。夜间、手动触发或 `full-ci` 标签不裁剪。
- 影响范围取并集；脚本只列出发布用例提示，不据此执行硬件动作。人工审查发现动态加载、配置绑定等额外依赖时必须加测。

## ROS 包（C++ / Python）

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select <affected>
colcon test --packages-select <affected> && colcon test-result --verbose
```

公共头文件、接口或共享配置变化时扩大到所有下游（`--packages-above`）。"无测试"不等于验证通过。
C++ 改动还要人工检查实时路径的分配、锁、阻塞、单位/符号、边界与错误传播。

## robot_description 构建副本

```bash
xacro src/description/robot_description/urdf/robot_alfav3_mobile.urdf > /tmp/robot-description-review.urdf
check_urdf /tmp/robot-description-review.urdf
colcon build --symlink-install --packages-select robot_description
```

结构性变更还要检查 TF 树、关节限制、碰撞模型、mesh 路径以及各消费者使用的模型版本。

## 接口

先导入 `deps.repos`，再构建公共 vendor 包、`rt_control_interfaces` 与全部本域消费者，并全仓搜索旧名称：

```bash
colcon build --symlink-install --packages-up-to robot_rt_control_interfaces robot_system_interfaces \
  robot_interfaces_qos rt_control_interfaces
colcon build --symlink-install --packages-above rt_control_interfaces
rg -n "<changed-interface-or-field>" src docker tools domains
```

## 使用共用源码联调

设置下列变量后，`tools/bootstrap_native_dev.sh build` 用共用工作树代替固定的接口或仓库内的模型副本，可只设一个：

```bash
export RT_CONTROL_SHARED_INTERFACES=<robot_interfaces 工作树>
export RT_CONTROL_SHARED_DESCRIPTION=<robot_description 工作树>
tools/bootstrap_native_dev.sh paths     # 查看实际参与构建的源码目录
tools/bootstrap_native_dev.sh build --packages-above <改动的公共包>
```

- 产物仍写入本工作区的 `install`，不影响加载其他安装目录的程序。控制栈运行时不要构建。
- 构建时会打印共用工作树的提交和未提交文件数，请随联调记录保存。
- 首次切换源码目录时，删除 `build/` 下对应公共包的目录，否则 CMake 会因源码路径变化拒绝构建。
- 未设置变量时行为不变；CI 和正式版本不得设置。

## 机型配置与组合

```bash
python3 src/rt_control/integ_bringup/scripts/validate_machine_profile.py \
  --manifest <manifest> --all
ros2 run integ_composer compose_artifact --output /tmp/<dir> --robot-variant <v> \
  --machine-unit <u> --physical-profile <p> --control-scope <s> --mock
```

结构变更前后的输出比对用 `tools/arch_check.py compose --against origin/main`（见下文 arch_check 一节）。

## EtherCAT / CANopen / 补丁

```bash
bash tools/check_ecat_sync_shutdown_policy.sh
```

补丁要在 `deps.repos` 指定的上游提交上 `git apply --check`，并构建/测试受影响的上游包；用隔离临时工作区，不污染源码。
CANopen 生成物从权威 EDS 重建，不手改 `.bin/.dcf`。

## Launch、脚本

- Python/launch：`python3 -m py_compile <files>`，并做适用的 `use_mock_hardware:=true` 启动检查；
- Shell：`bash -n <files>`，可用时 `shellcheck`。

原生发布执行[候选门禁](../domains/rt_control/testing/native-release.md)。仅 CI 使用[容器](../docker/README.md)；宿主脚本见 [`hostsetup/README.md`](../hostsetup/README.md)。

## arch_check

`tools/arch_check.py` 执行 `ARCHITECTURE.md` 的架构规则，每次扫描全仓（含未提交、未忽略的文件），
只读源码树，不访问硬件、网络或构建目录。仓库卫生与策略（固定版本、原生发布、CI、CODEOWNERS 等）归
`repository_gate.py`，格式归 `style_gate.py`；每条规则只在一个工具里。

```bash
tools/arch_check.py                 # 全部规则组
tools/arch_check.py layers names    # 只跑指定规则组
tools/arch_check.py --json          # 每条发现一行 JSON
```

输出 `路径:行: 规则ID 说明`，退出码 0 通过、1 有发现、2 工具自身错误。

| 规则 | 检查什么 | ARCHITECTURE |
| --- | --- | --- |
| LAYER-1 | `src/rt_control/<目录>/package.xml` 的包名与目录一致；前缀属于六层之一（层由前缀决定，不另列清单） | 1.3 |
| LAYER-2 | 依赖方向：下层不依赖上层；infra 不依赖任何域包；control 只经 `hw_semantic_components` 使用 protocol；periph 只依赖 infra，只有 integration 依赖 periph。依赖取自 package.xml、C/C++ include、Python import、CMake `find_package`，测试同样计入 | 1.3 |
| LAYER-3 | `hwcfg_machines` 只放数据：其他包只能 `exec_depend` 它，它自身不含代码文件 | 1.1 |
| LAYER-4 | 外设包 `include/<包>/protocol/` 不依赖 ROS | 1.3 |
| LAYER-5 | `listen_only_peripherals` 中外设的生产 C/C++ 不写总线 | 6 |
| OWN-1 | 控制频率数值只写在 manifest 与 `integ_composer/config/controller_defaults.yaml` | 1.1 |
| OWN-2 | 组合器与渲染器不读取 `evidence/` | 1.6 |
| NAME-1 | 机型名只写在 `hwcfg_machines`；机型名取自 `hwcfg_machines/machines/<机型>/` 目录名，不区分大小写与分隔符 | 1.1 |
| NAME-2 | 厂家与产品名（`arch_rules.yaml` 的 `vendor_names`）只写在 `hw_*`、`hwcfg_machines`、`periph_*`；包名（如依赖 `hw_can_damiao`）不算 | 1.1 |
| NAME-3 | 关节名只写在 `hwcfg_machines`；关节名取自其模块文件的 `robot_model_joint`、`joint_name` | 1.1 |
| SIZE-1 | 生产源码与配置 C/C++ ≤ 1000、Python ≤ 600、YAML ≤ 400 行；测试、金样、fixtures、schema 与 `integ_bringup/upstream/` 原样上游代码不计 | 3 |
| DUP-1 | 已抽取的实现不得再抄：`arch_rules.yaml` 的 `duplicates` 为每类实现给出拥有者与特征（原始 CAN 套接字、Modbus TCP 帧头、CiA402 状态字掩码、渲染器 XML 参数、已删除的 double 编码），特征出现在其他包的生产源码中即报告；注释不算 | 3 |

内容规则只看生产文件（不含 `test/`、`tests/`、`fixtures/`、`schema/`）；NAME 还不看 `golden/` 与 Markdown，代码注释照查。

`tools/arch_rules.yaml` 只放规则数据：`exceptions`（每条写明规则、文件、原因、批准人与日期；
不再命中的例外本身会被报告）、`listen_only_peripherals`、`vendor_names` 与 `duplicates`。例外的规矩见
`ARCHITECTURE.md` §3。

### compose --against：结构变更不改行为

```bash
source /opt/ros/humble/setup.bash             # 组合要用 xacro
tools/arch_check.py compose --against origin/main
```

用 `git archive` 导出基线的 `src/rt_control` 与 `src/description`，基线与当前树各用自己的组合器在独立进程
里组合每个机型 × 台套 × 物理配置 × 允许的作用域（mock 与真机），把树与运行目录的绝对路径换成占位符后
逐文件比较（约 20 s）。基线可组合而当前失败、产物文件增删或内容不同都报 COMPOSE-2（`选择/文件:行`）；
基线就组合不了的选择不比较。结构变更 PR（ARCHITECTURE §7）附此结果；它不在默认规则组里，也不在
`quality_gate.sh` 中运行。

新规则在现状清零后接入（用户 2026-11-06：清零即接入，不逐条确认；需要新增例外或改变行为时先问），
例外按 `ARCHITECTURE.md` §3 登记，须经用户批准。
